// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include "switch_usb_simwheel/usb_gamepad_parser.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef __SWITCH__
#include <switch.h>

namespace switch_usb_simwheel {

// Non-blocking direct USB gamepad & sim-racing wheel driver over Switch's usb:hs service.
// Enables plug-and-play external USB controllers (Xbox 360 / XInput wired & wireless,
// Xbox One & Series GIP, DualShock 4, DualSense, GameCube USB Adapter, and Generic USB HID
// gamepads / sim-racing wheels with Usage Page 0x02 Simulation Controls) WITH true linear
// analog throttle, brake, and clutch axes even when sys-con is not installed.
//
// Coexistence & real-time guarantees:
// - Never interferes with Nintendo native Switch controllers (VID 0x057E).
// - Uses Horizon InterfaceAvailable kernel events + a per-topology rejected-interface
//   blacklist so non-gamepad USB HID interfaces (keyboards, headsets, mice) are
//   never re-probed during 60 FPS driving (0 HIPC calls on idle frames).
// - Double-buffered 4 KiB-aligned async interrupt IN URBs (2 x 2 KiB halves) for
//   1 ms fresh input with 0 ns main-thread wait, plus a strictly non-blocking
//   in-flight-guarded OUT DMA queue for Xbox GIP / GC init (and future FFB packets).
// - Masks controller output whenever AppletFocusState != InFocus so HOS overlays
//   are never driven simultaneously.
class SwitchUsbGamepad {
public:
    SwitchUsbGamepad() = default;
    ~SwitchUsbGamepad() { shutdown(); }
    SwitchUsbGamepad(const SwitchUsbGamepad&) = delete;
    SwitchUsbGamepad& operator=(const SwitchUsbGamepad&) = delete;

    bool init() {
        if (initialized_) return true;
        rx_buf_ = static_cast<u8*>(aligned_alloc(0x1000, 0x1000));
        tx_buf_ = static_cast<u8*>(aligned_alloc(0x1000, 0x1000));
        if (!rx_buf_ || !tx_buf_) {
            std::printf("[usb-simwheel] failed to allocate 4K-aligned DMA buffers\n");
            free_buffers();
            return false;
        }
        std::memset(rx_buf_, 0, 0x1000);
        std::memset(tx_buf_, 0, 0x1000);
        const Result rc = usbHsInitialize();
        if (R_FAILED(rc)) {
            std::printf("[usb-simwheel] usbHsInitialize unavailable rc=0x%x; falling back to Npad only\n",
                        static_cast<unsigned>(rc));
            free_buffers();
            return false;
        }
        initialized_ = true;

        // Subscribe to kernel hot-plug events for Vendor-Specific (XInput/GIP)
        // and HID classes so idle frames perform 0 HIPC queries.
        const u8 classes[2] = {u8(USB_CLASS_VENDOR_SPEC), u8(USB_CLASS_HID)};
        for (int i = 0; i < 2; ++i) {
            UsbHsInterfaceFilter f{};
            f.Flags = UsbHsInterfaceFilterFlags_bInterfaceClass;
            f.bInterfaceClass = classes[i];
            avail_ev_ready_[i] = R_SUCCEEDED(
                usbHsCreateInterfaceAvailableEvent(&avail_ev_[i], false, static_cast<u8>(i), &f));
        }
        pending_initial_scan_ = true;
        scan_countdown_ = 0;
        std::printf("[usb-simwheel] usb:hs ready (XInput / Xbox GIP / DS4 / DualSense / GC / HID SimWheel) events=%d/%d\n",
                    avail_ev_ready_[0] ? 1 : 0, avail_ev_ready_[1] ? 1 : 0);
        std::fflush(stdout);
        return true;
    }

    void shutdown() {
        close_device(false);
        if (initialized_) {
            for (int i = 0; i < 2; ++i) {
                if (avail_ev_ready_[i]) {
                    usbHsDestroyInterfaceAvailableEvent(&avail_ev_[i], static_cast<u8>(i));
                    avail_ev_ready_[i] = false;
                }
            }
            usbHsExit();
            initialized_ = false;
        }
        free_buffers();
    }

    void poll() {
        buttons_prev_ = exposed_state_.buttons;
        if (!initialized_) return;

        // Check if Horizon signaled a USB topology change or hot-plug arrival.
        Event* change_ev = usbHsGetInterfaceStateChangeEvent();
        bool state_changed = false;
        if (change_ev && R_SUCCEEDED(eventWait(change_ev, 0))) {
            eventClear(change_ev);
            state_changed = true;
            clear_rejected_ids();
        }
        bool avail_signaled = false;
        for (int i = 0; i < 2; ++i) {
            if (avail_ev_ready_[i] && R_SUCCEEDED(eventWait(&avail_ev_[i], 0))) {
                eventClear(&avail_ev_[i]);
                avail_signaled = true;
            }
        }

        if (acquired_) {
            if (state_changed && !still_acquired()) {
                close_device(true);
            } else {
                poll_interrupt_in();
            }
        } else {
            const bool both_events_ok = avail_ev_ready_[0] && avail_ev_ready_[1];
            bool should_scan = pending_initial_scan_ || state_changed || avail_signaled;
            if (!should_scan && !both_events_ok) {
                if (scan_countdown_ > 0) --scan_countdown_;
                else { scan_countdown_ = 60; should_scan = true; }
            }
            if (should_scan) {
                pending_initial_scan_ = false;
                try_acquire_any();
            }
        }

        // Focus gate: never feed raw USB inputs into gameplay/menus while a HOS
        // system overlay or applet owns focus.
        const bool in_focus = (appletGetFocusState() == AppletFocusState_InFocus);
        if (!in_focus) {
            exposed_state_ = {};
            exposed_state_.connected = state_.connected;
            exposed_state_.has_analog_triggers = state_.has_analog_triggers;
            buttons_prev_ = 0;
            active_now_ = false;
            stick_latch_.reset();
            return;
        }

        exposed_state_ = state_;
        const bool stick_moved = stick_latch_.update(
            exposed_state_.connected,
            exposed_state_.lx, exposed_state_.ly,
            exposed_state_.rx, exposed_state_.ry);
        active_now_ = exposed_state_.connected && (
            exposed_state_.buttons != 0 ||
            stick_moved ||
            exposed_state_.analog_throttle > 0.08f ||
            exposed_state_.analog_brake > 0.08f);
    }

    // Queue a raw non-blocking Interrupt OUT packet (up to 64 bytes) for vendor
    // handshakes, LED control, or future HID PID / FFB integration.
    bool send_raw_out_packet(const void* payload, u32 size) {
        if (!acquired_ || !has_out_ep_ || !tx_buf_ || !payload || size == 0 || size > kMaxOutPktBytes)
            return false;
        if (out_queue_count_ >= out_queue_.size()) return false;
        enqueue_out_packet(payload, size);
        return true;
    }

    bool initialized() const { return initialized_; }
    bool connected() const { return acquired_ && exposed_state_.connected; }
    bool active() const { return connected() && active_now_; }
    bool has_out_endpoint() const { return acquired_ && has_out_ep_; }
    const UsbGamepadState& state() const { return exposed_state_; }
    const HidReportLayout& hid_layout() const { return hid_layout_; }
    std::uint64_t buttons() const { return connected() ? exposed_state_.buttons : 0ull; }
    std::uint64_t buttons_down() const { return connected() ? (~buttons_prev_ & exposed_state_.buttons) : 0ull; }
    std::uint64_t epoch() const { return epoch_; }
    UsbGamepadProtocol protocol() const { return proto_; }
    u16 vid() const { return vid_; }
    u16 pid() const { return pid_; }

private:
    static constexpr std::size_t kRxSlots = 2;
    static constexpr std::size_t kRxSlotStride = 0x800; // 2048-byte aligned halves of 4 KiB rx_buf_
    static constexpr u32 kMaxOutPktBytes = 64;

    struct PendingOutPkt {
        u8 bytes[kMaxOutPktBytes]{};
        u8 len = 0;
    };

    void free_buffers() {
        if (rx_buf_) { std::free(rx_buf_); rx_buf_ = nullptr; }
        if (tx_buf_) { std::free(tx_buf_); tx_buf_ = nullptr; }
    }

    void clear_rejected_ids() { rejected_count_ = 0; }

    bool is_rejected_id(s32 id) const {
        for (std::size_t i = 0; i < rejected_count_; ++i) {
            if (rejected_ids_[i] == id) return true;
        }
        return false;
    }

    void mark_rejected_id(s32 id) {
        if (is_rejected_id(id)) return;
        if (rejected_count_ < rejected_ids_.size()) {
            rejected_ids_[rejected_count_++] = id;
        }
    }

    bool still_acquired() {
        UsbHsInterface acq[4]{};
        s32 count = 0;
        if (R_FAILED(usbHsQueryAcquiredInterfaces(acq, sizeof(acq), &count))) return false;
        const s32 my_id = usbHsIfGetID(&if_session_);
        for (s32 i = 0; i < count; ++i) {
            if (acq[i].inf.ID == my_id) return true;
        }
        return false;
    }

    void drain_tx_completion() {
        if (!has_out_ep_ || !tx_pending_) return;
        Event* ev = usbHsEpGetXferEvent(&out_ep_);
        if (ev && R_SUCCEEDED(eventWait(ev, 0))) {
            eventClear(ev);
            UsbHsXferReport rep[2]{};
            u32 cnt = 0;
            usbHsEpGetXferReport(&out_ep_, rep, 2, &cnt);
            tx_pending_ = false;
        }
    }

    void enqueue_out_packet(const void* payload, u32 size) {
        if (!has_out_ep_ || !tx_buf_ || size == 0 || size > kMaxOutPktBytes) return;
        if (out_queue_count_ >= out_queue_.size()) return;
        auto& slot = out_queue_[out_queue_count_++];
        std::memcpy(slot.bytes, payload, size);
        slot.len = static_cast<u8>(size);
        pump_out_queue();
    }

    void pump_out_queue() {
        if (!has_out_ep_ || !tx_buf_) { out_queue_count_ = 0; return; }
        drain_tx_completion();
        if (tx_pending_ || out_queue_count_ == 0) return;
        const PendingOutPkt pkt = out_queue_[0];
        for (std::size_t i = 1; i < out_queue_count_; ++i) out_queue_[i - 1] = out_queue_[i];
        --out_queue_count_;
        // Safe to write tx_buf_ ONLY because tx_pending_ is guaranteed false.
        std::memset(tx_buf_, 0, kMaxOutPktBytes);
        std::memcpy(tx_buf_, pkt.bytes, pkt.len);
        u32 xfer_id = 0;
        const Result rc = usbHsEpPostBufferAsync(&out_ep_, tx_buf_, pkt.len, ++tx_seq_, &xfer_id);
        if (R_SUCCEEDED(rc)) tx_pending_ = true;
    }

    bool post_rx_slot(std::size_t slot) {
        if (!has_in_ep_ || !rx_buf_ || slot >= kRxSlots) return false;
        if (rx_slot_pending_[slot]) return true;
        u32 xfer_id = 0;
        u8* dst = rx_buf_ + slot * kRxSlotStride;
        const Result rc = usbHsEpPostBufferAsync(&in_ep_, dst, rx_pkt_size_, ++rx_seq_, &xfer_id);
        if (R_SUCCEEDED(rc)) {
            rx_slot_pending_[slot] = true;
            rx_slot_xfer_id_[slot] = xfer_id;
            return true;
        }
        return false;
    }

    bool ensure_rx_posted() {
        bool any = false;
        const std::size_t slots = rx_urb_slots_;
        for (std::size_t s = 0; s < slots; ++s) {
            if (post_rx_slot(s)) any = true;
        }
        return any;
    }

    void close_device(bool log_disconnect) {
        if (log_disconnect && acquired_) {
            std::printf("[usb-simwheel] disconnected vid=0x%04x pid=0x%04x proto=%s\n",
                        unsigned(vid_), unsigned(pid_), usb_gamepad_protocol_name(proto_));
            std::fflush(stdout);
        }
        if (has_in_ep_) { usbHsEpClose(&in_ep_); has_in_ep_ = false; }
        if (has_out_ep_) { usbHsEpClose(&out_ep_); has_out_ep_ = false; }
        if (acquired_) { usbHsIfClose(&if_session_); acquired_ = false; ++epoch_; }
        rx_slot_pending_ = {};
        rx_slot_xfer_id_ = {};
        tx_pending_ = false;
        out_queue_count_ = 0;
        proto_ = UsbGamepadProtocol::None;
        vid_ = pid_ = 0;
        hid_layout_ = {};
        hid_polarity_ = {};
        gc_calib_ = {};
        state_ = {};
        exposed_state_ = {};
        stick_latch_.reset();
        active_now_ = false;
        buttons_prev_ = 0;
        gip_init_retry_frames_ = 0;
        gip_retries_left_ = 0;
        gip_seq_ = 1;
        gip_input_seen_ = false;
    }

    void try_acquire_any() {
        UsbHsInterface ifaces[16]{};
        s32 count = 0;
        // Query explicit classes directly (HOS 7.0+ rejects Flags == 0).
        for (u8 cls : {u8(USB_CLASS_VENDOR_SPEC), u8(USB_CLASS_HID)}) {
            UsbHsInterfaceFilter f{};
            f.Flags = UsbHsInterfaceFilterFlags_bInterfaceClass;
            f.bInterfaceClass = cls;
            UsbHsInterface batch[8]{};
            s32 n = 0;
            if (R_SUCCEEDED(usbHsQueryAvailableInterfaces(&f, batch, sizeof(batch), &n)) && n > 0) {
                for (s32 k = 0; k < n && count < 16; ++k) ifaces[count++] = batch[k];
            }
        }
        for (s32 i = 0; i < count; ++i) {
            if (is_rejected_id(ifaces[i].inf.ID)) continue;
            if (try_acquire_interface(ifaces[i])) return;
        }
    }

    bool try_acquire_interface(UsbHsInterface& iface) {
        const u16 vid = iface.device_desc.idVendor;
        const u16 pid = iface.device_desc.idProduct;
        const u8 icls = iface.inf.interface_desc.bInterfaceClass;
        const u8 isub = iface.inf.interface_desc.bInterfaceSubClass;
        const u8 ipro = iface.inf.interface_desc.bInterfaceProtocol;

        const auto proto = classify_usb_gamepad_interface(vid, pid, icls, isub, ipro);
        if (proto == UsbGamepadProtocol::None) {
            mark_rejected_id(iface.inf.ID);
            return false;
        }

        // Locate Interrupt IN endpoint (required) and Interrupt OUT endpoint (optional).
        struct usb_endpoint_descriptor* in_desc = nullptr;
        struct usb_endpoint_descriptor* out_desc = nullptr;
        for (int e = 0; e < 15; ++e) {
            auto& ep = iface.inf.input_endpoint_descs[e];
            if (ep.bLength != 0 && (ep.bmAttributes & USB_TRANSFER_TYPE_MASK) == USB_TRANSFER_TYPE_INTERRUPT &&
                (ep.bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_ENDPOINT_IN) {
                in_desc = &ep;
                break;
            }
        }
        for (int e = 0; e < 15; ++e) {
            auto& ep = iface.inf.output_endpoint_descs[e];
            if (ep.bLength != 0 && (ep.bmAttributes & USB_TRANSFER_TYPE_MASK) == USB_TRANSFER_TYPE_INTERRUPT &&
                (ep.bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_ENDPOINT_OUT) {
                out_desc = &ep;
                break;
            }
        }
        const u32 in_max_pkt = in_desc ? (u32(in_desc->wMaxPacketSize) & 0x07FFu) : 0u;
        const u32 out_max_pkt = out_desc ? (u32(out_desc->wMaxPacketSize) & 0x07FFu) : 0u;
        if (!in_desc || in_max_pkt == 0) {
            mark_rejected_id(iface.inf.ID);
            return false;
        }
        if ((proto == UsbGamepadProtocol::XboxOneGip || proto == UsbGamepadProtocol::GameCubeAdapter) &&
            (!out_desc || out_max_pkt == 0)) {
            mark_rejected_id(iface.inf.ID);
            return false;
        }

        std::memset(&if_session_, 0, sizeof(if_session_));
        if (R_FAILED(usbHsAcquireUsbIf(&if_session_, &iface))) {
            // Already owned by sys-con or another system module; blacklist for this topology epoch.
            mark_rejected_id(iface.inf.ID);
            return false;
        }
        acquired_ = true;

        HidReportLayout layout{};
        if (proto == UsbGamepadProtocol::GenericHid) {
            // Fetch up to 4096 bytes of USB HID Report Descriptor so FFB racing wheels
            // with large PID/FFB sections never truncate trailing pedal/button items.
            std::memset(tx_buf_, 0, 0x1000);
            u32 transferred = 0;
            const u8 if_num = iface.inf.interface_desc.bInterfaceNumber;
            const Result crc = usbHsIfCtrlXfer(
                &if_session_,
                USB_ENDPOINT_IN | USB_REQUEST_TYPE_STANDARD | USB_RECIPIENT_INTERFACE,
                USB_REQUEST_GET_DESCRIPTOR,
                static_cast<u16>(USB_DT_REPORT << 8),
                if_num,
                0x1000,
                tx_buf_,
                &transferred);
            if (R_FAILED(crc) || transferred < 8 ||
                !parse_hid_report_descriptor(tx_buf_, transferred, layout)) {
                mark_rejected_id(iface.inf.ID);
                usbHsIfClose(&if_session_);
                acquired_ = false;
                return false;
            }
        }

        const u32 max_in = std::clamp<u32>(in_max_pkt, 8u, 1024u);
        std::memset(&in_ep_, 0, sizeof(in_ep_));
        rx_urb_slots_ = kRxSlots;
        if (R_FAILED(usbHsIfOpenUsbEp(&if_session_, &in_ep_, static_cast<u16>(kRxSlots), max_in, in_desc))) {
            rx_urb_slots_ = 1;
            if (R_FAILED(usbHsIfOpenUsbEp(&if_session_, &in_ep_, 1, max_in, in_desc))) {
                mark_rejected_id(iface.inf.ID);
                usbHsIfClose(&if_session_);
                acquired_ = false;
                return false;
            }
        }
        has_in_ep_ = true;
        rx_pkt_size_ = max_in;

        if (out_desc && out_max_pkt > 0) {
            const u32 max_out = std::clamp<u32>(out_max_pkt, 8u, 1024u);
            std::memset(&out_ep_, 0, sizeof(out_ep_));
            if (R_SUCCEEDED(usbHsIfOpenUsbEp(&if_session_, &out_ep_, 1, max_out, out_desc))) {
                has_out_ep_ = true;
            } else if (proto == UsbGamepadProtocol::XboxOneGip ||
                       proto == UsbGamepadProtocol::GameCubeAdapter) {
                mark_rejected_id(iface.inf.ID);
                usbHsEpClose(&in_ep_);
                has_in_ep_ = false;
                usbHsIfClose(&if_session_);
                acquired_ = false;
                return false;
            }
        }

        proto_ = proto;
        vid_ = vid;
        pid_ = pid;
        hid_layout_ = layout;
        hid_polarity_ = {};
        gc_calib_ = {};
        state_ = {};
        // Wireless adapters & GC adapter wait for an actual live controller report
        // before asserting connected=true so an idle dongle never locks out Joy-Cons.
        state_.connected = (proto != UsbGamepadProtocol::GameCubeAdapter &&
                            proto != UsbGamepadProtocol::XInput360Wireless);
        state_.has_analog_triggers = (proto != UsbGamepadProtocol::GenericHid) || layout.has_analog_triggers;
        exposed_state_ = state_;
        stick_latch_.reset();
        active_now_ = false;
        tx_pending_ = false;
        out_queue_count_ = 0;
        gip_input_seen_ = false;
        gip_seq_ = 1;
        gip_retries_left_ = 3;
        gip_init_retry_frames_ = 25;

        // Queue non-blocking protocol startup handshakes (0 ms main-thread wait).
        if (proto == UsbGamepadProtocol::XboxOneGip) {
            queue_gip_power_on();
        } else if (proto == UsbGamepadProtocol::GameCubeAdapter) {
            constexpr u8 gc_start[1] = {0x13};
            enqueue_out_packet(gc_start, sizeof(gc_start));
        }

        if (!ensure_rx_posted()) {
            mark_rejected_id(iface.inf.ID);
            close_device(false);
            return false;
        }
        ++epoch_;
        std::printf("[usb-simwheel] connected vid=0x%04x pid=0x%04x cls=%02x/%02x/%02x proto=%s pkt=%u urbs=%zu analog_triggers=%d\n",
                    unsigned(vid_), unsigned(pid_), unsigned(icls), unsigned(isub), unsigned(ipro),
                    usb_gamepad_protocol_name(proto_), unsigned(rx_pkt_size_), rx_urb_slots_,
                    state_.has_analog_triggers ? 1 : 0);
        std::fflush(stdout);
        return true;
    }

    void queue_gip_power_on() {
        const u8 pwr[5] = {0x05, 0x20, gip_seq_++, 0x01, 0x00};
        const u8 s_init[5] = {0x05, 0x20, gip_seq_++, 0x0F, 0x06};
        enqueue_out_packet(pwr, sizeof(pwr));
        enqueue_out_packet(s_init, sizeof(s_init));
    }

    void poll_interrupt_in() {
        if (!has_in_ep_) { close_device(true); return; }
        pump_out_queue();
        if (!ensure_rx_posted()) { close_device(true); return; }

        // Bounded non-blocking retry for Xbox GIP power-on (max 3 retries, 0 ms wait).
        if (proto_ == UsbGamepadProtocol::XboxOneGip && !gip_input_seen_ && gip_retries_left_ > 0) {
            if (gip_init_retry_frames_ > 0) --gip_init_retry_frames_;
            else {
                --gip_retries_left_;
                queue_gip_power_on();
                gip_init_retry_frames_ = 60;
            }
        }

        Event* ev = usbHsEpGetXferEvent(&in_ep_);
        if (!ev) return;

        // Drain up to 8 completed reports without ever blocking.
        for (int iter = 0; iter < 8; ++iter) {
            if (R_FAILED(eventWait(ev, 0))) break;
            eventClear(ev);

            UsbHsXferReport reports[4]{};
            u32 count = 0;
            if (R_FAILED(usbHsEpGetXferReport(&in_ep_, reports, 4, &count))) {
                close_device(true);
                return;
            }
            bool fatal_error = false;
            for (u32 r = 0; r < count; ++r) {
                std::size_t slot = 0;
                bool matched = false;
                for (std::size_t s = 0; s < rx_urb_slots_; ++s) {
                    if (rx_slot_pending_[s] && rx_slot_xfer_id_[s] == reports[r].xferId) {
                        slot = s;
                        matched = true;
                        break;
                    }
                }
                if (!matched) {
                    if (R_FAILED(reports[r].res)) {
                        fatal_error = true;
                        break;
                    }
                    continue;
                }
                rx_slot_pending_[slot] = false;
                if (R_FAILED(reports[r].res)) {
                    fatal_error = true;
                    break;
                }
                if (reports[r].transferredSize > 0) {
                    const u32 safe_len = std::min<u32>(reports[r].transferredSize, static_cast<u32>(kRxSlotStride));
                    handle_packet(rx_buf_ + slot * kRxSlotStride, safe_len);
                }
            }
            if (fatal_error) {
                close_device(true);
                return;
            }
            if (!ensure_rx_posted()) {
                close_device(true);
                return;
            }
        }
        pump_out_queue();
    }

    void handle_packet(const u8* data, u32 len) {
        const bool was_connected = state_.connected;
        UsbGamepadState next = state_;
        bool parsed = false;
        switch (proto_) {
            case UsbGamepadProtocol::XInput360:
                parsed = parse_xinput360_report(data, len, next);
                break;
            case UsbGamepadProtocol::XInput360Wireless:
                parsed = parse_xinput360_wireless_report(data, len, next);
                if (!parsed && !next.connected && was_connected) {
                    state_ = {};
                    ++epoch_;
                    return;
                }
                break;
            case UsbGamepadProtocol::XboxOneGip:
                if (len >= 4 && (data[1] & 0x10u) != 0u) {
                    // Reply to GIP_OPT_ACK so Series X|S / One S firmwares never stall input.
                    const u8 ack[13] = {
                        0x01, 0x20, data[2], 0x09,
                        0x00, data[0], 0x20, data[3], 0x00, 0x00, 0x00, 0x00, 0x00
                    };
                    enqueue_out_packet(ack, sizeof(ack));
                }
                if (len >= 4 && data[0] == 0x02u) {
                    queue_gip_power_on();
                }
                parsed = parse_xbox_one_gip_report(data, len, next);
                if (parsed) gip_input_seen_ = true;
                break;
            case UsbGamepadProtocol::DualShock4:
                parsed = parse_dualshock4_report(data, len, next);
                break;
            case UsbGamepadProtocol::DualSense:
                parsed = parse_dualsense_report(data, len, next);
                break;
            case UsbGamepadProtocol::GameCubeAdapter:
                parsed = parse_gc_adapter_report(data, len, gc_calib_, next);
                if (!parsed && len >= 37 && data[0] == 0x21u) {
                    if (was_connected) ++epoch_;
                    state_ = {};
                    return;
                }
                break;
            case UsbGamepadProtocol::GenericHid:
                parsed = parse_generic_hid_report(hid_layout_, data, len, next, &hid_polarity_);
                break;
            default:
                break;
        }
        if (parsed) {
            if (!was_connected && next.connected) ++epoch_;
            state_ = next;
        }
    }

    bool initialized_ = false;
    bool acquired_ = false;
    bool has_in_ep_ = false;
    bool has_out_ep_ = false;
    bool tx_pending_ = false;
    bool pending_initial_scan_ = true;
    bool gip_input_seen_ = false;
    bool active_now_ = false;
    int scan_countdown_ = 0;
    int gip_init_retry_frames_ = 0;
    int gip_retries_left_ = 0;
    u8 gip_seq_ = 1;
    std::size_t rx_urb_slots_ = kRxSlots;
    std::array<bool, kRxSlots> rx_slot_pending_{};
    std::array<u32, kRxSlots> rx_slot_xfer_id_{};
    std::array<PendingOutPkt, 8> out_queue_{};
    std::size_t out_queue_count_ = 0;
    std::array<s32, 32> rejected_ids_{};
    std::size_t rejected_count_ = 0;
    Event avail_ev_[2]{};
    bool avail_ev_ready_[2]{false, false};
    u32 rx_pkt_size_ = 64;
    u64 rx_seq_ = 0;
    u64 tx_seq_ = 0;
    u64 epoch_ = 0;
    u16 vid_ = 0;
    u16 pid_ = 0;
    UsbGamepadProtocol proto_ = UsbGamepadProtocol::None;
    HidReportLayout hid_layout_{};
    HidPedalPolarityState hid_polarity_{};
    GcAdapterCalibState gc_calib_{};
    StickActivityLatch stick_latch_{};
    UsbGamepadState state_{};
    UsbGamepadState exposed_state_{};
    std::uint64_t buttons_prev_ = 0;
    UsbHsClientIfSession if_session_{};
    UsbHsClientEpSession in_ep_{};
    UsbHsClientEpSession out_ep_{};
    u8* rx_buf_ = nullptr;
    u8* tx_buf_ = nullptr;
};

} // namespace switch_usb_simwheel
#endif
