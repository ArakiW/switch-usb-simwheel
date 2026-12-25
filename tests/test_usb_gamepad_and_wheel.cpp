// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#include "switch_usb_simwheel/simwheel.hpp"
#include "test_framework.hpp"
#include <array>
#include <cmath>
#include <cstdint>

using namespace switch_usb_simwheel;

namespace {

void test_trigger_normalization() {
    EXPECT_NEAR(normalize_analog_trigger(0.f, 255.f), 0.f, 1e-6f);
    EXPECT_NEAR(normalize_analog_trigger(5.f, 255.f), 0.f, 1e-6f);
    const float q = normalize_analog_trigger(64.f, 255.f);
    const float h = normalize_analog_trigger(128.f, 255.f);
    const float tq = normalize_analog_trigger(192.f, 255.f);
    EXPECT(q > 0.20f && q < 0.30f);
    EXPECT(h > 0.45f && h < 0.56f);
    EXPECT(tq > 0.72f && tq < 0.84f);
    EXPECT_NEAR((h - q), (tq - h), 0.01f);
    EXPECT_NEAR(normalize_analog_trigger(248.f, 255.f), 1.f, 1e-6f);
    EXPECT_NEAR(normalize_analog_trigger(255.f, 255.f), 1.f, 1e-6f);
    EXPECT_NEAR(normalize_analog_trigger(0.f, 32767.f), 0.f, 1e-6f);
    const float gc_mid = normalize_analog_trigger(16384.f, 32767.f);
    EXPECT(gc_mid > 0.45f && gc_mid < 0.56f);
    EXPECT_NEAR(normalize_analog_trigger(32000.f, 32767.f), 1.f, 1e-6f);
}

void test_interface_classification() {
    // Native Nintendo Switch Pro Controller stays with Horizon OS hid.
    EXPECT(classify_usb_gamepad_interface(0x057E, 0x2009, 0x03, 0x00, 0x00) == UsbGamepadProtocol::None);
    // GameCube USB Adapter admitted only if Horizon hid didn't claim it.
    EXPECT(classify_usb_gamepad_interface(0x057E, 0x0337, 0x03, 0x00, 0x00) == UsbGamepadProtocol::GameCubeAdapter);
    // Xbox 360 / XInput controllers (wired & wireless).
    EXPECT(classify_usb_gamepad_interface(0x045E, 0x028E, 0xFF, 0x5D, 0x01) == UsbGamepadProtocol::XInput360);
    EXPECT(classify_usb_gamepad_interface(0x2DC8, 0x3106, 0xFF, 0x5D, 0x01) == UsbGamepadProtocol::XInput360);
    EXPECT(classify_usb_gamepad_interface(0x045E, 0x0719, 0xFF, 0x5D, 0x81) == UsbGamepadProtocol::XInput360Wireless);
    // Xbox One / Series GIP.
    EXPECT(classify_usb_gamepad_interface(0x045E, 0x0B12, 0xFF, 0x47, 0xD0) == UsbGamepadProtocol::XboxOneGip);
    // Sony DualShock 4 & DualSense HID interface (rejecting USB audio class 0x01).
    EXPECT(classify_usb_gamepad_interface(0x054C, 0x09CC, 0x03, 0x00, 0x00) == UsbGamepadProtocol::DualShock4);
    EXPECT(classify_usb_gamepad_interface(0x054C, 0x0CE6, 0x03, 0x00, 0x00) == UsbGamepadProtocol::DualSense);
    EXPECT(classify_usb_gamepad_interface(0x054C, 0x0CE6, 0x01, 0x01, 0x00) == UsbGamepadProtocol::None);
    // Generic USB HID racing wheel allowed; Boot Keyboard (1) & Mouse (2) rejected.
    EXPECT(classify_usb_gamepad_interface(0x046D, 0xC24F, 0x03, 0x00, 0x00) == UsbGamepadProtocol::GenericHid);
    EXPECT(classify_usb_gamepad_interface(0x046D, 0xC31C, 0x03, 0x01, 0x01) == UsbGamepadProtocol::None);
    EXPECT(classify_usb_gamepad_interface(0x046D, 0xC077, 0x03, 0x01, 0x02) == UsbGamepadProtocol::None);
}

void test_xinput360_and_wireless() {
    std::array<std::uint8_t, 20> pkt{};
    pkt[0] = 0x00; pkt[1] = 0x14;
    pkt[2] = 0x01 | 0x10;
    pkt[3] = 0x20 | 0x02;
    pkt[4] = 96;
    pkt[5] = 192;
    pkt[6] = 0x00; pkt[7] = 0x40;
    pkt[8] = 0x00; pkt[9] = 0xE0;
    UsbGamepadState s{};
    EXPECT(parse_xinput360_report(pkt.data(), pkt.size(), s));
    EXPECT(s.connected && s.has_analog_triggers);
    EXPECT((s.buttons & pad_bits::Up) != 0);
    EXPECT((s.buttons & pad_bits::Plus) != 0);
    EXPECT((s.buttons & pad_bits::A) != 0);
    EXPECT((s.buttons & pad_bits::R) != 0);
    EXPECT(s.analog_brake > 0.32f && s.analog_brake < 0.42f);
    EXPECT(s.analog_throttle > 0.72f && s.analog_throttle < 0.82f);
    EXPECT(s.lx == 16384 && s.ly == -8192);

    std::array<std::uint8_t, 29> wpkt{};
    wpkt[0] = 0x00; wpkt[1] = 0x01; wpkt[4] = 0x00; wpkt[5] = 0x13;
    for (std::size_t i = 0; i < 12; ++i) wpkt[6 + i] = pkt[2 + i];
    UsbGamepadState ws{};
    EXPECT(parse_xinput360_wireless_report(wpkt.data(), wpkt.size(), ws));
    EXPECT(ws.connected);
    EXPECT_NEAR(ws.analog_brake, s.analog_brake, 1e-6f);
    EXPECT_NEAR(ws.analog_throttle, s.analog_throttle, 1e-6f);
    EXPECT(ws.lx == 16384);

    const std::array<std::uint8_t, 4> drop_pkt{0x08, 0x00, 0x00, 0x00};
    EXPECT(!parse_xinput360_wireless_report(drop_pkt.data(), drop_pkt.size(), ws));
    EXPECT(!ws.connected);
}

void test_xbox_one_gip() {
    std::array<std::uint8_t, 18> pkt{};
    pkt[0] = 0x20;
    pkt[4] = 0x04 | 0x20;
    pkt[5] = 0x08 | 0x10;
    pkt[6] = 0x00; pkt[7] = 0x02;
    pkt[8] = 0x00; pkt[9] = 0x01;
    pkt[10] = 0x00; pkt[11] = 0xC0;
    UsbGamepadState s{};
    EXPECT(parse_xbox_one_gip_report(pkt.data(), pkt.size(), s));
    EXPECT(s.connected && s.has_analog_triggers);
    EXPECT((s.buttons & pad_bits::Plus) != 0);
    EXPECT((s.buttons & pad_bits::A) != 0);
    EXPECT((s.buttons & pad_bits::Right) != 0);
    EXPECT((s.buttons & pad_bits::L) != 0);
    EXPECT(s.analog_brake > 0.46f && s.analog_brake < 0.56f);
    EXPECT(s.analog_throttle > 0.20f && s.analog_throttle < 0.29f);
    EXPECT(s.lx == -16384);
}

void test_dualshock4_and_dualsense() {
    std::array<std::uint8_t, 64> ds4{};
    ds4[0] = 0x01;
    ds4[1] = 255; ds4[2] = 0; ds4[3] = 128; ds4[4] = 128;
    ds4[5] = 0x02 | 0x40;
    ds4[6] = 0x20 | 0x02;
    ds4[8] = 128; ds4[9] = 255;
    UsbGamepadState s4{};
    EXPECT(parse_dualshock4_report(ds4.data(), ds4.size(), s4));
    EXPECT(s4.connected && s4.has_analog_triggers);
    EXPECT(s4.lx > 32000 && s4.ly > 32000);
    EXPECT((s4.buttons & pad_bits::Right) != 0);
    EXPECT((s4.buttons & pad_bits::A) != 0);
    EXPECT((s4.buttons & pad_bits::Plus) != 0);
    EXPECT(s4.analog_brake > 0.45f && s4.analog_brake < 0.56f);
    EXPECT_NEAR(s4.analog_throttle, 1.f, 1e-6f);

    std::array<std::uint8_t, 64> ds5{};
    ds5[0] = 0x01;
    ds5[1] = 0; ds5[2] = 255; ds5[3] = 128; ds5[4] = 128;
    ds5[5] = 64; ds5[6] = 192;
    ds5[8] = 0x00 | 0x20;
    ds5[9] = 0x01 | 0x10;
    UsbGamepadState s5{};
    EXPECT(parse_dualsense_report(ds5.data(), ds5.size(), s5));
    EXPECT(s5.connected && s5.has_analog_triggers);
    EXPECT(s5.lx < -32000 && s5.ly < -32000);
    EXPECT((s5.buttons & pad_bits::Up) != 0);
    EXPECT((s5.buttons & pad_bits::B) != 0);
    EXPECT((s5.buttons & pad_bits::L) != 0);
    EXPECT((s5.buttons & pad_bits::Minus) != 0);
    EXPECT(s5.analog_brake > 0.20f && s5.analog_brake < 0.29f);
    EXPECT(s5.analog_throttle > 0.72f && s5.analog_throttle < 0.84f);
}

void test_gc_adapter_tare_and_triggers() {
    GcAdapterCalibState calib{};
    std::array<std::uint8_t, 37> pkt{};
    pkt[0] = 0x21;
    pkt[1] = 0x10;
    pkt[4] = 128; pkt[5] = 128; pkt[6] = 128; pkt[7] = 128;
    pkt[8] = 28; pkt[9] = 26;
    UsbGamepadState s{};
    EXPECT(parse_gc_adapter_report(pkt.data(), pkt.size(), calib, s));
    EXPECT(s.connected && s.has_analog_triggers);
    EXPECT_NEAR(s.analog_brake, 0.f, 1e-6f);
    EXPECT_NEAR(s.analog_throttle, 0.f, 1e-6f);

    pkt[8] = 120; pkt[9] = 215;
    EXPECT(parse_gc_adapter_report(pkt.data(), pkt.size(), calib, s));
    EXPECT(s.analog_brake > 0.40f && s.analog_brake < 0.60f);
    EXPECT_NEAR(s.analog_throttle, 1.f, 1e-6f);

    pkt[1] = 0x00;
    EXPECT(!parse_gc_adapter_report(pkt.data(), pkt.size(), calib, s));
    EXPECT(!s.connected);
}

void test_generic_hid_gamepad_and_wheel_descriptors() {
    constexpr std::uint8_t gamepad_desc[] = {
        0x05, 0x01, 0x09, 0x05, 0xA1, 0x01,
        0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x06,
        0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35, 0x09, 0x33, 0x09, 0x34,
        0x81, 0x02,
        0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x75, 0x04, 0x95, 0x01, 0x81, 0x02,
        0x05, 0x09, 0x19, 0x01, 0x29, 0x0C, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0C, 0x81, 0x02,
        0xC0
    };
    HidReportLayout gp_layout{};
    EXPECT(parse_hid_report_descriptor(gamepad_desc, sizeof(gamepad_desc), gp_layout));
    EXPECT(gp_layout.valid && gp_layout.has_analog_triggers);
    const std::uint8_t gp_rep[8] = {192, 128, 128, 128, 100, 200, 0x42, 0x22};
    UsbGamepadState gs{};
    EXPECT(parse_generic_hid_report(gp_layout, gp_rep, sizeof(gp_rep), gs));
    EXPECT(gs.connected && gs.has_analog_triggers);
    EXPECT(gs.lx > 15000);
    EXPECT(gs.analog_brake > 0.35f && gs.analog_brake < 0.45f);
    EXPECT(gs.analog_throttle > 0.75f && gs.analog_throttle < 0.87f);
    EXPECT((gs.buttons & pad_bits::Right) != 0);
    EXPECT((gs.buttons & pad_bits::A) != 0);
    EXPECT((gs.buttons & pad_bits::R) != 0);
    EXPECT((gs.buttons & pad_bits::Plus) != 0);

    // USB Sim-Racing Wheel descriptor (Usage Page 0x02: Steering, Accel, Brake, Clutch)
    constexpr std::uint8_t wheel_desc[] = {
        0x05, 0x01, 0x09, 0x04, 0xA1, 0x01,
        0x05, 0x02,
        0x15, 0x00, 0x26, 0xFF, 0x03,
        0x75, 0x10, 0x95, 0x04,
        0x09, 0xC8, 0x09, 0xC4, 0x09, 0xC5, 0x09, 0xC6,
        0x81, 0x02,
        0xC0
    };
    HidReportLayout wh_layout{};
    EXPECT(parse_hid_report_descriptor(wheel_desc, sizeof(wheel_desc), wh_layout));
    EXPECT(wh_layout.valid && wh_layout.has_analog_triggers && wh_layout.clutch.present);
    const std::uint8_t wh_rep[8] = {0x00, 0x03, 0x00, 0x02, 0x00, 0x01, 0xFF, 0x03};
    UsbGamepadState ws{};
    EXPECT(parse_generic_hid_report(wh_layout, wh_rep, sizeof(wh_rep), ws));
    EXPECT(ws.lx > 15000 && ws.lx < 17500);
    EXPECT(ws.analog_throttle > 0.46f && ws.analog_throttle < 0.56f);
    EXPECT(ws.analog_brake > 0.20f && ws.analog_brake < 0.29f);
    EXPECT_NEAR(ws.analog_clutch, 1.f, 1e-6f);

    // Mouse HID descriptor must be rejected.
    constexpr std::uint8_t mouse_desc[] = {
        0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
        0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
        0xC0
    };
    HidReportLayout mouse_layout{};
    EXPECT(!parse_hid_report_descriptor(mouse_desc, sizeof(mouse_desc), mouse_layout));

    // Composite descriptor + active-low racing pedals auto-polarity tare.
    constexpr std::uint8_t composite_desc[] = {
        0x05, 0x01, 0x09, 0x05, 0xA1, 0x01,
        0x85, 0x01,
        0x15, 0x81, 0x25, 0x7F,
        0x75, 0x08, 0x95, 0x02, 0x09, 0x30, 0x09, 0x31, 0x81, 0x02,
        0x25, 0xFF, 0x15, 0x00,
        0x05, 0x02, 0x75, 0x08, 0x95, 0x02, 0x09, 0xC4, 0x09, 0xC5, 0x81, 0x02,
        0xC0,
        0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
        0x85, 0x02,
        0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x02, 0x09, 0x32, 0x09, 0x35, 0x81, 0x02,
        0xC0
    };
    HidReportLayout comp_layout{};
    EXPECT(parse_hid_report_descriptor(composite_desc, sizeof(composite_desc), comp_layout));
    EXPECT(comp_layout.valid && comp_layout.uses_report_ids && comp_layout.primary_report_id == 1);
    EXPECT(!comp_layout.rx.present && !comp_layout.ry.present);
    EXPECT(comp_layout.throttle.logical_min == 0 && comp_layout.throttle.logical_max == 255);

    HidPedalPolarityState pol{};
    UsbGamepadState cs{};
    const std::uint8_t rep_rest[5] = {0x01, 0, 0, 255, 255};
    EXPECT(parse_generic_hid_report(comp_layout, rep_rest, sizeof(rep_rest), cs, &pol));
    EXPECT(pol.checked && pol.active_low);
    EXPECT_NEAR(cs.analog_throttle, 0.f, 1e-6f);
    EXPECT_NEAR(cs.analog_brake, 0.f, 1e-6f);
    EXPECT(cs.has_dedicated_pedal_axes && cs.raw_pedal_throttle_axis > 32000);

    const std::uint8_t rep_press[5] = {0x01, 0, 0, 128, 0};
    EXPECT(parse_generic_hid_report(comp_layout, rep_press, sizeof(rep_press), cs, &pol));
    EXPECT(cs.analog_throttle > 0.45f && cs.analog_throttle < 0.56f);
    EXPECT_NEAR(cs.analog_brake, 1.f, 1e-6f);

    StickActivityLatch latch{};
    EXPECT(!latch.update(true, 9500, -1200, 0, 0));
    EXPECT(!latch.update(true, 9650, -1100, 0, 0));
    EXPECT(latch.update(true, 15000, -1100, 0, 0));
    EXPECT(latch.update(true, 11000, 0, 0, 0));
    EXPECT(!latch.update(true, 1000, 0, 0, 0));
}

void test_linear_trigger_driving_pipeline_and_release_gate() {
    DrivingSettings settings{};
    DrivingControls mapper;
    MenuDriveReleaseGate gate;

    DrivingButtons held{};
    held.zr = true;
    held.zl = true;
    const auto frame = mapper.update(settings, held, -0.35f, 0.f, true, 0.25f, 0.60f, true, 0.50f);
    EXPECT_NEAR(frame.drive.steer, -0.35f, 1e-6f);
    EXPECT_NEAR(frame.drive.throttle, 0.25f, 1e-6f);
    EXPECT_NEAR(frame.drive.brake, 0.60f, 1e-6f);
    EXPECT_NEAR(frame.drive.clutch, 0.50f, 1e-6f);

    const auto dig = mapper.update(settings, held, 0.f, 0.f, true, 0.f, 0.f, false);
    EXPECT_NEAR(dig.drive.throttle, 1.f, 1e-6f);
    EXPECT_NEAR(dig.drive.brake, 1.f, 1e-6f);

    const std::uint64_t mask = pad_bits::ZR | pad_bits::ZL;
    auto cap = gate.filter(true, pad_bits::ZR, mask, 0.f, 0.f, 0.f, 0.f, 0.70f, 0.f, true);
    EXPECT_NEAR(cap.analog_throttle, 0.f, 1e-6f);
    auto post = gate.filter(false, pad_bits::ZR | pad_bits::ZL, mask, 0.f, 0.f, 0.f, 0.f, 0.70f, 0.45f, true);
    EXPECT(post.has_analog_triggers);
    EXPECT_NEAR(post.analog_throttle, 0.f, 1e-6f);
    EXPECT_NEAR(post.analog_brake, 0.45f, 1e-6f);
    gate.filter(false, 0, mask, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, true);
    auto live = gate.filter(false, pad_bits::ZR, mask, 0.f, 0.f, 0.f, 0.f, 0.35f, 0.f, true);
    EXPECT_NEAR(live.analog_throttle, 0.35f, 1e-6f);

    ExternalDriveProfile prof{};
    ExternalDriveState ext{};
    ExternalDriveFrame ef{};
    ef.connected = true; ef.device_epoch = 7;
    ef.has_analog_triggers = true;
    ext.update(prof, ef, settings, true);
    ef.analog_throttle = 0.42f;
    ef.analog_brake = 0.18f;
    ef.analog_clutch = 0.75f;
    ef.buttons.zr = true;
    const auto eo = ext.update(prof, ef, settings, true);
    EXPECT_NEAR(eo.controls.drive.throttle, 0.42f, 1e-6f);
    EXPECT_NEAR(eo.controls.drive.brake, 0.18f, 1e-6f);
    EXPECT_NEAR(eo.controls.drive.clutch, 0.75f, 1e-6f);
}

} // namespace

int main() {
    RUN(test_trigger_normalization);
    RUN(test_interface_classification);
    RUN(test_xinput360_and_wireless);
    RUN(test_xbox_one_gip);
    RUN(test_dualshock4_and_dualsense);
    RUN(test_gc_adapter_tare_and_triggers);
    RUN(test_generic_hid_gamepad_and_wheel_descriptors);
    RUN(test_linear_trigger_driving_pipeline_and_release_gate);
    return test::report();
}
