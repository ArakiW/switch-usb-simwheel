// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace switch_usb_simwheel {

// Portable bit positions matching libnx HidNpadButton so host unit tests and
// Nintendo Switch runtime share one exact button bitmask without requiring <switch.h>.
namespace pad_bits {
inline constexpr std::uint64_t A      = 1ull << 0;
inline constexpr std::uint64_t B      = 1ull << 1;
inline constexpr std::uint64_t X      = 1ull << 2;
inline constexpr std::uint64_t Y      = 1ull << 3;
inline constexpr std::uint64_t StickL = 1ull << 4;
inline constexpr std::uint64_t StickR = 1ull << 5;
inline constexpr std::uint64_t L      = 1ull << 6;
inline constexpr std::uint64_t R      = 1ull << 7;
inline constexpr std::uint64_t ZL     = 1ull << 8;
inline constexpr std::uint64_t ZR     = 1ull << 9;
inline constexpr std::uint64_t Plus   = 1ull << 10;
inline constexpr std::uint64_t Minus  = 1ull << 11;
inline constexpr std::uint64_t Left   = 1ull << 12;
inline constexpr std::uint64_t Up     = 1ull << 13;
inline constexpr std::uint64_t Right  = 1ull << 14;
inline constexpr std::uint64_t Down   = 1ull << 15;
} // namespace pad_bits

enum class UsbGamepadProtocol : std::uint8_t {
    None = 0,
    XInput360,
    XInput360Wireless,
    XboxOneGip,
    DualShock4,
    DualSense,
    GameCubeAdapter,
    GenericHid,
};

inline const char* usb_gamepad_protocol_name(UsbGamepadProtocol p) {
    switch (p) {
        case UsbGamepadProtocol::XInput360:         return "xinput360";
        case UsbGamepadProtocol::XInput360Wireless: return "xinput360_wireless";
        case UsbGamepadProtocol::XboxOneGip:        return "xbox_one_gip";
        case UsbGamepadProtocol::DualShock4:        return "dualshock4";
        case UsbGamepadProtocol::DualSense:         return "dualsense";
        case UsbGamepadProtocol::GameCubeAdapter:   return "gamecube_adapter";
        case UsbGamepadProtocol::GenericHid:        return "generic_hid";
        default:                                    return "none";
    }
}

struct UsbGamepadState {
    bool connected = false;
    bool has_analog_triggers = false;
    bool has_dedicated_pedal_axes = false;
    std::uint64_t buttons = 0;
    std::int32_t lx = 0; // -32767..32767 (right positive; steering axis for wheels)
    std::int32_t ly = 0; // -32767..32767 (up positive)
    std::int32_t rx = 0; // -32767..32767 (right positive)
    std::int32_t ry = 0; // -32767..32767 (up positive)
    std::int32_t raw_pedal_throttle_axis = 0; // -32767..32767 for calibration wizard
    std::int32_t raw_pedal_brake_axis = 0;    // -32767..32767 for calibration wizard
    float analog_throttle = 0.f; // 0..1 linear throttle trigger / accelerator pedal
    float analog_brake = 0.f;    // 0..1 linear brake trigger / brake pedal
    float analog_clutch = 0.f;   // 0..1 linear clutch pedal (if present)
};

// Guards cross-device ownership arbitration against static stick drift:
// An untouched controller resting at a drifted stick offset (> 8000) will not
// claim activity until the stick actually moves (> 3500 delta from baseline),
// then stays latched while deflected (> 6000) and rearms near center (<= 5000).
struct StickActivityLatch {
    bool seeded = false;
    bool engaged = false;
    std::int32_t base_lx = 0, base_ly = 0, base_rx = 0, base_ry = 0;

    void reset() { *this = StickActivityLatch{}; }

    bool update(bool connected, std::int32_t lx, std::int32_t ly, std::int32_t rx, std::int32_t ry) {
        if (!connected) {
            reset();
            return false;
        }
        const int mag = std::max({std::abs(lx), std::abs(ly), std::abs(rx), std::abs(ry)});
        if (!seeded) {
            seeded = true;
            base_lx = lx; base_ly = ly; base_rx = rx; base_ry = ry;
            engaged = false;
            return false;
        }
        if (engaged) {
            if (mag <= 5000) {
                engaged = false;
                base_lx = lx; base_ly = ly; base_rx = rx; base_ry = ry;
            }
            return engaged;
        }
        const int delta = std::max({
            std::abs(lx - base_lx), std::abs(ly - base_ly),
            std::abs(rx - base_rx), std::abs(ry - base_ry)
        });
        if (mag > 8000 && delta > 3500) {
            engaged = true;
            return true;
        }
        if (mag <= 5000) {
            base_lx = lx; base_ly = ly; base_rx = rx; base_ry = ry;
        }
        return false;
    }
};

// Shared linear trigger/pedal normalization used by both Switch NpadGc
// (padGetGcTriggerPos 0..0x7FFF) and direct USB controllers (0..255 / 0..1023 / 0..65535).
// Applies a small rest deadzone and slight top-end headroom so worn or Hall-effect
// pedals/triggers reliably reach both exact 0.00 at rest and exact 1.00 at full travel
// while remaining strictly linear across the active range.
inline float normalize_analog_trigger(float raw, float max_raw,
                                      float deadzone = 0.025f,
                                      float full_scale = 0.96f) {
    if (!std::isfinite(raw) || !std::isfinite(max_raw) || max_raw <= 0.f) return 0.f;
    const float v = std::clamp(raw / max_raw, 0.f, 1.f);
    if (v <= deadzone) return 0.f;
    const float span = std::max(0.05f, full_scale - deadzone);
    return std::clamp((v - deadzone) / span, 0.f, 1.f);
}

inline std::int32_t usb_stick_u8_to_s16(std::uint8_t v, bool invert) {
    int delta = int(v) - 128;
    if (invert) delta = -delta;
    const int scaled = delta * 256;
    return std::clamp(scaled, -32767, 32767);
}

inline std::int32_t usb_clamp_s16(std::int16_t v) {
    return std::clamp(int(v), -32767, 32767);
}

inline std::int16_t usb_read_s16_le(const std::uint8_t* p) {
    return static_cast<std::int16_t>(
        static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8));
}

inline std::uint16_t usb_read_u16_le(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8));
}

inline std::uint64_t usb_hat_to_dpad(std::uint8_t hat) {
    using namespace pad_bits;
    switch (hat & 0x0Fu) {
        case 0: return Up;
        case 1: return Up | Right;
        case 2: return Right;
        case 3: return Down | Right;
        case 4: return Down;
        case 5: return Down | Left;
        case 6: return Left;
        case 7: return Up | Left;
        default: return 0;
    }
}

inline UsbGamepadProtocol classify_usb_gamepad_interface(
    std::uint16_t vid, std::uint16_t pid,
    std::uint8_t iface_class, std::uint8_t iface_subclass, std::uint8_t iface_protocol) {
    // Let Horizon OS hid handle native Nintendo Switch controllers (Pro, Joy-Con,
    // NSO). Only admit the Wii U / Switch GameCube USB Adapter if Horizon did
    // not already claim it.
    if (vid == 0x057Eu) {
        if (pid == 0x0337u && iface_class == 0x03u) return UsbGamepadProtocol::GameCubeAdapter;
        return UsbGamepadProtocol::None;
    }
    // Xbox 360 & standard third-party XInput controllers (8BitDo, GameSir,
    // Flydigi, Gulikit, Beitong, Razer, Logitech F310/F710, 2.4G dongles).
    if (iface_class == 0xFFu && iface_subclass == 0x5Du && iface_protocol == 0x01u)
        return UsbGamepadProtocol::XInput360;
    if (iface_class == 0xFFu && iface_subclass == 0x5Du && iface_protocol == 0x81u)
        return UsbGamepadProtocol::XInput360Wireless;
    // Xbox One / Xbox Series S|X (Microsoft GIP).
    if (iface_class == 0xFFu && iface_subclass == 0x47u && iface_protocol == 0xD0u)
        return UsbGamepadProtocol::XboxOneGip;
    // Sony DualSense / DualSense Edge (HID interface only; ignore USB audio).
    if (vid == 0x054Cu && (pid == 0x0CE6u || pid == 0x0DF2u) && iface_class == 0x03u)
        return UsbGamepadProtocol::DualSense;
    // Sony DualShock 4 (v1, v2, official wireless USB dongle).
    if (vid == 0x054Cu && (pid == 0x05C4u || pid == 0x09CCu || pid == 0x0BA0u) && iface_class == 0x03u)
        return UsbGamepadProtocol::DualShock4;
    // Generic USB HID gamepads / joysticks / sim-racing wheels (exclude Boot
    // Keyboard protocol=1 and Boot Mouse protocol=2; report descriptor parser
    // further verifies Application Collection is Joystick/Gamepad/Multi-Axis).
    if (iface_class == 0x03u && iface_protocol == 0x00u)
        return UsbGamepadProtocol::GenericHid;
    return UsbGamepadProtocol::None;
}

inline bool usb_gamepad_state_is_active(const UsbGamepadState& s) {
    if (!s.connected) return false;
    return (s.buttons != 0) ||
           std::abs(s.lx) > 8000 || std::abs(s.ly) > 8000 ||
           std::abs(s.rx) > 8000 || std::abs(s.ry) > 8000 ||
           s.analog_throttle > 0.08f || s.analog_brake > 0.08f;
}

inline bool parse_xinput360_report(const std::uint8_t* data, std::size_t len, UsbGamepadState& out) {
    if (!data || len < 20) return false;
    if (data[0] != 0x00u || data[1] < 0x14u) return false;
    using namespace pad_bits;
    std::uint64_t b = 0;
    const std::uint8_t b0 = data[2];
    const std::uint8_t b1 = data[3];
    if (b0 & 0x01u) b |= Up;
    if (b0 & 0x02u) b |= Down;
    if (b0 & 0x04u) b |= Left;
    if (b0 & 0x08u) b |= Right;
    if (b0 & 0x10u) b |= Plus;
    if (b0 & 0x20u) b |= Minus;
    if (b0 & 0x40u) b |= StickL;
    if (b0 & 0x80u) b |= StickR;
    if (b1 & 0x01u) b |= L;
    if (b1 & 0x02u) b |= R;
    // Physical Nintendo Switch diamond alignment (East=A, South=B, North=X, West=Y).
    if (b1 & 0x20u) b |= A; // Xbox B -> Switch A (East)
    if (b1 & 0x10u) b |= B; // Xbox A -> Switch B (South)
    if (b1 & 0x80u) b |= X; // Xbox Y -> Switch X (North)
    if (b1 & 0x40u) b |= Y; // Xbox X -> Switch Y (West)
    const float lt = normalize_analog_trigger(float(data[4]), 255.f);
    const float rt = normalize_analog_trigger(float(data[5]), 255.f);
    if (lt > 0.25f) b |= ZL;
    if (rt > 0.25f) b |= ZR;
    out.connected = true;
    out.has_analog_triggers = true;
    out.buttons = b;
    out.analog_brake = lt;
    out.analog_throttle = rt;
    out.analog_clutch = 0.f;
    out.lx = usb_clamp_s16(usb_read_s16_le(data + 6));
    out.ly = usb_clamp_s16(usb_read_s16_le(data + 8));
    out.rx = usb_clamp_s16(usb_read_s16_le(data + 10));
    out.ry = usb_clamp_s16(usb_read_s16_le(data + 12));
    return true;
}

inline bool parse_xinput360_wireless_report(const std::uint8_t* data, std::size_t len, UsbGamepadState& out) {
    if (!data || len < 2) return false;
    // Wireless receiver link-status packet (0x08): bit 7 indicates controller presence.
    if (data[0] == 0x08u) {
        if ((data[1] & 0x80u) == 0u) out = UsbGamepadState{};
        return false;
    }
    if (len < 20) return false;
    // Wireless receiver gamepad data packets: data[0]==0x00, (data[1]&0x01)!=0,
    // and embedded 16-byte controller state starting at byte 4 with header 0x00 0x13.
    if (data[0] != 0x00u || (data[1] & 0x01u) == 0u) return false;
    if (data[4] != 0x00u || data[5] < 0x13u) return false;
    std::uint8_t synth[20]{};
    synth[0] = 0x00u;
    synth[1] = 0x14u;
    const std::size_t copy_n = std::min<std::size_t>(18, len - 6);
    std::memcpy(synth + 2, data + 6, copy_n);
    return parse_xinput360_report(synth, sizeof(synth), out);
}

inline bool parse_xbox_one_gip_report(const std::uint8_t* data, std::size_t len, UsbGamepadState& out) {
    if (!data || len < 18) return false;
    if (data[0] != 0x20u) return false; // GIP_CMD_INPUT
    using namespace pad_bits;
    std::uint64_t b = 0;
    const std::uint8_t b0 = data[4];
    const std::uint8_t b1 = data[5];
    if (b0 & 0x04u) b |= Plus;  // Menu / Start
    if (b0 & 0x08u) b |= Minus; // View / Back
    if (b0 & 0x20u) b |= A;     // Xbox B -> Switch A (East)
    if (b0 & 0x10u) b |= B;     // Xbox A -> Switch B (South)
    if (b0 & 0x80u) b |= X;     // Xbox Y -> Switch X (North)
    if (b0 & 0x40u) b |= Y;     // Xbox X -> Switch Y (West)
    if (b1 & 0x01u) b |= Up;
    if (b1 & 0x02u) b |= Down;
    if (b1 & 0x04u) b |= Left;
    if (b1 & 0x08u) b |= Right;
    if (b1 & 0x10u) b |= L;
    if (b1 & 0x20u) b |= R;
    if (b1 & 0x40u) b |= StickL;
    if (b1 & 0x80u) b |= StickR;
    const std::uint16_t raw_lt = usb_read_u16_le(data + 6) & 0x03FFu;
    const std::uint16_t raw_rt = usb_read_u16_le(data + 8) & 0x03FFu;
    const float lt = normalize_analog_trigger(float(raw_lt), 1023.f);
    const float rt = normalize_analog_trigger(float(raw_rt), 1023.f);
    if (lt > 0.25f) b |= ZL;
    if (rt > 0.25f) b |= ZR;
    out.connected = true;
    out.has_analog_triggers = true;
    out.buttons = b;
    out.analog_brake = lt;
    out.analog_throttle = rt;
    out.analog_clutch = 0.f;
    out.lx = usb_clamp_s16(usb_read_s16_le(data + 10));
    out.ly = usb_clamp_s16(usb_read_s16_le(data + 12));
    out.rx = usb_clamp_s16(usb_read_s16_le(data + 14));
    out.ry = usb_clamp_s16(usb_read_s16_le(data + 16));
    return true;
}

inline bool parse_dualshock4_report(const std::uint8_t* data, std::size_t len, UsbGamepadState& out) {
    if (!data || len < 10 || data[0] != 0x01u) return false;
    using namespace pad_bits;
    std::uint64_t b = usb_hat_to_dpad(data[5] & 0x0Fu);
    if (data[5] & 0x40u) b |= A;      // Circle -> Switch A (East)
    if (data[5] & 0x20u) b |= B;      // Cross  -> Switch B (South)
    if (data[5] & 0x80u) b |= X;      // Triangle -> Switch X (North)
    if (data[5] & 0x10u) b |= Y;      // Square -> Switch Y (West)
    if (data[6] & 0x01u) b |= L;      // L1
    if (data[6] & 0x02u) b |= R;      // R1
    if (data[6] & 0x10u) b |= Minus;  // Share
    if (data[6] & 0x20u) b |= Plus;   // Options
    if (data[6] & 0x40u) b |= StickL; // L3
    if (data[6] & 0x80u) b |= StickR; // R3
    const float l2 = normalize_analog_trigger(float(data[8]), 255.f);
    const float r2 = normalize_analog_trigger(float(data[9]), 255.f);
    if (l2 > 0.25f) b |= ZL;
    if (r2 > 0.25f) b |= ZR;
    out.connected = true;
    out.has_analog_triggers = true;
    out.buttons = b;
    out.analog_brake = l2;
    out.analog_throttle = r2;
    out.analog_clutch = 0.f;
    out.lx = usb_stick_u8_to_s16(data[1], false);
    out.ly = usb_stick_u8_to_s16(data[2], true);  // DS4 Y=0 is Up
    out.rx = usb_stick_u8_to_s16(data[3], false);
    out.ry = usb_stick_u8_to_s16(data[4], true);
    return true;
}

inline bool parse_dualsense_report(const std::uint8_t* data, std::size_t len, UsbGamepadState& out) {
    if (!data || len < 10 || data[0] != 0x01u) return false;
    using namespace pad_bits;
    std::uint64_t b = usb_hat_to_dpad(data[8] & 0x0Fu);
    if (data[8] & 0x40u) b |= A;      // Circle -> Switch A (East)
    if (data[8] & 0x20u) b |= B;      // Cross  -> Switch B (South)
    if (data[8] & 0x80u) b |= X;      // Triangle -> Switch X (North)
    if (data[8] & 0x10u) b |= Y;      // Square -> Switch Y (West)
    if (data[9] & 0x01u) b |= L;      // L1
    if (data[9] & 0x02u) b |= R;      // R1
    if (data[9] & 0x10u) b |= Minus;  // Create
    if (data[9] & 0x20u) b |= Plus;   // Options
    if (data[9] & 0x40u) b |= StickL; // L3
    if (data[9] & 0x80u) b |= StickR; // R3
    const float l2 = normalize_analog_trigger(float(data[5]), 255.f);
    const float r2 = normalize_analog_trigger(float(data[6]), 255.f);
    if (l2 > 0.25f) b |= ZL;
    if (r2 > 0.25f) b |= ZR;
    out.connected = true;
    out.has_analog_triggers = true;
    out.buttons = b;
    out.analog_brake = l2;
    out.analog_throttle = r2;
    out.analog_clutch = 0.f;
    out.lx = usb_stick_u8_to_s16(data[1], false);
    out.ly = usb_stick_u8_to_s16(data[2], true);  // DualSense Y=0 is Up
    out.rx = usb_stick_u8_to_s16(data[3], false);
    out.ry = usb_stick_u8_to_s16(data[4], true);
    return true;
}

struct GcAdapterCalibState {
    bool tared = false;
    int active_port = -1;
    std::uint8_t rest_l = 0;
    std::uint8_t rest_r = 0;
    std::uint8_t peak_l = 215;
    std::uint8_t peak_r = 215;
};

inline bool parse_gc_adapter_report(const std::uint8_t* data, std::size_t len,
                                    GcAdapterCalibState& calib, UsbGamepadState& out) {
    if (!data || len < 37 || data[0] != 0x21u) return false;
    int port = calib.active_port;
    if (port < 0 || port >= 4 || (data[1 + port * 9] & 0x30u) == 0u) {
        port = -1;
        for (int i = 0; i < 4; ++i) {
            if ((data[1 + i * 9] & 0x30u) != 0u) { port = i; break; }
        }
        calib.active_port = port;
        calib.tared = false;
    }
    if (port < 0) {
        out = UsbGamepadState{};
        return false;
    }
    const std::uint8_t* p = data + 1 + port * 9;
    if (!calib.tared) {
        calib.rest_l = std::min<std::uint8_t>(p[7], 64u);
        calib.rest_r = std::min<std::uint8_t>(p[8], 64u);
        calib.peak_l = 215u;
        calib.peak_r = 215u;
        calib.tared = true;
    }
    if (p[7] > calib.peak_l) calib.peak_l = p[7];
    if (p[8] > calib.peak_r) calib.peak_r = p[8];
    using namespace pad_bits;
    std::uint64_t b = 0;
    if (p[1] & 0x01u) b |= A;
    if (p[1] & 0x02u) b |= B;
    if (p[1] & 0x04u) b |= X;
    if (p[1] & 0x08u) b |= Y;
    if (p[1] & 0x10u) b |= Left;
    if (p[1] & 0x20u) b |= Right;
    if (p[1] & 0x40u) b |= Down;
    if (p[1] & 0x80u) b |= Up;
    if (p[2] & 0x01u) b |= Plus;
    if (p[2] & 0x02u) b |= R; // Z button
    const float span_l = float(std::max<int>(120, int(calib.peak_l) - int(calib.rest_l)));
    const float span_r = float(std::max<int>(120, int(calib.peak_r) - int(calib.rest_r)));
    const float lt = normalize_analog_trigger(float(std::max(0, int(p[7]) - int(calib.rest_l))), span_l);
    const float rt = normalize_analog_trigger(float(std::max(0, int(p[8]) - int(calib.rest_r))), span_r);
    if (lt > 0.25f || (p[2] & 0x08u)) b |= ZL;
    if (rt > 0.25f || (p[2] & 0x04u)) b |= ZR;
    out.connected = true;
    out.has_analog_triggers = true;
    out.buttons = b;
    out.analog_brake = lt;
    out.analog_throttle = rt;
    out.analog_clutch = 0.f;
    out.lx = usb_stick_u8_to_s16(p[3], false);
    out.ly = usb_stick_u8_to_s16(p[4], false); // GameCube Y=255 is Up
    out.rx = usb_stick_u8_to_s16(p[5], false);
    out.ry = usb_stick_u8_to_s16(p[6], false);
    return true;
}

// ---------------------------------------------------------------------------
// Generic USB HID Report Descriptor & Report Parser
// Supports standard DirectInput/HID gamepads, 8BitDo DInput, Android-mode pads,
// and USB racing wheels/pedals (Usage Page 0x01 Generic Desktop + 0x02 Simulation
// Controls: Accelerator 0xC4, Brake 0xC5, Clutch 0xC6, Steering 0xC8).
// ---------------------------------------------------------------------------
struct HidFieldSpec {
    bool present = false;
    std::uint8_t report_id = 0;
    std::uint16_t bit_offset = 0;
    std::uint8_t bit_size = 0;
    std::int32_t logical_min = 0;
    std::int32_t logical_max = 255;
    bool is_signed = false;
};

struct HidReportLayout {
    bool valid = false;
    bool uses_report_ids = false;
    bool is_sim_wheel_pedals = false;
    std::uint8_t primary_report_id = 0;
    bool has_analog_triggers = false;
    HidFieldSpec lx, ly, rx, ry;
    HidFieldSpec throttle, brake, clutch;
    HidFieldSpec hat;
    std::array<HidFieldSpec, 16> buttons{};
    std::uint8_t button_count = 0;
};

struct HidPedalPolarityState {
    bool checked = false;
    bool active_low = false;
};

inline std::int32_t hid_extract_field(const std::uint8_t* buf, std::size_t len, const HidFieldSpec& f) {
    if (!f.present || f.bit_size == 0 || f.bit_size > 32) return 0;
    const std::size_t total_bits = len * 8;
    if (std::size_t(f.bit_offset) + f.bit_size > total_bits) return 0;
    std::uint32_t raw = 0;
    for (std::uint8_t i = 0; i < f.bit_size; ++i) {
        const std::size_t b = std::size_t(f.bit_offset) + i;
        if ((buf[b >> 3] >> (b & 7u)) & 1u) raw |= (1u << i);
    }
    if (f.is_signed && f.bit_size < 32 && (raw & (1u << (f.bit_size - 1u)))) {
        raw |= (~0u << f.bit_size);
    }
    return static_cast<std::int32_t>(raw);
}

inline std::int32_t hid_field_to_stick(std::int32_t raw, const HidFieldSpec& f, bool invert) {
    if (f.logical_max <= f.logical_min) return 0;
    const double mid = 0.5 * (double(f.logical_min) + double(f.logical_max));
    const double half = 0.5 * (double(f.logical_max) - double(f.logical_min));
    if (half < 1.0) return 0;
    double norm = std::clamp((double(raw) - mid) / half, -1.0, 1.0);
    if (invert) norm = -norm;
    return std::clamp(int(std::lround(norm * 32767.0)), -32767, 32767);
}

inline float hid_field_to_pedal(std::int32_t raw, const HidFieldSpec& f, bool active_low = false) {
    if (f.logical_max <= f.logical_min) return 0.f;
    const double span = double(f.logical_max) - double(f.logical_min);
    const double travel = active_low
        ? (double(f.logical_max) - double(raw))
        : (double(raw) - double(f.logical_min));
    return normalize_analog_trigger(static_cast<float>(travel), static_cast<float>(span));
}

inline bool parse_hid_report_descriptor(const std::uint8_t* desc, std::size_t len, HidReportLayout& out) {
    out = HidReportLayout{};
    if (!desc || len < 8) return false;

    struct GlobalState {
        std::uint32_t usage_page = 0;
        std::int32_t min_signed = 0;
        std::int32_t max_signed = 0;
        std::uint32_t max_unsigned = 0;
        std::uint8_t max_dsz = 0;
        std::uint32_t report_size = 0;
        std::uint32_t report_count = 0;
        std::uint8_t report_id = 0;
    };

    constexpr std::uint32_t kMaxReportCountLoop = 256u;

    auto read_signed_val = [](const std::uint8_t* p, std::size_t sz) -> std::int32_t {
        if (sz == 0) return 0;
        if (sz == 1) return static_cast<std::int8_t>(p[0]);
        if (sz == 2) return static_cast<std::int16_t>(std::uint16_t(p[0]) | (std::uint16_t(p[1]) << 8));
        return static_cast<std::int32_t>(
            std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) |
            (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24));
    };
    auto read_unsigned_val = [](const std::uint8_t* p, std::size_t sz) -> std::uint32_t {
        if (sz == 0) return 0;
        if (sz == 1) return p[0];
        if (sz == 2) return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8);
        return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) |
               (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
    };

    auto usage_control_bit = [](std::uint16_t upage, std::uint16_t uid) -> int {
        if (upage == 0x01u) {
            switch (uid) {
                case 0x30u: return 0;  // X
                case 0x31u: return 1;  // Y
                case 0x32u: return 2;  // Z
                case 0x33u: return 3;  // Rx
                case 0x34u: return 4;  // Ry
                case 0x35u: return 5;  // Rz
                case 0x39u: return 6;  // Hat
                default: return -1;
            }
        }
        if (upage == 0x02u) {
            switch (uid) {
                case 0xC4u: return 7;  // Accelerator
                case 0xC5u: return 8;  // Brake
                case 0xC6u: return 9;  // Clutch
                case 0xC8u: return 10; // Steering
                default: return -1;
            }
        }
        if (upage == 0x09u && uid >= 1u && uid <= 16u) {
            return 11 + static_cast<int>(uid - 1u);
        }
        return -1;
    };

    std::array<std::uint16_t, 256> score_by_id{};
    std::array<std::uint32_t, 256> seen_mask_by_id{};
    bool any_gamepad_collection = false;
    bool uses_report_ids_pass1 = false;

    HidFieldSpec f_x{}, f_y{}, f_z{}, f_rx{}, f_ry{}, f_rz{};
    HidFieldSpec f_steer{}, f_accel{}, f_brake{}, f_clutch{};

    auto walk_descriptor = [&](bool collect_fields, std::uint8_t target_rid) {
        GlobalState g{};
        std::array<GlobalState, 8> g_stack{};
        std::size_t g_sp = 0;

        std::array<std::uint32_t, 64> local_usages{};
        std::size_t local_usage_count = 0;
        bool has_usage_range = false;
        std::uint32_t usage_min = 0, usage_max = 0;

        std::array<std::uint16_t, 256> bit_pos_by_id{};
        std::array<bool, 256> id_seen{};
        bool seen_report_id = false;
        bool in_gamepad_collection = false;
        int collection_depth = 0;

        std::size_t i = 0;
        while (i < len) {
            const std::uint8_t hdr = desc[i++];
            if (hdr == 0xFEu) { // Long item
                if (i + 1 >= len) break;
                const std::size_t dsz = desc[i];
                if (i + 2 + dsz > len) break;
                i += 2 + dsz;
                continue;
            }
            std::size_t dsz = hdr & 0x03u;
            if (dsz == 3) dsz = 4;
            if (i + dsz > len) break;
            const std::uint8_t type = (hdr >> 2) & 0x03u;
            const std::uint8_t tag = (hdr >> 4) & 0x0Fu;
            const std::uint8_t* payload = desc + i;
            i += dsz;

            if (type == 1) { // Global
                switch (tag) {
                    case 0x0: g.usage_page = read_unsigned_val(payload, dsz); break;
                    case 0x1: g.min_signed = read_signed_val(payload, dsz); break;
                    case 0x2:
                        g.max_signed = read_signed_val(payload, dsz);
                        g.max_unsigned = read_unsigned_val(payload, dsz);
                        g.max_dsz = static_cast<std::uint8_t>(dsz);
                        break;
                    case 0x7: g.report_size = read_unsigned_val(payload, dsz); break;
                    case 0x8:
                        g.report_id = static_cast<std::uint8_t>(read_unsigned_val(payload, dsz));
                        seen_report_id = true;
                        break;
                    case 0x9: g.report_count = read_unsigned_val(payload, dsz); break;
                    case 0xA: if (g_sp < g_stack.size()) g_stack[g_sp++] = g; break;
                    case 0xB: if (g_sp > 0) g = g_stack[--g_sp]; break;
                    default: break;
                }
            } else if (type == 2) { // Local
                switch (tag) {
                    case 0x0: {
                        std::uint32_t u = read_unsigned_val(payload, dsz);
                        if (dsz <= 2) u |= (g.usage_page << 16);
                        if (local_usage_count < local_usages.size()) local_usages[local_usage_count++] = u;
                        break;
                    }
                    case 0x1:
                        usage_min = read_unsigned_val(payload, dsz);
                        if (dsz <= 2) usage_min |= (g.usage_page << 16);
                        has_usage_range = true;
                        break;
                    case 0x2:
                        usage_max = read_unsigned_val(payload, dsz);
                        if (dsz <= 2) usage_max |= (g.usage_page << 16);
                        has_usage_range = true;
                        break;
                    default: break;
                }
            } else if (type == 0) { // Main
                if (tag == 0xA) { // Collection
                    const std::uint32_t coll_type = read_unsigned_val(payload, dsz);
                    if (collection_depth == 0) {
                        in_gamepad_collection = false;
                        if (coll_type == 0x01u && local_usage_count > 0) {
                            const std::uint32_t u = local_usages[0];
                            const std::uint16_t page = static_cast<std::uint16_t>(u >> 16);
                            const std::uint16_t id = static_cast<std::uint16_t>(u & 0xFFFFu);
                            if (page == 0x01u && (id == 0x04u || id == 0x05u || id == 0x08u)) {
                                in_gamepad_collection = true;
                                any_gamepad_collection = true;
                            }
                        }
                    }
                    ++collection_depth;
                } else if (tag == 0xC) { // End Collection
                    if (collection_depth > 0) --collection_depth;
                    if (collection_depth == 0) in_gamepad_collection = false;
                } else if (tag == 0x8) { // Input
                    const std::uint32_t flags = read_unsigned_val(payload, dsz);
                    const bool is_constant = (flags & 0x01u) != 0u;
                    const bool is_variable = (flags & 0x02u) != 0u;
                    const std::uint8_t rid = g.report_id;
                    if (!id_seen[rid]) {
                        id_seen[rid] = true;
                        bit_pos_by_id[rid] = seen_report_id ? 8u : 0u;
                    }
                    std::uint16_t& bit_pos = bit_pos_by_id[rid];
                    // Resolve signed vs unsigned logical bounds at Input item time
                    // (USB HID 1.11 section 6.2.2.7), independent of Min/Max item order.
                    const std::int32_t eff_min = g.min_signed;
                    const std::int32_t eff_max = (eff_min < 0 || g.max_dsz == 4)
                        ? g.max_signed
                        : static_cast<std::int32_t>(g.max_unsigned);

                    if (!is_constant && is_variable && in_gamepad_collection && g.report_size > 0 && g.report_size <= 32) {
                        const std::uint32_t loop_count = std::min<std::uint32_t>(g.report_count, kMaxReportCountLoop);
                        for (std::uint32_t k = 0; k < loop_count; ++k) {
                            if (std::uint32_t(bit_pos) + g.report_size > 0xFFFFu) {
                                bit_pos = 0xFFFFu;
                                break;
                            }
                            std::uint32_t u = 0;
                            if (local_usage_count > 0) {
                                u = local_usages[std::min<std::size_t>(k, local_usage_count - 1)];
                            } else if (has_usage_range) {
                                u = (usage_max >= usage_min && k <= usage_max - usage_min)
                                    ? (usage_min + k) : usage_max;
                            }
                            const std::uint16_t upage = static_cast<std::uint16_t>(u >> 16);
                            const std::uint16_t uid = static_cast<std::uint16_t>(u & 0xFFFFu);
                            const int ctrl_bit = usage_control_bit(upage, uid);

                            if (!collect_fields) {
                                if (ctrl_bit >= 0) {
                                    const std::uint32_t mask = 1u << static_cast<unsigned>(ctrl_bit);
                                    if ((seen_mask_by_id[rid] & mask) == 0u) {
                                        seen_mask_by_id[rid] |= mask;
                                        score_by_id[rid] = static_cast<std::uint16_t>(score_by_id[rid] + 1u);
                                    }
                                }
                            } else if ((!uses_report_ids_pass1 || rid == target_rid) && ctrl_bit >= 0) {
                                HidFieldSpec spec{};
                                spec.present = true;
                                spec.report_id = rid;
                                spec.bit_offset = bit_pos;
                                spec.bit_size = static_cast<std::uint8_t>(g.report_size);
                                spec.logical_min = eff_min;
                                spec.logical_max = eff_max;
                                spec.is_signed = eff_min < 0;

                                if (upage == 0x01u) {
                                    if (uid == 0x30u && !f_x.present) f_x = spec;
                                    else if (uid == 0x31u && !f_y.present) f_y = spec;
                                    else if (uid == 0x32u && !f_z.present) f_z = spec;
                                    else if (uid == 0x33u && !f_rx.present) f_rx = spec;
                                    else if (uid == 0x34u && !f_ry.present) f_ry = spec;
                                    else if (uid == 0x35u && !f_rz.present) f_rz = spec;
                                    else if (uid == 0x39u && !out.hat.present) out.hat = spec;
                                } else if (upage == 0x02u) {
                                    if (uid == 0xC4u && !f_accel.present) f_accel = spec;
                                    else if (uid == 0xC5u && !f_brake.present) f_brake = spec;
                                    else if (uid == 0xC6u && !f_clutch.present) f_clutch = spec;
                                    else if (uid == 0xC8u && !f_steer.present) f_steer = spec;
                                } else if (upage == 0x09u && uid >= 1u && uid <= 16u) {
                                    if (!out.buttons[uid - 1u].present) {
                                        out.buttons[uid - 1u] = spec;
                                        out.button_count = std::max<std::uint8_t>(
                                            out.button_count, static_cast<std::uint8_t>(uid));
                                    }
                                }
                            }
                            const std::uint64_t next_bit = std::uint64_t(bit_pos) + std::uint64_t(g.report_size);
                            bit_pos = static_cast<std::uint16_t>(std::min<std::uint64_t>(0xFFFFull, next_bit));
                        }
                        if (g.report_count > loop_count) {
                            const std::uint64_t rem_skip =
                                std::uint64_t(g.report_size) * std::uint64_t(g.report_count - loop_count);
                            bit_pos = static_cast<std::uint16_t>(
                                std::min<std::uint64_t>(0xFFFFull, std::uint64_t(bit_pos) + rem_skip));
                        }
                    } else {
                        const std::uint64_t skip = std::uint64_t(g.report_size) * std::uint64_t(g.report_count);
                        bit_pos = static_cast<std::uint16_t>(std::min<std::uint64_t>(0xFFFFull, bit_pos + skip));
                    }
                }
                local_usage_count = 0;
                has_usage_range = false;
                usage_min = usage_max = 0;
            }
        }
        if (!collect_fields) uses_report_ids_pass1 = seen_report_id;
    };

    // Pass 1: score every Report ID independently so auxiliary Report IDs
    // declaring overlapping usages never latch and wipe the primary gamepad ID.
    walk_descriptor(false, 0);
    if (!any_gamepad_collection) return false;
    out.uses_report_ids = uses_report_ids_pass1;

    std::uint8_t best_rid = 0;
    std::uint16_t best_score = 0;
    for (std::size_t r = 0; r < 256; ++r) {
        if (score_by_id[r] > best_score) {
            best_score = score_by_id[r];
            best_rid = static_cast<std::uint8_t>(r);
        }
    }
    if (best_score == 0) return false;
    out.primary_report_id = best_rid;

    // Pass 2: collect fields strictly from the winning Report ID.
    walk_descriptor(true, best_rid);

    out.lx = f_steer.present ? f_steer : f_x;
    out.ly = f_y;
    out.clutch = f_clutch;

    if (f_accel.present || f_brake.present) {
        out.throttle = f_accel;
        out.brake = f_brake;
        out.has_analog_triggers = true;
        out.is_sim_wheel_pedals = true;
        if (f_z.present && f_rz.present) { out.rx = f_z; out.ry = f_rz; }
        else if (f_rx.present && f_ry.present) { out.rx = f_rx; out.ry = f_ry; }
    } else if (f_rx.present && f_ry.present && f_z.present && f_rz.present) {
        // 6-axis HID gamepad (DirectInput / Android / PS / 8BitDo / GameSir):
        // Z/Rz = right stick, Rx/Ry = L2/R2 analog triggers.
        out.rx = f_z;
        out.ry = f_rz;
        out.brake = f_rx;
        out.throttle = f_ry;
        out.has_analog_triggers = true;
    } else if (!f_y.present && f_z.present && f_rz.present) {
        // Steering wheel exposing Steering/X + Z/Rz separate pedals.
        out.brake = f_z;
        out.throttle = f_rz;
        out.has_analog_triggers = true;
        out.is_sim_wheel_pedals = true;
    } else if (f_z.present && f_rz.present) {
        out.rx = f_z;
        out.ry = f_rz;
    } else if (f_rx.present && f_ry.present) {
        out.rx = f_rx;
        out.ry = f_ry;
    }

    out.valid = out.lx.present || out.throttle.present || out.brake.present || out.button_count >= 4;
    return out.valid;
}

inline bool parse_generic_hid_report(const HidReportLayout& layout,
                                     const std::uint8_t* data, std::size_t len,
                                     UsbGamepadState& out,
                                     HidPedalPolarityState* polarity = nullptr) {
    if (!layout.valid || !data || len == 0) return false;
    if (layout.uses_report_ids && data[0] != layout.primary_report_id) return false;
    using namespace pad_bits;
    std::uint64_t b = 0;
    if (layout.hat.present) {
        const int hat = hid_extract_field(data, len, layout.hat) - layout.hat.logical_min;
        if (hat >= 0 && hat <= 7) b |= usb_hat_to_dpad(static_cast<std::uint8_t>(hat));
    }
    // Standard USB HID gamepad button order (1..12):
    // 1=West(Y), 2=South(B), 3=East(A), 4=North(X), 5=L, 6=R, 7=ZL, 8=ZR, 9=Minus, 10=Plus, 11=L3, 12=R3
    constexpr std::uint64_t kHidButtonMap[12] = {
        Y, B, A, X, L, R, ZL, ZR, Minus, Plus, StickL, StickR
    };
    for (std::size_t i = 0; i < 12; ++i) {
        if (layout.buttons[i].present && hid_extract_field(data, len, layout.buttons[i]) != 0)
            b |= kHidButtonMap[i];
    }
    const std::int32_t raw_br = layout.brake.present ? hid_extract_field(data, len, layout.brake) : 0;
    const std::int32_t raw_th = layout.throttle.present ? hid_extract_field(data, len, layout.throttle) : 0;
    const std::int32_t raw_cl = layout.clutch.present ? hid_extract_field(data, len, layout.clutch) : 0;
    bool active_low = false;
    if (polarity && layout.is_sim_wheel_pedals && layout.throttle.present && layout.brake.present) {
        if (!polarity->checked) {
            polarity->checked = true;
            const double th_span = double(layout.throttle.logical_max) - double(layout.throttle.logical_min);
            const double br_span = double(layout.brake.logical_max) - double(layout.brake.logical_min);
            // Active-low USB racing wheel pedals rest simultaneously at logical_max when plugged in.
            if (th_span > 0.0 && br_span > 0.0 &&
                double(raw_th) >= double(layout.throttle.logical_max) - 0.02 * th_span &&
                double(raw_br) >= double(layout.brake.logical_max) - 0.02 * br_span) {
                polarity->active_low = true;
            }
        }
        active_low = polarity->active_low;
    }
    const float lt = layout.brake.present ? hid_field_to_pedal(raw_br, layout.brake, active_low) : 0.f;
    const float rt = layout.throttle.present ? hid_field_to_pedal(raw_th, layout.throttle, active_low) : 0.f;
    const float cl = layout.clutch.present ? hid_field_to_pedal(raw_cl, layout.clutch, active_low) : 0.f;
    if (layout.has_analog_triggers) {
        if (lt > 0.25f) b |= ZL;
        if (rt > 0.25f) b |= ZR;
    }
    out.connected = true;
    out.has_analog_triggers = layout.has_analog_triggers;
    out.has_dedicated_pedal_axes = layout.throttle.present || layout.brake.present;
    out.raw_pedal_throttle_axis = layout.throttle.present ? hid_field_to_stick(raw_th, layout.throttle, false) : 0;
    out.raw_pedal_brake_axis = layout.brake.present ? hid_field_to_stick(raw_br, layout.brake, false) : 0;
    out.buttons = b;
    out.analog_brake = lt;
    out.analog_throttle = rt;
    out.analog_clutch = cl;
    out.lx = layout.lx.present ? hid_field_to_stick(hid_extract_field(data, len, layout.lx), layout.lx, false) : 0;
    out.ly = layout.ly.present ? hid_field_to_stick(hid_extract_field(data, len, layout.ly), layout.ly, true) : 0;
    out.rx = layout.rx.present ? hid_field_to_stick(hid_extract_field(data, len, layout.rx), layout.rx, false) : 0;
    out.ry = layout.ry.present ? hid_field_to_stick(hid_extract_field(data, len, layout.ry), layout.ry, true) : 0;
    return true;
}

} // namespace switch_usb_simwheel
