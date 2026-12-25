// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace switch_usb_simwheel {

enum class ShiftButtonPreset : unsigned {
    FaceButtons = 0, // B = shift up, Y = shift down
    Shoulders   = 1, // R = shift up, L = shift down
};

enum class StickClickAction : unsigned {
    Hazards    = 0,
    Headlights = 1,
};

struct DrivingSettings {
    ShiftButtonPreset shift_preset = ShiftButtonPreset::FaceButtons;
    StickClickAction stick_click_action = StickClickAction::Hazards;
};

struct DrivingInput {
    float steer = 0.f;      // [-1, +1]
    float throttle = 0.f;   // [0, 1]
    float brake = 0.f;      // [0, 1]
    float clutch = 0.f;     // [0, 1]
    float handbrake = 0.f;  // [0, 1]
    bool gear_up = false;
    bool gear_down = false;
    bool pause = false;
};

struct DrivingButtons {
    bool b = false, y = false, l = false, r = false;
    bool x = false, a = false, zl = false, zr = false;
    bool up = false, down = false, left = false, right = false;
    bool stick_l = false, stick_r = false, plus = false, minus = false;
};

struct DrivingControlFrame {
    DrivingInput drive{};
    int mfd_move = 0;
    int mfd_adjust = 0;
    bool camera = false;
    bool drs_toggle = false;
    bool hazard_toggle = false;
    bool headlight_toggle = false;
};

class DrivingControls {
public:
    DrivingControlFrame update(const DrivingSettings& settings, const DrivingButtons& held,
                               float steer, float pedal, bool active,
                               float analog_throttle = 0.f, float analog_brake = 0.f,
                               bool has_analog_triggers = false, float analog_clutch = 0.f) {
        const auto bits = pack(held);
        blocked_ &= bits;
        if (!active) {
            blocked_ |= bits;
            previous_ = bits;
            preset_ = settings.shift_preset;
            stick_action_ = settings.stick_click_action;
            initialized_ = true;
            return {};
        }
        if (initialized_ && (preset_ != settings.shift_preset || stick_action_ != settings.stick_click_action))
            blocked_ |= bits;
        preset_ = settings.shift_preset;
        stick_action_ = settings.stick_click_action;
        initialized_ = true;

        const bool shoulders = settings.shift_preset == ShiftButtonPreset::Shoulders;
        const unsigned shift_up = shoulders ? 3u : 0u;
        const unsigned shift_down = shoulders ? 2u : 1u;
        const std::uint32_t shift_mask = (1u << shift_up) | (1u << shift_down);
        if ((bits & shift_mask) == shift_mask) blocked_ |= shift_mask;

        const auto available = bits & ~blocked_;
        const auto edges = available & ~previous_;
        previous_ = bits;

        auto down = [&](unsigned bit) { return (available & (1u << bit)) != 0u; };
        auto pressed = [&](unsigned bit) { return (edges & (1u << bit)) != 0u; };

        DrivingControlFrame out;
        out.drive.steer = axis(steer);
        if (has_analog_triggers) {
            // Controllers with true linear analog triggers/pedals (NpadGc, USB XInput,
            // Xbox One/Series GIP, DualShock 4, DualSense, HID SimWheel) drive throttle
            // and brake continuously [0..1] without digital ZR/ZL snapping them to 1.0.
            out.drive.throttle = std::max(unit_axis(analog_throttle), std::max(axis(pedal), 0.f));
            out.drive.brake = std::max(unit_axis(analog_brake), std::max(-axis(pedal), 0.f));
        } else {
            out.drive.throttle = std::max(down(7) ? 1.f : 0.f, std::max(axis(pedal), 0.f));
            out.drive.brake = std::max(down(6) ? 1.f : 0.f, std::max(-axis(pedal), 0.f));
        }
        out.drive.clutch = unit_axis(analog_clutch);
        out.drive.handbrake = down(5) ? 1.f : 0.f;
        out.drive.gear_up = pressed(shift_up);
        out.drive.gear_down = down(shift_down);
        out.camera = pressed(4);
        out.drive.pause = pressed(14) || pressed(15);
        out.mfd_move = int(pressed(9)) - int(pressed(8));
        out.mfd_adjust = int(pressed(11)) - int(pressed(10));
        out.hazard_toggle = pressed(12) && settings.stick_click_action == StickClickAction::Hazards;
        out.headlight_toggle = pressed(12) && settings.stick_click_action == StickClickAction::Headlights;
        out.drs_toggle = pressed(13);
        if (out.drive.pause) {
            DrivingControlFrame pause;
            pause.drive.pause = true;
            return pause;
        }
        return out;
    }

    void reset() {
        blocked_ = previous_ = 0;
        initialized_ = false;
    }

private:
    static float axis(float value) { return std::isfinite(value) ? std::clamp(value, -1.f, 1.f) : 0.f; }
    static float unit_axis(float value) { return std::isfinite(value) ? std::clamp(value, 0.f, 1.f) : 0.f; }
    static std::uint32_t pack(const DrivingButtons& b) {
        const bool values[] = {
            b.b, b.y, b.l, b.r, b.x, b.a, b.zl, b.zr,
            b.up, b.down, b.left, b.right, b.stick_l, b.stick_r, b.plus, b.minus
        };
        std::uint32_t bits = 0;
        for (unsigned i = 0; i < 16; ++i) if (values[i]) bits |= 1u << i;
        return bits;
    }

    std::uint32_t blocked_ = 0;
    std::uint32_t previous_ = 0;
    ShiftButtonPreset preset_ = ShiftButtonPreset::FaceButtons;
    StickClickAction stick_action_ = StickClickAction::Hazards;
    bool initialized_ = false;
};

} // namespace switch_usb_simwheel
