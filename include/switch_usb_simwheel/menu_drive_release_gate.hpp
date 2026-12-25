// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include <cmath>
#include <cstdint>

namespace switch_usb_simwheel {

struct ReleasedDriveInput {
    std::uint64_t buttons = 0;
    float left_x = 0.f, left_y = 0.f, right_x = 0.f, right_y = 0.f;
    bool left_admitted = false;
    float analog_throttle = 0.f, analog_brake = 0.f;
    bool has_analog_triggers = false;
};

// Filters normalized controls across menu/driving transitions so a held pedal,
// steering deflection, or button never triggers unintended acceleration or
// steering on resume. Rearms independently per channel after reaching neutral.
class MenuDriveReleaseGate {
public:
    ReleasedDriveInput filter(bool captured, std::uint64_t held, std::uint64_t driving_button_mask,
                              float left_x, float left_y, float right_x, float right_y,
                              float analog_throttle = 0.f, float analog_brake = 0.f,
                              bool has_analog_triggers = false) {
        blocked_buttons_ &= held;
        update_axis(captured, left_x, left_x_blocked_);
        update_axis(captured, left_y, left_y_blocked_);
        update_axis(captured, right_x, right_x_blocked_);
        update_axis(captured, right_y, right_y_blocked_);
        update_axis(captured, analog_throttle, analog_throttle_blocked_);
        update_axis(captured, analog_brake, analog_brake_blocked_);
        const bool right_y_finite = std::isfinite(right_y);
        if (captured) right_y_captured_throttle_ = right_y_finite && right_y > 0.f;
        else if (!right_y_finite || right_y == 0.f) right_y_captured_throttle_ = false;
        if (captured) {
            blocked_buttons_ |= held & driving_button_mask;
            return {};
        }
        // A sign change is not proof of neutral: the original positive throttle
        // stays blocked even when the opposite, brake-only direction is allowed.
        const bool brake_only = right_y_blocked_ && right_y_captured_throttle_ && right_y_finite && right_y < 0.f;
        return {
            held & ~blocked_buttons_,
            admitted_axis(left_x, left_x_blocked_),
            admitted_axis(left_y, left_y_blocked_),
            admitted_axis(right_x, right_x_blocked_),
            brake_only ? right_y : admitted_axis(right_y, right_y_blocked_),
            !left_x_blocked_ && std::isfinite(left_x),
            admitted_axis(analog_throttle, analog_throttle_blocked_),
            admitted_axis(analog_brake, analog_brake_blocked_),
            has_analog_triggers
        };
    }

private:
    static void update_axis(bool captured, float value, bool& blocked) {
        const bool finite = std::isfinite(value);
        if (captured) blocked = !finite || value != 0.f;
        else if (finite && value == 0.f) blocked = false;
    }

    static float admitted_axis(float value, bool blocked) {
        return !blocked && std::isfinite(value) ? value : 0.f;
    }

    std::uint64_t blocked_buttons_ = 0;
    bool left_x_blocked_ = false, left_y_blocked_ = false, right_x_blocked_ = false, right_y_blocked_ = false;
    bool analog_throttle_blocked_ = false, analog_brake_blocked_ = false;
    bool right_y_captured_throttle_ = false;
};

} // namespace switch_usb_simwheel
