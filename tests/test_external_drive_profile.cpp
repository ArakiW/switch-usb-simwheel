// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#include "switch_usb_simwheel/external_drive_profile.hpp"
#include "test_framework.hpp"

using namespace switch_usb_simwheel;

namespace {

void test_profile_axes_and_parser() {
    ExternalDriveProfile p;
    auto text = serialize_external_drive_profile(p);
    std::string error;
    auto parsed = parse_external_drive_profile(text, &error);
    EXPECT(parsed && error.empty());
    EXPECT(parse_external_drive_profile(std::string("\xef\xbb\xbf") + text));
    EXPECT(external_drive_profile_key(p) == external_drive_profile_key(*parsed));

    // Legacy NPAD_STANDARD transport token remains accepted for interoperability.
    auto legacy = text;
    auto tpos = legacy.find("TRANSPORT=USB_DIRECT");
    EXPECT(tpos != std::string::npos);
    legacy.replace(tpos, 20, "TRANSPORT=NPAD_STANDARD");
    EXPECT(parse_external_drive_profile(legacy, &error).has_value());

    auto inactive = p;
    inactive.throttle.axis = ExternalDriveAxis::LY;
    inactive.combined.center = 123.f;
    auto restored = parse_external_drive_profile(serialize_external_drive_profile(inactive));
    EXPECT(restored && external_drive_profile_key(inactive) == external_drive_profile_key(*restored));

    EXPECT_NEAR(p.steering.normalize(32767), 1.f, 1e-6f);
    EXPECT_NEAR(p.steering.normalize(-32767), -1.f, 1e-6f);
    EXPECT_NEAR(p.steering.normalize(0), 0.f, 1e-6f);
    EXPECT(p.steering.normalize(3276) > 0.07f);

    p.steering.minimum = -10000.f;
    p.steering.center = 2000.f;
    p.steering.maximum = 30000.f;
    p.steering.deadzone = 0.f;
    p.steering.full_scale = 0.5f;
    EXPECT_NEAR(p.steering.normalize(16000), 1.f, 1e-6f);
    EXPECT_NEAR(p.steering.normalize(-4000), -1.f, 1e-6f);
    p.steering.inverted = true;
    EXPECT_NEAR(p.steering.normalize(-4000), 1.f, 1e-6f);

    for (const auto* suffix : {"\n[FFB]\nGAIN=1\n", "\n[STEER]\nMIN=0\n", "\n[BUTTONS]\nSHIFT=FACE\n"}) {
        EXPECT(!parse_external_drive_profile(text + suffix, &error));
    }
    auto bad = text;
    auto offset = bad.find("MIN=-32767");
    bad.replace(offset, 10, "MIN=nan");
    EXPECT(!parse_external_drive_profile(bad));

    bad = text;
    offset = bad.find("TRANSPORT=USB_DIRECT");
    bad.replace(offset, 20, "TRANSPORT=DIRECTINPUT");
    EXPECT(!parse_external_drive_profile(bad));

    p = ExternalDriveProfile{};
    p.pedals = ExternalPedalMode::Separate;
    p.throttle.axis = p.steering.axis;
    EXPECT(!p.valid());

    p = ExternalDriveProfile{};
    p.shifts = ExternalShiftMode::Custom;
    p.up = ExternalDriveButton::Up;
    EXPECT(!p.valid());
}

void test_mapping_ownership_and_release() {
    ExternalDriveProfile p;
    DrivingSettings settings;
    ExternalDriveState state;
    ExternalDriveFrame f;
    f.connected = true;
    f.device_epoch = 1;

    auto out = state.update(p, f, settings, true);
    EXPECT(out.profile_valid && !out.release_required && !out.allow_gyro && out.absolute_wheel);

    f.axes[0] = 10000; f.buttons.zr = true; f.buttons.b = true;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.throttle == 1.f && out.controls.drive.gear_up && out.controls.drive.steer > 0.25f);

    out = state.update(p, f, settings, true);
    EXPECT(!out.controls.drive.gear_up);

    f.connected = false;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.throttle == 0.f && out.controls.drive.steer == 0.f);

    f.connected = true; f.device_epoch = 2;
    out = state.update(p, f, settings, true);
    EXPECT(out.release_required && out.controls.drive.throttle == 0.f && !out.controls.drive.gear_up && out.controls.drive.steer == 0.f);

    f.axes[0] = 0; f.buttons = {};
    state.update(p, f, settings, true);
    f.buttons.zr = true;
    EXPECT(state.update(p, f, settings, true).controls.drive.throttle == 1.f);

    state.update(p, f, settings, false);
    EXPECT(state.update(p, f, settings, true).controls.drive.throttle == 0.f);

    f.buttons = {};
    state.update(p, f, settings, true);
    settings.shift_preset = ShiftButtonPreset::Shoulders;
    state.update(p, f, settings, true);
    f.buttons.r = true;
    EXPECT(state.update(p, f, settings, true).controls.drive.gear_up);

    settings.shift_preset = ShiftButtonPreset::FaceButtons;
    EXPECT(!state.update(p, f, settings, true).controls.drive.gear_up);

    f.buttons = {};
    state.update(p, f, settings, true);
    p.shifts = ExternalShiftMode::Custom;
    p.up = ExternalDriveButton::A;
    p.down = ExternalDriveButton::X;
    state.update(p, f, settings, true);
    f.buttons.a = true;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.gear_up && out.controls.drive.handbrake == 0.f);

    f.buttons = {};
    state.update(p, f, settings, true);
    f.buttons.x = true;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.gear_down && !out.controls.camera);

    f.buttons.plus = true;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.pause && !out.controls.drive.gear_down && out.controls.drive.throttle == 0.f);

    f.axis_available[0] = false;
    EXPECT(!state.update(p, f, settings, true).profile_valid);
}

void test_separate_and_combined_pedals() {
    DrivingSettings settings;
    ExternalDriveProfile p;
    p.pedals = ExternalPedalMode::Separate;
    p.throttle = {ExternalDriveAxis::RY, -30000.f, 30000.f, 0.f, true};
    p.brake = {ExternalDriveAxis::RX, 0.f, 30000.f, 0.f, false};

    ExternalDriveState state;
    ExternalDriveFrame f;
    f.connected = true; f.device_epoch = 1; f.axes[3] = 30000;
    state.update(p, f, settings, true);
    f.axes[3] = 0; f.axes[2] = 15000;
    auto out = state.update(p, f, settings, true);
    EXPECT_NEAR(out.controls.drive.throttle, 0.5f, 1e-6f);
    EXPECT_NEAR(out.controls.drive.brake, 0.5f, 1e-6f);

    p.pedals = ExternalPedalMode::Combined;
    p.combined.deadzone = 0.f;
    f.axes[3] = 0;
    state.update(p, f, settings, true);
    f.axes[3] = 32767;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.throttle == 1.f && out.controls.drive.brake == 0.f);
    f.axes[3] = -32767;
    out = state.update(p, f, settings, true);
    EXPECT(out.controls.drive.throttle == 0.f && out.controls.drive.brake == 1.f);
}

void test_real_capture_orientation_and_pedals() {
    ExternalDriveProfile p;
    ExternalDriveFrame f;
    f.connected = true; f.device_epoch = 44;
    ExternalDriveCalibration calibration;

    p.pedals = ExternalPedalMode::Combined;
    calibration.begin(p, f);
    EXPECT(calibration.capture_center(f));
    f.axes[0] = 30000; EXPECT(calibration.capture_steering_left(f));
    f.axes[0] = -30000; EXPECT(calibration.observe_range(f));
    f.axes[3] = 16; EXPECT(calibration.capture_pedal(0, false, f));
    f.axes[3] = -12; EXPECT(calibration.capture_pedal(1, false, f));
    f.axes[3] = 30000; EXPECT(calibration.capture_pedal(0, true, f));
    f.axes[3] = -30000; EXPECT(calibration.capture_pedal(1, true, f));

    ExternalDriveProfile result;
    EXPECT(calibration.commit(result));
    EXPECT(result.steering.inverted);
    EXPECT_NEAR(result.steering.normalize(30000), -1.f, 1e-6f);
    EXPECT_NEAR(result.combined.center, 2.f, 1e-6f);
    EXPECT_NEAR(result.combined.normalize(30000), 1.f, 1e-6f);
    EXPECT_NEAR(result.combined.normalize(-30000), -1.f, 1e-6f);

    p.pedals = ExternalPedalMode::Separate;
    f.axes = {};
    calibration.begin(p, f);
    EXPECT(calibration.capture_center(f));
    f.axes[0] = -30000; EXPECT(calibration.capture_steering_left(f));
    f.axes[0] = 30000; EXPECT(calibration.observe_range(f));
    f.axes[3] = 30000; f.axes[2] = -30000;
    EXPECT(calibration.capture_pedal(0, false, f));
    EXPECT(calibration.capture_pedal(1, false, f));
    f.axes[3] = -30000; EXPECT(calibration.capture_pedal(0, true, f));
    f.axes[2] = 30000; EXPECT(calibration.capture_pedal(1, true, f));
    EXPECT(calibration.commit(result));
    EXPECT(!result.steering.inverted && result.throttle.inverted && !result.brake.inverted);

    calibration.begin(p, f);
    f.connected = false;
    EXPECT(!calibration.capture_center(f));
    EXPECT(!calibration.commit(result));

    f.connected = true;
    calibration.begin(p, f);
    ++f.device_epoch;
    EXPECT(!calibration.observe_range(f));
}

} // namespace

int main() {
    RUN(test_profile_axes_and_parser);
    RUN(test_mapping_ownership_and_release);
    RUN(test_separate_and_combined_pedals);
    RUN(test_real_capture_orientation_and_pedals);
    return test::report();
}
