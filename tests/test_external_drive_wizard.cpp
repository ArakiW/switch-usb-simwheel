// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#include "switch_usb_simwheel/external_drive_wizard.hpp"
#include "switch_usb_simwheel/external_drive_store.hpp"
#include "test_framework.hpp"
#include <chrono>
#include <filesystem>

using namespace switch_usb_simwheel;

namespace {

void press(ExternalDriveWizard& wizard, ExternalDriveFrame& frame, ExternalDriveButton button) {
    frame.buttons = {};
    wizard.update(frame);
    const auto bits = 1u << unsigned(button);
    frame.buttons = external_drive_buttons(bits);
    wizard.update(frame);
}

void start(ExternalDriveWizard& wizard, ExternalDriveFrame& frame) {
    for (int i = 0; i < 9; ++i) press(wizard, frame, ExternalDriveButton::Down);
    EXPECT(wizard.selected() == 9);
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "CENTER WHEEL - A CAPTURE");
}

void center_and_sides(ExternalDriveWizard& wizard, ExternalDriveFrame& frame, bool positive_left) {
    frame.axes[0] = 100;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "TURN FULL LEFT - A CAPTURE");
    frame.axes[0] = positive_left ? 28000 : -27000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "TURN FULL RIGHT - A CAPTURE");
    frame.axes[0] = positive_left ? -27000 : 28000;
    press(wizard, frame, ExternalDriveButton::A);
}

void staged_buttons_held_retry_and_io() {
    ExternalDriveProfile original;
    ExternalDriveFrame frame;
    frame.connected = true;
    frame.device_epoch = 10;
    frame.buttons.a = true;

    ExternalDriveWizard wizard;
    wizard.begin(original, frame);
    wizard.update(frame);
    EXPECT(wizard.selected() == 0);
    EXPECT(!wizard.consume_save_request());
    start(wizard, frame);
    center_and_sides(wizard, frame, true);
    EXPECT(std::string(wizard.title()) == "CALIBRATION READY - A SAVE");
    wizard.update(frame);
    EXPECT(!wizard.consume_save_request());

    press(wizard, frame, ExternalDriveButton::A);
    const auto candidate = wizard.consume_save_request();
    EXPECT(bool(candidate));
    if (!candidate) return;
    EXPECT(candidate->steering.inverted);
    EXPECT_NEAR(candidate->steering.normalize(28000), -1.f, 1e-6f);
    EXPECT_NEAR(candidate->steering.normalize(-27000), 1.f, 1e-6f);
    EXPECT_NEAR(candidate->steering.normalize(100), 0.f, 1e-6f);
    EXPECT(!wizard.consume_save_request());

    const auto isolated = std::filesystem::temp_directory_path() /
                          ("simwheel-wizard-io-" +
                           std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(isolated);
    {
        std::ofstream blocker(isolated / "not-directory");
        blocker << "intentional IO fixture";
    }
    const auto old_key = external_drive_profile_key(original);
    const bool saved = save_external_drive_profile(isolated / "not-directory/profile.ini", *candidate);
    EXPECT(!saved);
    wizard.save_result(saved);
    EXPECT(wizard.active());
    EXPECT(std::string(wizard.status()).find("SAVE FAILED") != std::string::npos);
    EXPECT(external_drive_profile_key(original) == old_key);

    wizard.update(frame);
    EXPECT(!wizard.consume_save_request());
    press(wizard, frame, ExternalDriveButton::A);
    const auto retry = wizard.consume_save_request();
    EXPECT(bool(retry) && external_drive_profile_key(*retry) == external_drive_profile_key(*candidate));
    if (!retry) return;

    const bool okay = save_external_drive_profile(isolated / "saved/profile.ini", *retry);
    EXPECT(okay);
    wizard.save_result(okay);
    EXPECT(!wizard.active());
    EXPECT(!wizard.consume_save_request());

    const auto loaded = load_external_drive_profile(isolated / "saved/profile.ini");
    EXPECT(bool(loaded) && external_drive_profile_key(*loaded) == external_drive_profile_key(*candidate));

    std::error_code ec;
    std::filesystem::remove_all(isolated, ec);
}

void analog_pedals(bool combined, bool positive_left) {
    ExternalDriveProfile profile;
    profile.pedals = combined ? ExternalPedalMode::Combined : ExternalPedalMode::Separate;
    profile.throttle.axis = ExternalDriveAxis::RY;
    profile.brake.axis = ExternalDriveAxis::RX;

    ExternalDriveFrame frame;
    frame.connected = true;
    frame.device_epoch = 20;

    ExternalDriveWizard wizard;
    wizard.begin(profile, frame);
    start(wizard, frame);
    center_and_sides(wizard, frame, positive_left);
    EXPECT(std::string(wizard.title()) == "RELEASE BOTH PEDALS - A CAPTURE");

    frame.axes[3] = combined ? 120 : 30000;
    frame.axes[2] = -28000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "FULL THROTTLE - A CAPTURE");

    frame.axes[3] = -25000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "FULL BRAKE - A CAPTURE");

    if (combined) frame.axes[3] = 24000;
    else frame.axes[2] = 29000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "CALIBRATION READY - A SAVE");

    press(wizard, frame, ExternalDriveButton::A);
    const auto candidate = wizard.consume_save_request();
    EXPECT(bool(candidate));
    if (!candidate) return;
    EXPECT(candidate->steering.inverted == positive_left);
    if (combined) {
        EXPECT(candidate->combined.inverted);
        EXPECT_NEAR(candidate->combined.normalize(-25000), 1.f, 1e-6f);
        EXPECT_NEAR(candidate->combined.normalize(24000), -1.f, 1e-6f);
    } else {
        EXPECT(candidate->throttle.inverted && !candidate->brake.inverted);
        EXPECT_NEAR(candidate->throttle.normalize(-25000), 1.f, 1e-6f);
        EXPECT_NEAR(candidate->brake.normalize(29000), 1.f, 1e-6f);
    }

    frame.buttons = {};
    frame.axes[0] = 100;
    frame.axes[3] = combined ? 170 : 29950;
    frame.axes[2] = -27950;
    ExternalDriveState actual;
    DrivingSettings settings;
    auto idle = actual.update(*candidate, frame, settings, true);
    EXPECT(idle.controls.drive.throttle == 0.f && idle.controls.drive.brake == 0.f);

    frame.axes[3] = -25000;
    if (!combined) frame.axes[2] = 29000;
    const auto full = actual.update(*candidate, frame, settings, true);
    EXPECT(full.controls.drive.throttle == 1.f);
    EXPECT(full.controls.drive.brake == (combined ? 0.f : 1.f));
    EXPECT(!full.allow_gyro && full.absolute_wheel);
}

void conflict_unavailable_cancel_and_bad_span() {
    ExternalDriveProfile profile;
    profile.pedals = ExternalPedalMode::Separate;
    profile.brake.axis = profile.throttle.axis;
    ExternalDriveFrame frame;
    frame.connected = true;
    frame.device_epoch = 30;

    ExternalDriveWizard conflict;
    conflict.begin(profile, frame);
    for (int i = 0; i < 9; ++i) press(conflict, frame, ExternalDriveButton::Down);
    press(conflict, frame, ExternalDriveButton::A);
    EXPECT(conflict.selected() == 9);
    EXPECT(std::string(conflict.status()).find("CONFLICT") != std::string::npos);
    press(conflict, frame, ExternalDriveButton::B);
    EXPECT(!conflict.active());

    profile = {};
    ExternalDriveWizard missing;
    missing.begin(profile, frame);
    start(missing, frame);
    frame.axis_available[0] = false;
    press(missing, frame, ExternalDriveButton::A);
    EXPECT(std::string(missing.title()) == "CENTER WHEEL - A CAPTURE");
    EXPECT(std::string(missing.status()).find("RETRY") != std::string::npos);

    frame.axis_available[0] = true;
    frame.axes[0] = 100;
    press(missing, frame, ExternalDriveButton::A);
    frame.axes[0] = 150;
    press(missing, frame, ExternalDriveButton::A);
    EXPECT(std::string(missing.title()) == "TURN FULL LEFT - A CAPTURE");

    frame.device_epoch = 31;
    missing.update(frame);
    EXPECT(!missing.active());
    EXPECT(!missing.consume_save_request());

    ExternalDriveWizard disconnected;
    frame.connected = false;
    disconnected.begin(profile, frame);
    EXPECT(!disconnected.active());
    frame.connected = true;
    disconnected.begin(profile, frame);
    frame.connected = false;
    disconnected.update(frame);
    EXPECT(!disconnected.active());
}

void navigation_owner_prime_and_wrong_side() {
    ExternalDriveProfile profile;
    ExternalDriveFrame frame;
    frame.connected = true;
    frame.device_epoch = 40;
    ExternalDriveWizard wizard;
    wizard.begin(profile, frame);
    start(wizard, frame);

    frame.buttons.a = true;
    wizard.prime_navigation(frame.buttons);
    wizard.update(frame);
    EXPECT(std::string(wizard.title()) == "CENTER WHEEL - A CAPTURE");

    frame.axes[0] = 100;
    press(wizard, frame, ExternalDriveButton::A);
    frame.axes[0] = 3000;
    frame.buttons = {};
    wizard.update(frame);

    frame.axes[0] = -24000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "TURN FULL RIGHT - A CAPTURE");

    frame.axes[0] = -22000;
    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "TURN FULL RIGHT - A CAPTURE");
    EXPECT(!wizard.consume_save_request());

    frame.axes[0] = 28000;
    frame.buttons.a = true;
    wizard.prime_navigation(frame.buttons);
    wizard.update(frame);
    EXPECT(std::string(wizard.title()) == "TURN FULL RIGHT - A CAPTURE");

    press(wizard, frame, ExternalDriveButton::A);
    EXPECT(std::string(wizard.title()) == "CALIBRATION READY - A SAVE");
    press(wizard, frame, ExternalDriveButton::A);
    const auto candidate = wizard.consume_save_request();
    EXPECT(bool(candidate));
    if (candidate) EXPECT(!candidate->steering.inverted && candidate->steering.normalize(-24000) == -1.f);

    // Check localized row generation across all 4 built-in languages.
    wizard.begin(profile, frame);
    EXPECT(!wizard.consume_save_request() && wizard.selected() == 0);
    EXPECT(wizard.rows(frame, UiLanguage::English).size() == 10u);
    EXPECT(wizard.rows(frame, UiLanguage::SimplifiedChinese).size() == 10u);
    EXPECT(wizard.rows(frame, UiLanguage::TraditionalChinese).size() == 10u);
    EXPECT(wizard.rows(frame, UiLanguage::Japanese).size() == 10u);
}

} // namespace

int main() {
    RUN(staged_buttons_held_retry_and_io);
    analog_pedals(true, true);
    analog_pedals(false, false);
    RUN(conflict_unavailable_cancel_and_bad_span);
    RUN(navigation_owner_prime_and_wrong_side);
    return test::report();
}
