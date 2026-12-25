// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#include "switch_usb_simwheel/external_drive_store.hpp"
#include "test_framework.hpp"
#include <chrono>

int main() {
    using namespace switch_usb_simwheel;
    namespace fs = std::filesystem;

    const auto dir = fs::temp_directory_path() /
                     ("simwheel_drive_store_" +
                      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto file = dir / "controls" / "active_wheel.ini";

    ExternalDriveProfile p;
    EXPECT(save_external_drive_profile(file, p));
    auto read = load_external_drive_profile(file);
    EXPECT(read.has_value());
    EXPECT(read && external_drive_profile_key(*read) == external_drive_profile_key(p));

    const auto original = p;
    p.steering.inverted = true;
    p.pedals = ExternalPedalMode::Separate;
    p.throttle = {ExternalDriveAxis::LY, -32767.f, 32767.f, 0.03f, true};
    EXPECT(save_external_drive_profile(file, p));
    read = load_external_drive_profile(file);
    EXPECT(read && external_drive_profile_key(*read) == external_drive_profile_key(p));

    {
        std::ofstream corrupt(file, std::ios::trunc);
        corrupt << "interrupted current file";
    }
    EXPECT(save_external_drive_profile(file, p));
    const auto retained = load_external_drive_profile(file.string() + ".previous");
    EXPECT(retained && external_drive_profile_key(*retained) == external_drive_profile_key(original));
    EXPECT(fs::exists(file.string() + ".rejected"));

    auto invalid = p;
    invalid.steering.center = invalid.steering.minimum;
    EXPECT(!save_external_drive_profile(file, invalid));
    read = load_external_drive_profile(file);
    EXPECT(read && external_drive_profile_key(*read) == external_drive_profile_key(p));

    {
        std::ofstream oversized(dir / "large.ini");
        oversized << std::string(8193, 'x');
    }
    EXPECT(!load_external_drive_profile(dir / "large.ini"));

    {
        std::ofstream blocker(dir / "blocked");
        blocker << "file";
    }
    EXPECT(!save_external_drive_profile(dir / "blocked" / "cannot.ini", p));
    EXPECT(!load_external_drive_profile(dir / "missing.ini"));

    std::error_code ec;
    fs::remove_all(dir, ec);
    return test::report();
}
