// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include "switch_usb_simwheel/external_drive_profile.hpp"
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

namespace switch_usb_simwheel {

inline std::optional<ExternalDriveProfile> load_external_drive_profile(
    const std::filesystem::path& path, std::string* error = nullptr) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        if (error) *error = "PROFILE NOT FOUND";
        return std::nullopt;
    }
    std::string text(8193, '\0');
    input.read(text.data(), static_cast<std::streamsize>(text.size()));
    const auto size = input.gcount();
    if (input.bad() || size > 8192) {
        if (error) *error = "PROFILE TOO LARGE OR READ FAILED";
        return std::nullopt;
    }
    text.resize(static_cast<std::size_t>(size));
    return parse_external_drive_profile(text, error);
}

// Transactional profile save: writes to <path>.new, reads back & verifies hash,
// rotates valid previous file to <path>.previous (or corrupt file to <path>.rejected),
// and atomically renames into place with rollback on failure.
inline bool save_external_drive_profile(const std::filesystem::path& path, const ExternalDriveProfile& profile) {
    const auto text = serialize_external_drive_profile(profile);
    if (text.empty()) return false;
    std::error_code ec;
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path(), ec);
        if (ec) return false;
    }
    auto temporary = path;
    temporary += ".new";
    auto previous = path;
    previous += ".previous";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) return false;
        output.write(text.data(), static_cast<std::streamsize>(text.size()));
        output.flush();
        if (!output) return false;
        output.close();
        if (output.fail()) return false;
    }
    const auto checked = load_external_drive_profile(temporary);
    if (!checked || external_drive_profile_key(*checked) != external_drive_profile_key(profile)) return false;

    const bool existed = std::filesystem::exists(path, ec);
    if (ec) return false;
    auto backup = previous;
    if (existed) {
        // A corrupted current file must not overwrite the last known-good backup.
        if (!load_external_drive_profile(path)) {
            backup = path;
            backup += ".rejected";
        }
        std::filesystem::remove(backup, ec);
        if (ec) return false;
        std::filesystem::rename(path, backup, ec);
        if (ec) return false;
    }
    std::filesystem::rename(temporary, path, ec);
    if (ec) {
        if (existed) {
            std::error_code restore;
            std::filesystem::rename(backup, path, restore);
        }
        return false;
    }
    return true;
}

} // namespace switch_usb_simwheel
