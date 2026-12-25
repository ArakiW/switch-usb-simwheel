// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include "switch_usb_simwheel/driving_controls.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace switch_usb_simwheel {

enum class ExternalDriveAxis : unsigned { LX = 0, LY = 1, RX = 2, RY = 3 };
enum class ExternalDriveButton : unsigned {
    B = 0, Y = 1, L = 2, R = 3, X = 4, A = 5, ZL = 6, ZR = 7,
    Up = 8, Down = 9, Left = 10, Right = 11, L3 = 12, R3 = 13, Plus = 14, Minus = 15, None = 16
};
enum class ExternalPedalMode : unsigned { Buttons = 0, Combined = 1, Separate = 2 };
enum class ExternalShiftMode : unsigned { Session = 0, Face = 1, Shoulders = 2, Custom = 3 };

struct ExternalSignedAxis {
    ExternalDriveAxis axis = ExternalDriveAxis::LX;
    float minimum = -32767.f, center = 0.f, maximum = 32767.f, deadzone = 0.02f, full_scale = 1.f;
    bool inverted = false;

    bool valid() const {
        for (float x : {minimum, center, maximum, deadzone, full_scale}) {
            if (!std::isfinite(x)) return false;
        }
        return unsigned(axis) < 4u &&
               minimum >= -32768.f && maximum <= 32767.f &&
               center - minimum >= 1.f && maximum - center >= 1.f &&
               deadzone >= 0.f && deadzone <= 0.5f &&
               full_scale >= 0.05f && full_scale <= 1.f;
    }

    float normalize(std::int32_t raw) const {
        if (!valid()) return 0.f;
        const float value = raw >= center
            ? (float(raw) - center) / (maximum - center)
            : (float(raw) - center) / (center - minimum);
        const float magnitude = std::clamp(std::abs(value) / full_scale, 0.f, 1.f);
        const float output = std::max(0.f, (magnitude - deadzone) / (1.f - deadzone));
        return (value < 0.f ? -output : output) * (inverted ? -1.f : 1.f);
    }
};

struct ExternalPedalAxis {
    ExternalDriveAxis axis = ExternalDriveAxis::RY;
    float minimum = 0.f, maximum = 32767.f, deadzone = 0.02f;
    bool inverted = false;

    bool valid() const {
        return unsigned(axis) < 4u &&
               std::isfinite(minimum) && std::isfinite(maximum) && std::isfinite(deadzone) &&
               minimum >= -32768.f && maximum <= 32767.f &&
               maximum - minimum >= 1.f &&
               deadzone >= 0.f && deadzone <= 0.5f;
    }

    float normalize(std::int32_t raw) const {
        if (!valid()) return 0.f;
        float value = std::clamp((float(raw) - minimum) / (maximum - minimum), 0.f, 1.f);
        if (inverted) value = 1.f - value;
        return std::max(0.f, (value - deadzone) / (1.f - deadzone));
    }
};

struct ExternalDriveProfile {
    ExternalSignedAxis steering{};
    ExternalSignedAxis combined{ExternalDriveAxis::RY, -32767.f, 0.f, 32767.f, 0.02f, 1.f, false};
    ExternalPedalAxis throttle{};
    ExternalPedalAxis brake{ExternalDriveAxis::RX, 0.f, 32767.f, 0.02f, false};
    ExternalPedalMode pedals = ExternalPedalMode::Buttons;
    ExternalShiftMode shifts = ExternalShiftMode::Session;
    ExternalDriveButton up = ExternalDriveButton::R;
    ExternalDriveButton down = ExternalDriveButton::L;
    ExternalDriveButton gas = ExternalDriveButton::ZR;
    ExternalDriveButton stop = ExternalDriveButton::ZL;
    float reference_lock_degrees = 900.f; // display metadata, never hardware soft-lock/FFB

    bool valid() const {
        if (!steering.valid() || !combined.valid() || !throttle.valid() || !brake.valid() ||
            unsigned(pedals) > 2u || unsigned(shifts) > 3u ||
            !std::isfinite(reference_lock_degrees) ||
            reference_lock_degrees < 90.f || reference_lock_degrees > 2160.f) {
            return false;
        }
        // D-pad / menu / stick clicks keep their navigation and HUD ownership.
        if (unsigned(gas) > 7u || unsigned(stop) > 7u || gas == stop) return false;
        if (shifts == ExternalShiftMode::Custom && (unsigned(up) > 7u || unsigned(down) > 7u || up == down))
            return false;
        if (pedals == ExternalPedalMode::Combined && combined.axis == steering.axis) return false;
        if (pedals == ExternalPedalMode::Separate &&
            (throttle.axis == brake.axis || throttle.axis == steering.axis || brake.axis == steering.axis))
            return false;
        if (pedals == ExternalPedalMode::Buttons && shifts == ExternalShiftMode::Custom &&
            (up == gas || up == stop || down == gas || down == stop))
            return false;
        if (pedals == ExternalPedalMode::Buttons && shifts != ExternalShiftMode::Custom &&
            (gas != ExternalDriveButton::ZR || stop != ExternalDriveButton::ZL))
            return false;
        return true;
    }
};

struct ExternalDriveFrame {
    bool connected = false;
    std::uint64_t device_epoch = 0; // exact platform owner/connect/style generation
    std::array<std::int32_t, 4> axes{};
    std::array<bool, 4> axis_available{true, true, true, true};
    DrivingButtons buttons{};
    float analog_throttle = 0.f;
    float analog_brake = 0.f;
    float analog_clutch = 0.f;
    bool has_analog_triggers = false;
};

inline std::uint32_t external_drive_button_bits(const DrivingButtons& b) {
    const bool fields[] = {
        b.b, b.y, b.l, b.r, b.x, b.a, b.zl, b.zr,
        b.up, b.down, b.left, b.right, b.stick_l, b.stick_r, b.plus, b.minus
    };
    std::uint32_t bits = 0;
    for (unsigned i = 0; i < 16u; ++i) if (fields[i]) bits |= 1u << i;
    return bits;
}

inline DrivingButtons external_drive_buttons(std::uint32_t bits) {
    DrivingButtons b{};
    bool* fields[] = {
        &b.b, &b.y, &b.l, &b.r, &b.x, &b.a, &b.zl, &b.zr,
        &b.up, &b.down, &b.left, &b.right, &b.stick_l, &b.stick_r, &b.plus, &b.minus
    };
    for (unsigned i = 0; i < 16u; ++i) *fields[i] = (bits & (1u << i)) != 0u;
    return b;
}

inline const char* external_drive_axis_name(ExternalDriveAxis axis) {
    constexpr const char* names[] = {"LX", "LY", "RX", "RY"};
    return unsigned(axis) < 4u ? names[unsigned(axis)] : "UNKNOWN";
}

inline const char* external_drive_button_name(ExternalDriveButton button) {
    constexpr const char* names[] = {
        "B", "Y", "L", "R", "X", "A", "ZL", "ZR",
        "UP", "DOWN", "LEFT", "RIGHT", "L3", "R3", "PLUS", "MINUS", "NONE"
    };
    return unsigned(button) <= 16u ? names[unsigned(button)] : "UNKNOWN";
}

inline std::pair<ExternalDriveButton, ExternalDriveButton> external_drive_shift_buttons(
    const ExternalDriveProfile& profile, const DrivingSettings& settings) {
    if (profile.shifts == ExternalShiftMode::Custom) return {profile.up, profile.down};
    const bool shoulders = profile.shifts == ExternalShiftMode::Shoulders ||
        (profile.shifts == ExternalShiftMode::Session && settings.shift_preset == ShiftButtonPreset::Shoulders);
    return shoulders
        ? std::pair{ExternalDriveButton::R, ExternalDriveButton::L}
        : std::pair{ExternalDriveButton::B, ExternalDriveButton::Y};
}

inline std::string serialize_external_drive_profile(const ExternalDriveProfile& p) {
    if (!p.valid()) return {};
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(9) << "[HEADER]\nVERSION=1\nTRANSPORT=USB_DIRECT\n";
    const auto signed_axis = [&](const char* name, const ExternalSignedAxis& a) {
        out << '\n' << '[' << name << "]\n"
            << "AXIS=" << external_drive_axis_name(a.axis) << '\n'
            << "MIN=" << a.minimum << '\n'
            << "CENTER=" << a.center << '\n'
            << "MAX=" << a.maximum << '\n'
            << "INVERT=" << (a.inverted ? 1 : 0) << '\n'
            << "DEADZONE=" << a.deadzone << '\n'
            << "FULL_SCALE=" << a.full_scale << '\n';
    };
    signed_axis("STEER", p.steering);
    out << "LOCK_REFERENCE=" << p.reference_lock_degrees << '\n';
    constexpr const char* modes[] = {"BUTTONS", "COMBINED", "SEPARATE"};
    out << "\n[PEDALS]\nMODE=" << modes[unsigned(p.pedals)] << '\n';
    if (p.pedals == ExternalPedalMode::Combined) signed_axis("COMBINED", p.combined);
    if (p.pedals == ExternalPedalMode::Separate) {
        for (const auto& entry : {std::pair{"THROTTLE", p.throttle}, std::pair{"BRAKE", p.brake}}) {
            const auto& a = entry.second;
            out << "\n[" << entry.first << "]\n"
                << "AXIS=" << external_drive_axis_name(a.axis) << '\n'
                << "MIN=" << a.minimum << '\n'
                << "MAX=" << a.maximum << '\n'
                << "INVERT=" << (a.inverted ? 1 : 0) << '\n'
                << "DEADZONE=" << a.deadzone << '\n';
        }
    }
    constexpr const char* shifts[] = {"SESSION", "FACE", "SHOULDERS", "CUSTOM"};
    out << "\n[BUTTONS]\n"
        << "SHIFT=" << shifts[unsigned(p.shifts)] << '\n'
        << "UP=" << external_drive_button_name(p.up) << '\n'
        << "DOWN=" << external_drive_button_name(p.down) << '\n'
        << "THROTTLE=" << external_drive_button_name(p.gas) << '\n'
        << "BRAKE=" << external_drive_button_name(p.stop) << '\n';
    return out.str();
}

namespace detail {

struct StrictIniSection {
    std::map<std::string, std::string> kv;
    std::vector<std::string> key_order;

    std::optional<std::string> try_get(const std::string& key) const {
        const auto it = kv.find(key);
        if (it == kv.end()) return std::nullopt;
        return it->second;
    }

    std::string get(const std::string& key, const std::string& fallback = {}) const {
        const auto it = kv.find(key);
        return it == kv.end() ? fallback : it->second;
    }
};

struct StrictIniFile {
    std::map<std::string, StrictIniSection> sections;
    std::vector<std::string> section_order;

    const StrictIniSection& section(const std::string& name) const {
        static const StrictIniSection empty{};
        const auto it = sections.find(name);
        return it == sections.end() ? empty : it->second;
    }
};

inline std::string trim_ascii(std::string_view sv) {
    std::size_t first = 0;
    while (first < sv.size() && (sv[first] == ' ' || sv[first] == '\t' || sv[first] == '\r')) ++first;
    std::size_t last = sv.size();
    while (last > first && (sv[last - 1] == ' ' || sv[last - 1] == '\t' || sv[last - 1] == '\r')) --last;
    return std::string(sv.substr(first, last - first));
}

inline std::optional<StrictIniFile> parse_strict_ini(std::string_view text, std::string* error) {
    const auto fail = [&](const char* reason) -> std::optional<StrictIniFile> {
        if (error) *error = reason;
        return std::nullopt;
    };
    StrictIniFile out;
    std::istringstream lines{std::string(text)};
    std::string raw_line;
    std::string cur_section;
    std::set<std::string> seen_sections;
    std::set<std::string> seen_keys;
    while (std::getline(lines, raw_line)) {
        const std::string line = trim_ascii(raw_line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            const auto end = line.find(']');
            if (end == std::string::npos || end + 1 != line.size()) return fail("external.malformed_section");
            cur_section = trim_ascii(std::string_view(line).substr(1, end - 1));
            if (cur_section.empty()) return fail("external.malformed_section");
            if (!seen_sections.insert(cur_section).second) return fail("external.duplicate_section");
            out.section_order.push_back(cur_section);
            out.sections[cur_section] = StrictIniSection{};
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos || cur_section.empty()) return fail("external.malformed_field");
        const std::string key = trim_ascii(std::string_view(line).substr(0, eq));
        const std::string val = trim_ascii(std::string_view(line).substr(eq + 1));
        if (key.empty()) return fail("external.malformed_field");
        if (!seen_keys.insert(cur_section + "|" + key).second) return fail("external.duplicate_field");
        auto& sec = out.sections[cur_section];
        sec.kv[key] = val;
        sec.key_order.push_back(key);
    }
    return out;
}

inline bool numeric(const StrictIniSection& section, const char* key, float& out, float fallback, bool required = false) {
    const auto text = section.try_get(key);
    if (!text) { out = fallback; return !required; }
    if (text->empty() || std::isspace(static_cast<unsigned char>(text->back()))) return false;
    std::istringstream in(*text);
    in.imbue(std::locale::classic());
    float value = 0.f;
    if (!(in >> value) || !in.eof() || !std::isfinite(value)) return false;
    out = value;
    return true;
}

inline bool axis(const StrictIniSection& s, ExternalDriveAxis& out) {
    const auto name = s.get("AXIS");
    for (unsigned i = 0; i < 4u; ++i) {
        if (name == external_drive_axis_name(ExternalDriveAxis(i))) {
            out = ExternalDriveAxis(i);
            return true;
        }
    }
    return false;
}

inline bool signed_axis(const StrictIniSection& s, ExternalSignedAxis& a) {
    float inverted = 0.f;
    if (!axis(s, a.axis) ||
        !numeric(s, "MIN", a.minimum, 0.f, true) ||
        !numeric(s, "CENTER", a.center, 0.f, true) ||
        !numeric(s, "MAX", a.maximum, 0.f, true) ||
        !numeric(s, "DEADZONE", a.deadzone, 0.02f) ||
        !numeric(s, "FULL_SCALE", a.full_scale, 1.f) ||
        !numeric(s, "INVERT", inverted, 0.f) ||
        (inverted != 0.f && inverted != 1.f)) {
        return false;
    }
    a.inverted = inverted != 0.f;
    return a.valid();
}

inline bool pedal_axis(const StrictIniSection& s, ExternalPedalAxis& a) {
    float inverted = 0.f;
    if (!axis(s, a.axis) ||
        !numeric(s, "MIN", a.minimum, 0.f, true) ||
        !numeric(s, "MAX", a.maximum, 0.f, true) ||
        !numeric(s, "DEADZONE", a.deadzone, 0.02f) ||
        !numeric(s, "INVERT", inverted, 0.f) ||
        (inverted != 0.f && inverted != 1.f)) {
        return false;
    }
    a.inverted = inverted != 0.f;
    return a.valid();
}

inline bool button(const StrictIniSection& s, const char* key, ExternalDriveButton& out) {
    const auto text = s.try_get(key);
    if (!text) return true;
    for (unsigned i = 0; i <= 16u; ++i) {
        if (*text == external_drive_button_name(ExternalDriveButton(i))) {
            out = ExternalDriveButton(i);
            return true;
        }
    }
    return false;
}

} // namespace detail

inline std::optional<ExternalDriveProfile> parse_external_drive_profile(std::string_view text, std::string* error = nullptr) {
    const auto fail = [&](const char* reason) -> std::optional<ExternalDriveProfile> {
        if (error) *error = reason;
        return std::nullopt;
    };
    if (text.empty() || text.size() > 8192u) return fail("external.profile_extent");
    if (text.size() >= 3u && text.substr(0, 3) == std::string_view("\xef\xbb\xbf", 3)) text.remove_prefix(3);

    std::string issue;
    const auto parsed = detail::parse_strict_ini(text, &issue);
    if (!parsed) {
        if (error) *error = issue;
        return std::nullopt;
    }
    const auto& ini = *parsed;

    for (const auto& section : ini.section_order) {
        const std::string allowed =
            section == "HEADER" ? "|VERSION|TRANSPORT|" :
            section == "STEER" ? "|AXIS|MIN|CENTER|MAX|INVERT|DEADZONE|FULL_SCALE|LOCK_REFERENCE|" :
            section == "PEDALS" ? "|MODE|" :
            section == "COMBINED" ? "|AXIS|MIN|CENTER|MAX|INVERT|DEADZONE|FULL_SCALE|" :
            (section == "THROTTLE" || section == "BRAKE") ? "|AXIS|MIN|MAX|INVERT|DEADZONE|" :
            section == "BUTTONS" ? "|SHIFT|UP|DOWN|THROTTLE|BRAKE|" : "";
        if (allowed.empty()) return fail("external.unknown_section_or_transport");
        for (const auto& key : ini.section(section).key_order) {
            if (allowed.find("|" + key + "|") == std::string::npos) return fail("external.unknown_field");
        }
    }

    float version = 0.f;
    const std::string transport = ini.section("HEADER").get("TRANSPORT");
    if (!detail::numeric(ini.section("HEADER"), "VERSION", version, 0.f, true) || version != 1.f ||
        (transport != "USB_DIRECT" && transport != "NPAD_STANDARD")) {
        return fail("external.unsupported_transport");
    }

    ExternalDriveProfile p{};
    if (!detail::signed_axis(ini.section("STEER"), p.steering) ||
        !detail::numeric(ini.section("STEER"), "LOCK_REFERENCE", p.reference_lock_degrees, 900.f)) {
        return fail("external.steering_calibration");
    }

    const auto mode = ini.section("PEDALS").get("MODE");
    if (mode == "BUTTONS") p.pedals = ExternalPedalMode::Buttons;
    else if (mode == "COMBINED") p.pedals = ExternalPedalMode::Combined;
    else if (mode == "SEPARATE") p.pedals = ExternalPedalMode::Separate;
    else return fail("external.pedal_mode");

    if (p.pedals == ExternalPedalMode::Combined && !detail::signed_axis(ini.section("COMBINED"), p.combined))
        return fail("external.combined_calibration");
    if (p.pedals == ExternalPedalMode::Separate &&
        (!detail::pedal_axis(ini.section("THROTTLE"), p.throttle) ||
         !detail::pedal_axis(ini.section("BRAKE"), p.brake))) {
        return fail("external.separate_calibration");
    }

    const auto& b = ini.section("BUTTONS");
    const auto shift = b.get("SHIFT", "SESSION");
    if (shift == "SESSION") p.shifts = ExternalShiftMode::Session;
    else if (shift == "FACE") p.shifts = ExternalShiftMode::Face;
    else if (shift == "SHOULDERS") p.shifts = ExternalShiftMode::Shoulders;
    else if (shift == "CUSTOM") p.shifts = ExternalShiftMode::Custom;
    else return fail("external.shift_mode");

    if (!detail::button(b, "UP", p.up) || !detail::button(b, "DOWN", p.down) ||
        !detail::button(b, "THROTTLE", p.gas) || !detail::button(b, "BRAKE", p.stop) ||
        !p.valid()) {
        return fail("external.mapping_or_range");
    }
    if (error) error->clear();
    return p;
}

inline std::uint64_t external_drive_profile_key(const ExternalDriveProfile& p) {
    std::uint64_t hash = 14695981039346656037ull;
    const auto append = [&](const auto& value) {
        const auto* bytes = reinterpret_cast<const unsigned char*>(&value);
        for (std::size_t i = 0; i < sizeof(value); ++i) {
            hash ^= bytes[i];
            hash *= 1099511628211ull;
        }
    };
    const auto signed_axis = [&](const ExternalSignedAxis& a) {
        append(a.axis); append(a.minimum); append(a.center); append(a.maximum);
        append(a.deadzone); append(a.full_scale); append(a.inverted);
    };
    signed_axis(p.steering);
    if (p.pedals == ExternalPedalMode::Combined) signed_axis(p.combined);
    if (p.pedals == ExternalPedalMode::Separate) {
        for (const auto* a : {&p.throttle, &p.brake}) {
            append(a->axis); append(a->minimum); append(a->maximum);
            append(a->deadzone); append(a->inverted);
        }
    }
    append(p.pedals);
    append(p.shifts);
    if (p.shifts == ExternalShiftMode::Custom) { append(p.up); append(p.down); }
    if (p.pedals == ExternalPedalMode::Buttons) { append(p.gas); append(p.stop); }
    append(p.reference_lock_degrees);
    return hash;
}

struct ExternalDriveOutput {
    DrivingControlFrame controls{};
    bool connected = false;
    bool profile_valid = false;
    bool absolute_wheel = true;
    bool allow_gyro = false;
    bool release_required = false;
    ExternalPedalMode pedals = ExternalPedalMode::Buttons;
};

class ExternalDriveState {
    DrivingControls mapper_{};
    bool initialized_ = false;
    bool steer_blocked_ = true;
    bool gas_blocked_ = true;
    bool brake_blocked_ = true;
    std::uint64_t epoch_ = 0;
    std::uint64_t profile_key_ = 0;
    std::uint32_t blocked_buttons_ = 0;

public:
    void reset() { *this = ExternalDriveState{}; }

    ExternalDriveOutput update(const ExternalDriveProfile& p, const ExternalDriveFrame& frame,
                               const DrivingSettings& preferences, bool active) {
        ExternalDriveOutput output{};
        output.connected = frame.connected;
        output.profile_valid = p.valid();
        output.pedals = p.pedals;
        const auto key = external_drive_profile_key(p) ^
                         std::uint64_t(unsigned(preferences.shift_preset) + 1u) * 0x9e3779b97f4a7c15ull;
        const auto shift = external_drive_shift_buttons(p, preferences);
        const auto bits = external_drive_button_bits(frame.buttons);
        const bool changed = !initialized_ || epoch_ != frame.device_epoch || profile_key_ != key;
        if (!frame.connected || !output.profile_valid) { reset(); return output; }

        const auto usable = [&](ExternalDriveAxis a) { return unsigned(a) < 4u && frame.axis_available[unsigned(a)]; };
        if (!usable(p.steering.axis) ||
            (p.pedals == ExternalPedalMode::Combined && !usable(p.combined.axis)) ||
            (p.pedals == ExternalPedalMode::Separate && (!usable(p.throttle.axis) || !usable(p.brake.axis)))) {
            reset();
            output.profile_valid = false;
            return output;
        }

        const auto held = [&](ExternalDriveButton b) { return (bits & (1u << unsigned(b))) != 0u; };
        const float steer = p.steering.normalize(frame.axes[unsigned(p.steering.axis)]);
        float gas = 0.f, brake = 0.f;
        if (p.pedals == ExternalPedalMode::Buttons) {
            if (frame.has_analog_triggers) {
                gas = std::isfinite(frame.analog_throttle) ? std::clamp(frame.analog_throttle, 0.f, 1.f) : 0.f;
                brake = std::isfinite(frame.analog_brake) ? std::clamp(frame.analog_brake, 0.f, 1.f) : 0.f;
            } else {
                gas = held(p.gas) ? 1.f : 0.f;
                brake = held(p.stop) ? 1.f : 0.f;
            }
        } else if (p.pedals == ExternalPedalMode::Combined) {
            const float value = p.combined.normalize(frame.axes[unsigned(p.combined.axis)]);
            gas = std::max(0.f, value);
            brake = std::max(0.f, -value);
        } else {
            gas = p.throttle.normalize(frame.axes[unsigned(p.throttle.axis)]);
            brake = p.brake.normalize(frame.axes[unsigned(p.brake.axis)]);
        }

        blocked_buttons_ &= bits;
        if (changed || !active) {
            mapper_.reset();
            blocked_buttons_ |= bits;
            steer_blocked_ = gas_blocked_ = brake_blocked_ = true;
        }
        initialized_ = true;
        epoch_ = frame.device_epoch;
        profile_key_ = key;

        if (std::abs(steer) <= 0.03f) steer_blocked_ = false;
        if (gas <= 0.02f) gas_blocked_ = false;
        if (brake <= 0.02f) brake_blocked_ = false;

        auto available = bits & ~blocked_buttons_;
        const bool up = (available & (1u << unsigned(shift.first))) != 0u;
        const bool down = (available & (1u << unsigned(shift.second))) != 0u;
        available &= ~((1u << unsigned(shift.first)) | (1u << unsigned(shift.second)));
        if (p.pedals == ExternalPedalMode::Buttons)
            available &= ~((1u << unsigned(p.gas)) | (1u << unsigned(p.stop)));
        available &= ~((1u << 0u) | (1u << 1u) | (1u << 6u) | (1u << 7u));
        if (up) available |= 1u << 0u;
        if (down) available |= 1u << 1u;

        auto settings = preferences;
        settings.shift_preset = ShiftButtonPreset::FaceButtons;
        output.controls = mapper_.update(
            settings, external_drive_buttons(available),
            steer_blocked_ ? 0.f : steer, 0.f, active,
            0.f, 0.f, false, frame.analog_clutch);
        output.release_required = steer_blocked_ || gas_blocked_ || brake_blocked_ || blocked_buttons_ != 0u;
        if (!active) return output;
        if (!output.controls.drive.pause) {
            output.controls.drive.throttle = gas_blocked_ ? 0.f : gas;
            output.controls.drive.brake = brake_blocked_ ? 0.f : brake;
        }
        return output;
    }
};

// Staged calibration: never mutates the active driving profile until a
// successful same-device commit passes all axis span and polarity checks.
class ExternalDriveCalibration {
    ExternalDriveProfile draft_{};
    std::uint64_t epoch_ = 0;
    bool active_ = false;
    bool center_ = false;
    bool range_ = false;
    std::array<std::optional<std::int32_t>, 2> rest_{};
    std::array<std::optional<std::int32_t>, 2> full_{};
    std::optional<std::int32_t> steering_left_{};

    bool same(const ExternalDriveFrame& frame) {
        if (!active_ || !frame.connected || frame.device_epoch != epoch_) {
            active_ = false;
            return false;
        }
        return true;
    }

public:
    void begin(const ExternalDriveProfile& profile, const ExternalDriveFrame& frame) {
        draft_ = profile;
        epoch_ = frame.device_epoch;
        active_ = frame.connected && profile.valid();
        center_ = range_ = false;
        rest_ = {};
        full_ = {};
        steering_left_.reset();
    }

    void cancel() { active_ = false; }

    bool capture_center(const ExternalDriveFrame& frame) {
        if (!same(frame) || !frame.axis_available[unsigned(draft_.steering.axis)]) return false;
        const float raw = float(frame.axes[unsigned(draft_.steering.axis)]);
        draft_.steering.center = raw;
        draft_.steering.minimum = raw;
        draft_.steering.maximum = raw;
        center_ = true;
        return true;
    }

    bool observe_range(const ExternalDriveFrame& frame) {
        if (!same(frame) || !center_ || !frame.axis_available[unsigned(draft_.steering.axis)]) return false;
        const float raw = float(frame.axes[unsigned(draft_.steering.axis)]);
        draft_.steering.minimum = std::min(draft_.steering.minimum, raw);
        draft_.steering.maximum = std::max(draft_.steering.maximum, raw);
        range_ = true;
        return true;
    }

    bool capture_steering_left(const ExternalDriveFrame& frame) {
        if (!observe_range(frame) ||
            std::abs(float(frame.axes[unsigned(draft_.steering.axis)]) - draft_.steering.center) < 512.f) {
            return false;
        }
        steering_left_ = frame.axes[unsigned(draft_.steering.axis)];
        return true;
    }

    bool capture_pedal(unsigned pedal, bool pressed, const ExternalDriveFrame& frame) {
        if (!same(frame) || pedal > 1u || draft_.pedals == ExternalPedalMode::Buttons) return false;
        const auto axis = draft_.pedals == ExternalPedalMode::Combined
            ? draft_.combined.axis
            : (pedal ? draft_.brake.axis : draft_.throttle.axis);
        if (!frame.axis_available[unsigned(axis)]) return false;
        (pressed ? full_[pedal] : rest_[pedal]) = frame.axes[unsigned(axis)];
        return true;
    }

    bool commit(ExternalDriveProfile& profile) {
        if (!active_ || !center_ || !range_ || !steering_left_ ||
            draft_.steering.center - draft_.steering.minimum < 512.f ||
            draft_.steering.maximum - draft_.steering.center < 512.f) {
            return false;
        }
        draft_.steering.inverted = float(*steering_left_) > draft_.steering.center;
        if (draft_.pedals != ExternalPedalMode::Buttons) {
            for (unsigned i = 0; i < 2u; ++i) {
                if (!rest_[i] || !full_[i] || std::abs(float(*full_[i]) - float(*rest_[i])) < 1024.f)
                    return false;
            }
            if (draft_.pedals == ExternalPedalMode::Combined) {
                const float low = float(std::min(*full_[0], *full_[1]));
                const float high = float(std::max(*full_[0], *full_[1]));
                const float tolerance = std::max(32.f, (high - low) * std::max(0.005f, draft_.combined.deadzone));
                if (std::abs(float(*rest_[0]) - float(*rest_[1])) > tolerance ||
                    double(*full_[0] - *rest_[0]) * double(*full_[1] - *rest_[1]) >= 0.0) {
                    return false;
                }
                draft_.combined.center = (float(*rest_[0]) + float(*rest_[1])) * 0.5f;
                draft_.combined.minimum = low;
                draft_.combined.maximum = high;
                draft_.combined.inverted = *full_[0] < *full_[1];
            } else {
                for (unsigned i = 0; i < 2u; ++i) {
                    auto& a = i ? draft_.brake : draft_.throttle;
                    a.minimum = float(std::min(*rest_[i], *full_[i]));
                    a.maximum = float(std::max(*rest_[i], *full_[i]));
                    a.inverted = *rest_[i] > *full_[i];
                }
            }
        }
        if (!draft_.valid()) return false;
        profile = draft_;
        active_ = false;
        return true;
    }

    bool active() const { return active_; }
};

} // namespace switch_usb_simwheel
