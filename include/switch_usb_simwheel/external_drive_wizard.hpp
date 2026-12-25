// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include "switch_usb_simwheel/external_drive_profile.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace switch_usb_simwheel {

enum class UiLanguage : unsigned {
    English = 0,
    SimplifiedChinese = 1,
    TraditionalChinese = 2,
    Japanese = 3,
};

namespace detail {
inline const char* tr4(UiLanguage lang, const char* en, const char* zh_cn, const char* zh_tw, const char* ja) {
    switch (lang) {
        case UiLanguage::SimplifiedChinese:  return zh_cn;
        case UiLanguage::TraditionalChinese: return zh_tw;
        case UiLanguage::Japanese:           return ja;
        default:                             return en;
    }
}
} // namespace detail

// Menu-only staged calibration wizard. Never alters the live driving profile
// until the caller explicitly consumes and persists the validated candidate.
class ExternalDriveWizard {
public:
    void begin(const ExternalDriveProfile& profile, const ExternalDriveFrame& frame) {
        draft_ = profile;
        epoch_ = frame.device_epoch;
        active_ = frame.connected;
        step_ = row_ = 0;
        if (draft_.pedals == ExternalPedalMode::Combined) draft_.throttle.axis = draft_.combined.axis;
        previous_ = external_drive_button_bits(frame.buttons);
        status_.clear();
        candidate_.reset();
        save_requested_ = false;
    }

    void update(const ExternalDriveFrame& frame) {
        if (!active_) return;
        if (!frame.connected || epoch_ != frame.device_epoch) {
            cancel();
            status_ = "CONTROLLER CHANGED - CALIBRATION CANCELLED";
            return;
        }
        const auto bits = external_drive_button_bits(frame.buttons);
        const auto edges = bits & ~previous_;
        previous_ = bits;
        const auto pressed = [&](ExternalDriveButton button) { return (edges & (1u << unsigned(button))) != 0u; };
        if (pressed(ExternalDriveButton::B)) { cancel(); return; }
        const int change = int(pressed(ExternalDriveButton::Right)) - int(pressed(ExternalDriveButton::Left));

        if (step_ == 0) {
            row_ = std::clamp(row_ + int(pressed(ExternalDriveButton::Down)) - int(pressed(ExternalDriveButton::Up)), 0, 9);
            const auto cycle_axis = [&](ExternalDriveAxis& value) { value = ExternalDriveAxis((int(value) + change + 4) % 4); };
            if (change) {
                if (row_ == 0) cycle_axis(draft_.steering.axis);
                if (row_ == 1) draft_.pedals = ExternalPedalMode((int(draft_.pedals) + change + 3) % 3);
                if (row_ == 2) { cycle_axis(draft_.throttle.axis); draft_.combined.axis = draft_.throttle.axis; }
                if (row_ == 3) cycle_axis(draft_.brake.axis);
                if (row_ == 4) draft_.shifts = ExternalShiftMode((int(draft_.shifts) + change + 4) % 4);
                if (row_ == 5) draft_.up = ExternalDriveButton((int(draft_.up) + change + 8) % 8);
                if (row_ == 6) draft_.down = ExternalDriveButton((int(draft_.down) + change + 8) % 8);
                if (row_ == 7) draft_.steering.deadzone = std::clamp(draft_.steering.deadzone + change * 0.01f, 0.f, 0.2f);
                if (row_ == 8) draft_.steering.full_scale = std::clamp(draft_.steering.full_scale + change * 0.05f, 0.1f, 1.f);
            }
            if (row_ == 9 && pressed(ExternalDriveButton::A)) {
                if (!draft_.valid()) { status_ = "AXES OR BUTTONS CONFLICT - CHECK MAPPING"; return; }
                calibration_.begin(draft_, frame);
                step_ = 1;
                status_.clear();
            }
            return;
        }

        if (step_ == 2 || step_ == 3) calibration_.observe_range(frame);
        if (!pressed(ExternalDriveButton::A)) return;

        bool okay = true;
        if (step_ == 1) {
            okay = calibration_.capture_center(frame);
            center_ = float(frame.axes[unsigned(draft_.steering.axis)]);
        }
        if (step_ == 2) {
            okay = calibration_.capture_steering_left(frame);
            left_ = float(frame.axes[unsigned(draft_.steering.axis)]);
        }
        if (step_ == 3) {
            const float right = float(frame.axes[unsigned(draft_.steering.axis)]);
            okay = std::abs(right - center_) >= 512.f && double(right - center_) * double(left_ - center_) < 0.0;
            if (okay && draft_.pedals == ExternalPedalMode::Buttons) { finish(); return; }
        }
        if (step_ == 4) okay = calibration_.capture_pedal(0, false, frame) && calibration_.capture_pedal(1, false, frame);
        if (step_ == 5) okay = calibration_.capture_pedal(0, true, frame);
        if (step_ == 6) {
            okay = calibration_.capture_pedal(1, true, frame);
            if (okay) { finish(); return; }
        }
        if (step_ == 7) { save_requested_ = true; return; }
        if (okay) { ++step_; status_.clear(); }
        else status_ = "AXIS RANGE TOO SMALL OR UNAVAILABLE - RETRY";
    }

    bool active() const { return active_; }
    void prime_navigation(const DrivingButtons& held) { previous_ = external_drive_button_bits(held); }
    void cancel() { active_ = false; calibration_.cancel(); candidate_.reset(); save_requested_ = false; }

    std::optional<ExternalDriveProfile> consume_save_request() {
        if (!save_requested_) return std::nullopt;
        save_requested_ = false;
        return candidate_;
    }

    void save_result(bool saved) {
        if (saved) cancel();
        else status_ = "SAVE FAILED - A RETRY / B CANCEL";
    }

    const char* status() const { return status_.c_str(); }
    int selected() const { return step_ == 0 ? row_ : -1; }

    const char* title() const {
        constexpr const char* names[] = {
            "WHEEL MAPPING",
            "CENTER WHEEL - A CAPTURE",
            "TURN FULL LEFT - A CAPTURE",
            "TURN FULL RIGHT - A CAPTURE",
            "RELEASE BOTH PEDALS - A CAPTURE",
            "FULL THROTTLE - A CAPTURE",
            "FULL BRAKE - A CAPTURE",
            "CALIBRATION READY - A SAVE"
        };
        return names[step_];
    }

    std::vector<std::string> rows(const ExternalDriveFrame& frame, UiLanguage lang = UiLanguage::English) const {
        if (step_ == 0) {
            constexpr const char* en_modes[] = {"BUTTONS / LINEAR TRIGGERS", "COMBINED AXIS", "SEPARATE AXES"};
            constexpr const char* en_shifts[] = {"SESSION SETTING", "B / Y", "R / L", "CUSTOM"};
            constexpr const char* zh_cn_modes[] = {"按键 / 线性扳机", "共用踏板轴", "独立踏板轴"};
            constexpr const char* zh_cn_shifts[] = {"跟随换挡设置", "B / Y", "R / L", "自定义"};
            constexpr const char* zh_tw_modes[] = {"按鍵 / 線性扳機", "共用踏板軸", "獨立踏板軸"};
            constexpr const char* zh_tw_shifts[] = {"跟隨換檔設定", "B / Y", "R / L", "自訂"};
            constexpr const char* ja_modes[] = {"ボタン / アナログトリガー", "共通ペダル軸", "独立ペダル軸"};
            constexpr const char* ja_shifts[] = {"シフト設定に従う", "B / Y", "R / L", "カスタム"};
            const char* const* m = (lang == UiLanguage::SimplifiedChinese) ? zh_cn_modes
                : (lang == UiLanguage::TraditionalChinese) ? zh_tw_modes
                : (lang == UiLanguage::Japanese) ? ja_modes : en_modes;
            const char* const* sh = (lang == UiLanguage::SimplifiedChinese) ? zh_cn_shifts
                : (lang == UiLanguage::TraditionalChinese) ? zh_tw_shifts
                : (lang == UiLanguage::Japanese) ? ja_shifts : en_shifts;
            return {
                std::string(detail::tr4(lang, "STEER AXIS: ", "转向轴： ", "轉向軸： ", "ステアリング軸： ")) + external_drive_axis_name(draft_.steering.axis),
                std::string(detail::tr4(lang, "PEDALS: ", "踏板输入： ", "踏板輸入： ", "ペダル入力： ")) + m[unsigned(draft_.pedals)],
                std::string(detail::tr4(lang, "THROTTLE / COMBINED: ", "油门 / 共用轴： ", "油門 / 共用軸： ", "アクセル / 共通軸： ")) + external_drive_axis_name(draft_.throttle.axis),
                std::string(detail::tr4(lang, "BRAKE AXIS: ", "刹车轴： ", "煞車軸： ", "ブレーキ軸： ")) + external_drive_axis_name(draft_.brake.axis),
                std::string(detail::tr4(lang, "GEAR BUTTONS: ", "换挡按键： ", "換檔按鍵： ", "シフトボタン： ")) + sh[unsigned(draft_.shifts)],
                std::string(detail::tr4(lang, "CUSTOM UP: ", "自定义升挡： ", "自訂升檔： ", "カスタムシフトアップ： ")) + external_drive_button_name(draft_.up),
                std::string(detail::tr4(lang, "CUSTOM DOWN: ", "自定义降挡： ", "自訂降檔： ", "カスタムシフトダウン： ")) + external_drive_button_name(draft_.down),
                std::string(detail::tr4(lang, "STEER DEADZONE: ", "转向死区： ", "轉向死區： ", "ステアデッドゾーン： ")) + std::to_string(int(std::lround(draft_.steering.deadzone * 100.f))) + "%",
                std::string(detail::tr4(lang, "FULL TURN RANGE: ", "打满所需行程： ", "打滿所需行程： ", "フルロック範囲： ")) + std::to_string(int(std::lround(draft_.steering.full_scale * 100.f))) + "%",
                detail::tr4(lang, "START CALIBRATION", "开始校准", "開始校準", "キャリブレーション開始")
            };
        }
        std::vector<std::string> result;
        for (unsigned axis = 0; axis < 4u; ++axis) {
            result.push_back(std::string(external_drive_axis_name(ExternalDriveAxis(axis))) + ": " +
                             (frame.axis_available[axis] ? std::to_string(frame.axes[axis]) : "UNAVAILABLE"));
        }
        result.push_back("DIRECT USB HID / NPAD INPUT - MOTOR FFB NOT YET ENABLED");
        return result;
    }

private:
    void finish() {
        ExternalDriveProfile result{};
        if (!calibration_.commit(result)) {
            status_ = "CALIBRATION INVALID - B CANCEL AND RETRY";
            return;
        }
        candidate_ = result;
        step_ = 7;
        status_.clear();
    }

    ExternalDriveCalibration calibration_{};
    ExternalDriveProfile draft_{};
    std::optional<ExternalDriveProfile> candidate_{};
    std::uint64_t epoch_ = 0;
    std::uint32_t previous_ = 0;
    bool active_ = false;
    bool save_requested_ = false;
    int step_ = 0;
    int row_ = 0;
    float center_ = 0.f;
    float left_ = 0.f;
    std::string status_{};
};

} // namespace switch_usb_simwheel
