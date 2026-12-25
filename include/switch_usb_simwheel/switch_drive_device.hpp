// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include "switch_usb_simwheel/drive_device_owner.hpp"
#include "switch_usb_simwheel/usb_gamepad_parser.hpp"
#include <array>
#include <cstdint>

#ifdef __SWITCH__
#include <switch.h>

namespace switch_usb_simwheel {

// Safely enable standard Switch styles plus GameCube analog triggers (NpadGc)
// and generic external controllers (NpadSystemExt) without triggering libnx's
// diagAbortWithResult if a firmware/emulator rejects an extended style bit.
inline u32 configure_switch_npad_styles(u32 max_players = 8) {
    if (max_players < 1) max_players = 1;
    if (max_players > 8) max_players = 8;
    HidNpadIdType ids[9]{};
    for (u32 i = 0; i < max_players; ++i) ids[i] = static_cast<HidNpadIdType>(i);
    ids[max_players] = HidNpadIdType_Handheld;
    hidInitializeNpad();
    hidSetSupportedNpadIdType(ids, max_players + 1);
    constexpr u32 candidates[] = {
        HidNpadStyleSet_NpadStandard | HidNpadStyleTag_NpadGc | HidNpadStyleTag_NpadSystemExt,
        HidNpadStyleSet_NpadStandard | HidNpadStyleTag_NpadGc,
        HidNpadStyleSet_NpadStandard
    };
    for (u32 style_set : candidates) {
        if (R_SUCCEEDED(hidSetSupportedNpadStyleSet(style_set))) return style_set;
    }
    padConfigureInput(max_players, HidNpadStyleSet_NpadStandard);
    return HidNpadStyleSet_NpadStandard;
}

class SwitchDriveDeviceMux {
public:
    SwitchDriveDeviceMux() {
        padInitialize(&pads_[0], HidNpadIdType_Handheld);
        for (unsigned i = 1; i < 9; ++i) padInitialize(&pads_[i], static_cast<HidNpadIdType>(i - 1));
    }

    void update(PadState& selected, unsigned requested = 0) {
        std::array<DriveDeviceOwner::Device, 9> devices{};
        for (unsigned i = 0; i < 9; ++i) {
            padUpdate(&pads_[i]);
            const auto style = padGetStyleSet(&pads_[i]);
            const bool conn = padIsConnected(&pads_[i]) && style != 0;
            bool active = false;
            if (conn) {
                const auto btns = padGetButtons(&pads_[i]);
                const auto ls = padGetStickPos(&pads_[i], 0);
                const auto rs = padGetStickPos(&pads_[i], 1);
                const auto gcl = padGetGcTriggerPos(&pads_[i], 0);
                const auto gcr = padGetGcTriggerPos(&pads_[i], 1);
                const bool stick_act = stick_latches_[i].update(true, ls.x, ls.y, rs.x, rs.y);
                active = (btns != 0) || stick_act || gcl > 2500u || gcr > 2500u;
            } else {
                stick_latches_[i].reset();
            }
            devices[i] = {conn, style, active};
        }
        const auto slot = owner_.update(devices, requested);
        selected_active_ = slot ? devices[slot - 1].active : false;
        selected = slot ? pads_[slot - 1] : PadState{};
    }

    HidNpadIdType id() const {
        return owner_.slot() == 1
            ? HidNpadIdType_Handheld
            : static_cast<HidNpadIdType>(owner_.slot() > 1 ? owner_.slot() - 2 : 0);
    }
    std::uint64_t epoch() const { return owner_.epoch(); }
    unsigned slot() const { return owner_.slot(); }
    bool selected_active() const { return selected_active_; }

private:
    std::array<PadState, 9> pads_{};
    std::array<StickActivityLatch, 9> stick_latches_{};
    DriveDeviceOwner owner_;
    bool selected_active_ = false;
};

} // namespace switch_usb_simwheel
#endif
