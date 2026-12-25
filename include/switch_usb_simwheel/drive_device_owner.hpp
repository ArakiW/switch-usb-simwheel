// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace switch_usb_simwheel {

// Single-owner multi-slot device arbitration with deterministic epoch tracking.
// Slots: 1 = handheld, 2..9 = players 1..8. Slot 0 requests automatic ownership.
// Strictly one owner at a time; the platform never combines two devices' axes.
// In Auto mode (requested == 0):
// - Newly connecting an external controller (2..9) while Handheld (1) is owned
//   switches immediately so the external controller works on its very first input.
// - Active input on another connected slot while the current owner is idle
//   hands ownership to that active slot (preferring external slots 2..9).
class DriveDeviceOwner {
public:
    struct Device {
        bool connected = false;
        std::uint32_t style = 0;
        bool active = false;
    };

    unsigned update(const std::array<Device, 9>& devices, unsigned requested) {
        if (requested > 9) requested = 0;
        unsigned next = 0;
        if (requested) {
            if (devices[requested - 1].connected) next = requested;
        } else {
            const bool current_ok = slot_ && devices[slot_ - 1].connected;
            const bool current_active = current_ok && devices[slot_ - 1].active;
            if (!current_ok) {
                // External controllers win over Handheld when choosing a new owner.
                for (unsigned slot : {2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 1u}) {
                    if (devices[slot - 1].connected) { next = slot; break; }
                }
            } else {
                next = slot_;
                // Freshly plugged/paired external controller takes over from Handheld immediately.
                if (slot_ == 1) {
                    for (unsigned slot : {2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u}) {
                        if (devices[slot - 1].connected && !prev_connected_[slot - 1]) {
                            next = slot;
                            break;
                        }
                    }
                }
                // Deliberate input on another connected controller hands ownership while current is idle.
                if (next == slot_ && !current_active) {
                    for (unsigned slot : {2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 1u}) {
                        if (slot != slot_ && devices[slot - 1].connected && devices[slot - 1].active) {
                            next = slot;
                            break;
                        }
                    }
                }
            }
        }
        for (std::size_t i = 0; i < 9; ++i) prev_connected_[i] = devices[i].connected;
        const auto style = next ? devices[next - 1].style : 0u;
        if (next != slot_ || style != style_ || requested != requested_) ++epoch_;
        slot_ = next;
        style_ = style;
        requested_ = requested;
        return slot_;
    }

    unsigned slot() const { return slot_; }
    std::uint64_t epoch() const { return epoch_; }

private:
    unsigned slot_ = 0;
    unsigned requested_ = 0;
    std::uint32_t style_ = 0;
    std::uint64_t epoch_ = 0;
    std::array<bool, 9> prev_connected_{};
};

} // namespace switch_usb_simwheel
