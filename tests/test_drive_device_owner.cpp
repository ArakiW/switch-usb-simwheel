// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#include "switch_usb_simwheel/drive_device_owner.hpp"
#include "switch_usb_simwheel/driving_controls.hpp"
#include "switch_usb_simwheel/menu_drive_release_gate.hpp"
#include "test_framework.hpp"

using namespace switch_usb_simwheel;

int main() {
    std::array<DriveDeviceOwner::Device, 9> devices{};
    DriveDeviceOwner owner;
    EXPECT(owner.update(devices, 0) == 0 && owner.epoch() == 0);

    devices[0] = {true, 2, false};
    EXPECT(owner.update(devices, 0) == 1);
    auto epoch = owner.epoch();

    // Newly connecting an external controller while Handheld is owned takes
    // ownership immediately with an epoch bump so its very first press works.
    devices[1] = {true, 1, false};
    EXPECT(owner.update(devices, 0) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    // While external controller is idle, deliberate input on Handheld switches back.
    devices[0].active = true;
    EXPECT(owner.update(devices, 0) == 1 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    // While Handheld is actively held, external controller cannot steal mid-input.
    devices[1].active = true;
    EXPECT(owner.update(devices, 0) == 1 && owner.epoch() == epoch);

    // Once Handheld is released, active external input takes over cleanly.
    devices[0].active = false;
    EXPECT(owner.update(devices, 0) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();
    devices[1].active = false;

    EXPECT(owner.update(devices, 2) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();
    EXPECT(owner.update(devices, 2) == 2 && owner.epoch() == epoch);
    EXPECT(owner.update(devices, 0) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    devices[1].style = 4;
    EXPECT(owner.update(devices, 0) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    devices[1].connected = false;
    EXPECT(owner.update(devices, 0) == 1 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    // Explicit disconnected owner refuses fallback.
    EXPECT(owner.update(devices, 2) == 0 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();
    EXPECT(owner.update(devices, 2) == 0 && owner.epoch() == epoch);

    devices[1] = {true, 1, false};
    EXPECT(owner.update(devices, 2) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    // Out-of-range requested slot falls back to Auto (0).
    EXPECT(owner.update(devices, 99) == 2 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();
    EXPECT(owner.update(devices, 99) == 2 && owner.epoch() == epoch);

    devices = {};
    EXPECT(owner.update(devices, 0) == 0 && owner.epoch() == epoch + 1);
    epoch = owner.epoch();

    devices[7] = {true, 8, false};
    devices[8] = {true, 16, false};
    EXPECT(owner.update(devices, 0) == 8);
    epoch = owner.epoch();
    EXPECT(owner.update(devices, 9) == 9 && owner.epoch() == epoch + 1);

    // Fresh selection favors external controllers over Handheld.
    devices = {};
    devices[0] = {true, 2, false};
    devices[1] = {true, 1, false};
    DriveDeviceOwner priority;
    EXPECT(priority.update(devices, 0) == 2);

    devices = {};
    devices[0] = {true, 2, false};
    devices[2] = {true, 1, false};
    DriveDeviceOwner priority_p2;
    EXPECT(priority_p2.update(devices, 0) == 3);

    // Menu release gate integration: controls held across menu exit stay blocked until neutral.
    MenuDriveReleaseGate gate;
    DrivingControls mapper;
    DrivingSettings settings;
    constexpr std::uint64_t zr = 1ull << 7, up = 1ull << 0, mask = zr | up;
    auto blocked = gate.filter(true, mask, mask, 0.8f, 0.f, 0.f, 0.9f);
    EXPECT(blocked.buttons == 0 && blocked.left_x == 0.f && blocked.right_y == 0.f);
    blocked = gate.filter(false, mask, mask, 0.8f, 0.f, 0.f, 0.9f);
    DrivingButtons buttons{};
    buttons.zr = (blocked.buttons & zr) != 0;
    buttons.b = (blocked.buttons & up) != 0;
    const auto held = mapper.update(settings, buttons, blocked.left_x, blocked.right_y, true);
    EXPECT(held.drive.throttle == 0.f && held.drive.steer == 0.f && !held.drive.gear_up);

    gate.filter(false, 0, mask, 0.f, 0.f, 0.f, 0.f);
    mapper.update(settings, {}, 0.f, 0.f, true);
    const auto live = gate.filter(false, mask, mask, 0.8f, 0.f, 0.f, 0.9f);
    buttons.zr = (live.buttons & zr) != 0;
    buttons.b = (live.buttons & up) != 0;
    const auto repressed = mapper.update(settings, buttons, live.left_x, live.right_y, true);
    EXPECT(repressed.drive.throttle == 1.f && repressed.drive.steer == 0.8f && repressed.drive.gear_up);

    return test::report();
}
