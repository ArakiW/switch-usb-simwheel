// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
//
// Minimal Nintendo Switch (libnx) telemetry demo for switch-usb-simwheel.
// Plug any USB sim-racing wheel (Generic HID / Simulation Controls), XInput/Xbox GIP,
// DualShock 4, DualSense, or GameCube USB Adapter into the Switch Dock or USB-C OTG.

#include "switch_usb_simwheel/simwheel.hpp"

#include <cstdio>
#include <switch.h>

using namespace switch_usb_simwheel;

int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    consoleInit(nullptr);
    const u32 npad_styles = configure_switch_npad_styles(8);

    SwitchDriveDeviceMux npad_mux;
    SwitchUsbGamepad usb_dev;
    const bool usb_ok = usb_dev.init();

    ExternalDriveProfile profile{};
    ExternalDriveState drive_state{};
    DrivingSettings settings{};

    while (appletMainLoop()) {
        PadState pad{};
        npad_mux.update(pad, 0);
        usb_dev.poll();

        const u64 npad_down = padGetButtonsDown(&pad);
        if ((npad_down & HidNpadButton_Plus) || (usb_dev.buttons_down() & pad_bits::Plus)) {
            break;
        }

        ExternalDriveFrame frame{};
        if (usb_dev.connected()) {
            const auto& st = usb_dev.state();
            frame.connected = true;
            frame.device_epoch = 0x100000000ull | usb_dev.epoch();
            frame.axes = {st.lx, st.ly, st.rx, st.ry};
            frame.has_analog_triggers = st.has_analog_triggers;
            frame.analog_throttle = st.analog_throttle;
            frame.analog_brake = st.analog_brake;
            frame.analog_clutch = st.analog_clutch;
            frame.buttons = external_drive_buttons(static_cast<std::uint32_t>(st.buttons & 0xFFFFu));
        } else {
            const auto ls = padGetStickPos(&pad, 0);
            const auto rs = padGetStickPos(&pad, 1);
            const bool is_gc = (padGetStyleSet(&pad) & HidNpadStyleTag_NpadGc) != 0;
            frame.connected = npad_mux.slot() != 0;
            frame.device_epoch = npad_mux.epoch();
            frame.axes = {ls.x, ls.y, rs.x, rs.y};
            frame.has_analog_triggers = is_gc;
            if (is_gc) {
                frame.analog_brake = normalize_analog_trigger(float(padGetGcTriggerPos(&pad, 0)), 32767.f);
                frame.analog_throttle = normalize_analog_trigger(float(padGetGcTriggerPos(&pad, 1)), 32767.f);
            }
            frame.buttons = external_drive_buttons(static_cast<std::uint32_t>(padGetButtons(&pad) & 0xFFFFu));
        }

        const auto out = drive_state.update(profile, frame, settings, true);

        std::printf("\x1b[1;1Hswitch-usb-simwheel telemetry demo (Press + to exit)\n");
        std::printf("----------------------------------------------------------------\n");
        std::printf("Npad styles : 0x%08x  active slot=%u\n", unsigned(npad_styles), npad_mux.slot());
        std::printf("usb:hs init : %s\n", usb_ok ? "OK" : "UNAVAILABLE (check NPDM usb:hs permission)");
        if (usb_dev.connected()) {
            const auto& st = usb_dev.state();
            std::printf("USB device  : VID=0x%04x PID=0x%04x proto=%-18s out_ep=%d\n",
                        unsigned(usb_dev.vid()), unsigned(usb_dev.pid()),
                        usb_gamepad_protocol_name(usb_dev.protocol()),
                        usb_dev.has_out_endpoint() ? 1 : 0);
            std::printf("Raw axes    : LX=%6d LY=%6d RX=%6d RY=%6d\n",
                        int(st.lx), int(st.ly), int(st.rx), int(st.ry));
            std::printf("Linear I/O  : Throttle=%5.2f  Brake=%5.2f  Clutch=%5.2f  Analog=%d\n",
                        double(st.analog_throttle), double(st.analog_brake),
                        double(st.analog_clutch), st.has_analog_triggers ? 1 : 0);
        } else {
            std::printf("USB device  : (none connected - plug USB wheel/pad into dock/OTG)\n");
            std::printf("Raw axes    : LX=%6d LY=%6d RX=%6d RY=%6d                \n",
                        int(frame.axes[0]), int(frame.axes[1]), int(frame.axes[2]), int(frame.axes[3]));
            std::printf("Linear I/O  : Throttle=%5.2f  Brake=%5.2f  Clutch= 0.00  Analog=%d\n",
                        double(frame.analog_throttle), double(frame.analog_brake),
                        frame.has_analog_triggers ? 1 : 0);
        }
        std::printf("Drive frame : Steer=%+6.3f Thr=%5.2f Brk=%5.2f Clu=%5.2f RelReq=%d\n",
                    double(out.controls.drive.steer), double(out.controls.drive.throttle),
                    double(out.controls.drive.brake), double(out.controls.drive.clutch),
                    out.release_required ? 1 : 0);

        consoleUpdate(nullptr);
    }

    usb_dev.shutdown();
    consoleExit(nullptr);
    return 0;
}
