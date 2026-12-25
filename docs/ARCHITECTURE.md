# Architecture & Design Notes

This document explains how `switch-usb-simwheel` reads external USB sim-racing wheels, linear pedals, and analog-trigger controllers directly on Nintendo Switch (Horizon OS) without blocking a 60 FPS main loop or breaking native Switch controllers.

---

## 1. Why Bypass `Npad` via `usb:hs`?

Horizon OS exposes standard game controllers through the `hid` (`Npad`) service. While `Npad` handles Joy-Con, Pro Controller, and official GameCube USB Adapters (`NpadGc`), it has hard architectural constraints for racing titles:

- **Pro Controller / Joy-Con triggers are digital (`HidNpadButton_ZL` / `ZR`)**: There is no analog trigger field in standard `Npad` styles other than `NpadGc`.
- **Sysmodules (`sys-con`, `MissionControl`) emulate standard `Npad` slots**: Any wheel or gamepad translated through a virtual Pro Controller loses independent analog throttle, brake, and clutch channels unless shoehorned onto the right thumbstick.
- **No HID Simulation Controls or FFB pipeline**: Horizon OS ignores USB HID `Usage Page 0x02` (Simulation Controls) and exposes no Force Feedback API to games.

By talking directly to **`usb:hs`** (`libnx`'s `usbhs.h`) inside the application process:

1. No system module installation or external hardware dongle is required.
2. The game receives the raw USB HID Report Descriptor and full-precision steering, accelerator, brake, and clutch axes.
3. The same Interrupt OUT pipe can transmit vendor startup handshakes and, in future work, physics-driven Force Feedback packets directly from the game's simulation thread.

---

## 2. Key Engineering Details in `SwitchUsbGamepad`

### 2.1 Zero-HIPC Idle Frames & Event-Driven Hot-Plug
Horizon OS 7.0+ rejects `usbHsQueryAvailableInterfaces()` filters with `Flags == 0`. On initialization, `SwitchUsbGamepad::init()` subscribes to two explicit kernel events via `usbHsCreateInterfaceAvailableEvent`:
- `USB_CLASS_VENDOR_SPEC (0xFF)` — Xbox 360 wired/wireless XInput and Xbox One/Series GIP
- `USB_CLASS_HID (0x03)` — DualShock 4, DualSense, GameCube USB Adapter, and Generic USB HID wheels/gamepads

During normal 60 FPS driving when no USB device is attached, `poll()` performs **non-blocking zero-timeout `eventWait(..., 0)` checks only** — zero HIPC interface scans until a USB topology change actually occurs. Non-gamepad HID devices (keyboards, mice, USB audio dongles) are placed in a per-topology `rejected_ids_` blacklist cleared only when `usbHsGetInterfaceStateChangeEvent()` fires.

### 2.2 Coexistence with Nintendo Controllers & `sys-con`
- `classify_usb_gamepad_interface()` explicitly skips `VID 0x057E` (Nintendo) except for the GameCube USB Adapter (`PID 0x0337`), so native Pro Controllers / Joy-Con Charging Grips remain owned by Horizon OS `hid`.
- If `sys-con` or another sysmodule already acquired an external controller interface, `usbHsAcquireUsbIf()` fails gracefully and the interface ID is blacklisted for that topology epoch so `SwitchUsbGamepad` never fights `sys-con` on subsequent frames.
- `appletGetFocusState() == AppletFocusState_InFocus` gates all exposed inputs so opening the HOME menu or an overlay never leaks raw wheel/button state into gameplay.

### 2.3 Double-Buffered 4 KiB-Aligned Async DMA
Horizon OS `usb:hs` requires DMA buffers aligned to `0x1000` (4 KiB). `SwitchUsbGamepad` allocates two 4 KiB buffers (`rx_buf_`, `tx_buf_`):
- **`rx_buf_`** is split into two 2 KiB slots (`kRxSlots = 2`), keeping two `usbHsEpPostBufferAsync()` URBs in flight simultaneously on the Interrupt IN endpoint. Each frame drains up to 8 completed reports without ever waiting on USB I/O.
- **`tx_buf_`** is guarded by `tx_pending_` and backed by a small FIFO (`out_queue_`), guaranteeing `tx_buf_` is never overwritten while an async OUT transfer is still in flight.

---

## 3. Generic USB HID Report Descriptor Parser

Many PC sim-racing wheels (and FFB bases with large Physical Interface Device descriptor sections) emit multi-hundred-byte HID Report Descriptors with multiple Report IDs and non-trivial `Logical Minimum` / `Logical Maximum` ordering. `parse_hid_report_descriptor()` handles these edge cases cleanly:

1. **4096-byte descriptor fetch**: `SwitchUsbGamepad` requests up to `0x1000` bytes of `USB_DT_REPORT` so trailing pedal/button items after long PID/FFB sections are never truncated.
2. **Application Collection gating**: Only `Generic Desktop (0x01)` Application Collections for `Joystick (0x04)`, `Game Pad (0x05)`, or `Multi-axis Controller (0x08)` are accepted — mice (`0x02`) and keyboards (`0x06`) inside composite devices are excluded.
3. **Two-pass per-Report-ID scoring**: Pass 1 scores every Report ID independently by counting distinct recognized control usages; Pass 2 collects bit offsets strictly for the winning primary Report ID so auxiliary status/vendor reports never corrupt axis fields.
4. **USB HID 1.11 §6.2.2.7 signed/unsigned resolution**: Logical bounds are resolved at `Input` item emission time regardless of whether `Logical Max` precedes `Logical Min`.
5. **Sim-wheel axis priority & active-low pedal auto-detection**:
   - Prefers `Usage Page 0x02` (`0xC8` Steering, `0xC4` Accelerator, `0xC5` Brake, `0xC6` Clutch), falling back cleanly to `X` + `Z/Rz` separate wheel pedals or standard 6-axis gamepad layouts.
   - Tracks `HidPedalPolarityState`: if both throttle and brake pedals rest near `logical_max` (`>= max - 2% span`) on the first report, the parser latches `active_low = true` so inverted sim pedals read `0.0` at rest and `1.0` when fully depressed.

---

## 4. Safety Barriers, Calibration & Persistence

- **`DriveDeviceOwner` + `StickActivityLatch`**: Ensures strictly one input device owns the car at a time, prevents drifted analog sticks from stealing focus, and bumps a monotonic `epoch` on every connect/disconnect/owner change.
- **`MenuDriveReleaseGate` & `ExternalDriveState`**: Any steering deflection, analog pedal, or button held across a menu exit or device `epoch` change is gated independently until that channel returns to neutral.
- **`ExternalDriveCalibration` + `ExternalDriveWizard`**: Captures center, left lock, right lock, pedal rest, full throttle, and full brake into a staged draft (auto-detecting inverted steering and inverted combined/separate pedals) and aborts immediately if the device disconnects or `device_epoch` changes.
- **`save_external_drive_profile()`**: Serializes strict INI (classic C locale, no duplicate keys/sections), writes `<path>.new`, reads it back and verifies the FNV-1a profile hash, rotates any previous valid profile to `<path>.previous` (or corrupt file to `<path>.rejected`), and atomically renames into place with automatic rollback on error.

---

## 5. Roadmap: Vendor Handshakes & True Force Feedback

The transport layer (`SwitchUsbGamepad::send_raw_out_packet`) already provides a non-blocking async Interrupt OUT DMA queue. The remaining pieces for full sim-wheel parity on Horizon OS are:

1. **Vendor native-mode handshakes**:
   - Logitech Driving Force / G27 / G29 / G920 mode-switch & 900° range packets (`VID 0x046D`)
   - Thrustmaster / MOZA / Fanatec / Simagic initialization handshakes
2. **USB HID PID & Vendor FFB encoder**:
   - Periodic / constant force torque updates driven directly from a game's tire self-aligning torque (SAT) at 60–333 Hz over the async Interrupt OUT endpoint, with automatic zero-torque safety stop on pause, focus loss, or disconnect.
