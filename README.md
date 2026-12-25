# switch-usb-simwheel

[中文文档 (README_CN.md)](README_CN.md) · [Architecture Deep-Dive](docs/ARCHITECTURE.md)

A **header-only, zero-dependency C++17 library** for Nintendo Switch homebrew racing games and simulators that bypasses Horizon OS's `Npad` limitations by talking directly to external **USB sim-racing wheels, pedal sets, and analog-trigger gamepads** over Switch's native **`usb:hs`** service — with **no hardware adapter dongle** and **no `sys-con` sysmodule required**.

---

## Why This Exists

On Nintendo Switch (Horizon OS):

1. **Standard `Npad` controllers (Joy-Con / Pro Controller) have digital-only ZL/ZR triggers** (`0` or `1`) — making trail-braking and progressive throttle impossible unless mapped to an analog stick or GameCube adapter (`NpadGc`).
2. **Sysmodules like `sys-con`** inject external USB controllers back into virtual Pro Controller (`Npad`) slots, inheriting the same digital trigger limitation.
3. **Horizon OS has no DirectInput or Force Feedback wheel API**, so commercial Switch ports rarely parse raw USB HID racing wheel descriptors directly.

`switch-usb-simwheel` solves the input pipeline **inside your game/homebrew process** via `libnx`'s `usb:hs` host service, parsing raw USB HID Report Descriptors (including **USB HID Usage Page `0x02` Simulation Controls**: Steering, Accelerator, Brake, Clutch) and standard controller protocols with **zero main-thread blocking** and **safe coexistence** with native Switch controllers and HOS overlays.

---

## Feature Matrix & Honest Scope

| Capability | Status | Notes |
|---|---|---|
| Direct `usb:hs` non-blocking async IN DMA (double-buffered 4 KiB-aligned URBs) | **Implemented** | 0 ns main-thread wait, up to 1 ms polling freshness |
| Event-driven hot-plug (`usbHsCreateInterfaceAvailableEvent`) | **Implemented** | 0 HIPC queries on idle frames; rejected-interface blacklist |
| USB HID Report Descriptor parser (`Usage Page 0x01` + `0x02` Simulation Controls) | **Implemented & Tested** | `Steering (0xC8)`, `Accelerator (0xC4)`, `Brake (0xC5)`, `Clutch (0xC6)`, separate `Z/Rz` pedals, multi-Report-ID scoring, up to 4096 B descriptors |
| Active-low sim pedal auto-polarity detection | **Implemented & Tested** | Auto-tares inverted pedals resting at `logical_max` on plug-in |
| XInput 360 (wired & wireless), Xbox One/Series GIP, DS4, DualSense, GameCube USB Adapter | **Implemented & Tested** | True linear analog triggers + physical Switch button layout |
| Safe `Npad` + `NpadGc` analog trigger setup & multi-device ownership arbiter | **Implemented & Tested** | `configure_switch_npad_styles`, `DriveDeviceOwner`, `StickActivityLatch` |
| Menu-to-driving neutral release gate (`MenuDriveReleaseGate`) | **Implemented & Tested** | Prevents held throttle/brake/steer across menu exit |
| Staged calibration wizard + strict atomic INI persistence | **Implemented & Tested** | 4-language UI rows (EN / 简体中文 / 繁體中文 / 日本語), rollback backup on save |
| Non-blocking Interrupt OUT DMA queue (`send_raw_out_packet`) | **Implemented** | Used for Xbox GIP & GC init; ready for vendor handshakes & FFB |
| Vendor mode-switch handshakes (Logitech G29/G920 900°, Thrustmaster, MOZA, Fanatec) | **Roadmap / PRs Welcome** | Standard HID wheels work out of the box; vendor-locked wheels that boot in legacy/PS mode need vendor init packets |
| True physics-driven Force Feedback (USB HID PID / vendor FFB motor output) | **Roadmap / PRs Welcome** | Async OUT pipe is in place; PID / Logitech FFB effect encoding is next |

---

## Architecture Overview

```
USB Wheel / Pedals / Gamepad (Dock USB-A or USB-C OTG)
          │
          ▼  (raw USB packets, 4 KiB-aligned double-buffered async IN URBs)
┌──────────────────────────────────┐      ┌────────────────────────────────┐
│   SwitchUsbGamepad (usb:hs)      │      │ SwitchDriveDeviceMux (Npad/GC) │
│  - VID 0x057E coexistence guard  │      │ - NpadStandard | NpadGc        │
│  - AppletFocusState overlay gate │      │ - Single-owner slot arbiter    │
└─────────────────┬────────────────┘      └───────────────┬────────────────┘
                  │                                       │
                  ▼                                       ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  usb_gamepad_parser.hpp  (Portable C++17, host-testable without libnx)   │
│  - HID Report Descriptor parser (Page 0x02 Simulation Controls + 0x01)   │
│  - XInput 360 / Wireless / Xbox GIP / DS4 / DualSense / GC Adapter       │
└────────────────────────────────────┬─────────────────────────────────────┘
                                     │
                                     ▼
┌──────────────────────────────────────────────────────────────────────────┐
│  ExternalDriveState + MenuDriveReleaseGate + ExternalDriveWizard/Store   │
│  - Neutral-rearm release barrier on device/epoch/menu transitions        │
│  - Staged wheel & pedal calibration + transactional .ini save/rollback   │
└──────────────────────────────────────────────────────────────────────────┘
```

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for full details on DMA alignment, `usb:hs` class filtering on HOS 7.0+, HID logical min/max resolution, and coexistence with `sys-con`.

---

## Repository Layout

- `include/switch_usb_simwheel/`
  - `simwheel.hpp` — Umbrella header (automatically pulls Switch-only `libnx` headers when `__SWITCH__` is defined)
  - `usb_gamepad_parser.hpp` — Portable USB HID Report Descriptor & controller report parser
  - `switch_usb_gamepad.hpp` — Non-blocking `libnx` `usb:hs` driver
  - `drive_device_owner.hpp` — Single-owner multi-slot arbitration with epoch tracking
  - `switch_drive_device.hpp` — Safe `Npad` + `NpadGc` style setup & mux (`libnx`)
  - `menu_drive_release_gate.hpp` — Independent per-channel neutral-rearm gate
  - `driving_controls.hpp` — Clean driving control mapper honoring linear triggers/pedals/clutch
  - `external_drive_profile.hpp` — Strict INI serializer/parser, runtime `ExternalDriveState`, staged `ExternalDriveCalibration`
  - `external_drive_store.hpp` — Atomic write-verify-rotate-rename INI persistence
  - `external_drive_wizard.hpp` — Menu-driven calibration wizard (EN / 简体中文 / 繁體中文 / 日本語)
- `examples/switch_telemetry_demo/` — Minimal buildable Switch NRO displaying live wheel/pedal/gamepad telemetry
- `tests/` — Host C++17 CTest suite covering all parsers, descriptors, arbitration, calibration, and atomic persistence

---

## Quick Start

### 1. CMake Integration

```cmake
add_subdirectory(switch-usb-simwheel)
target_link_libraries(your_target PRIVATE switch_usb_simwheel::switch_usb_simwheel)
```

### 2. Switch Runtime Usage

```cpp
#include "switch_usb_simwheel/simwheel.hpp"

using namespace switch_usb_simwheel;

configure_switch_npad_styles(8);
SwitchUsbGamepad usb;
usb.init();

while (appletMainLoop()) {
    usb.poll(); // Non-blocking: 0 HIPC on idle frames, async DMA IN when connected
    if (usb.connected()) {
        const auto& st = usb.state();
        float steer    = float(st.lx) / 32767.f; // [-1, +1]
        float throttle = st.analog_throttle;     // [0, 1] linear
        float brake    = st.analog_brake;        // [0, 1] linear
        float clutch   = st.analog_clutch;       // [0, 1] linear (if present)
    }
}
usb.shutdown();
```

### 3. NPDM Service Permissions (for NSP packaging)

When packaging your Switch title as an NSP, include `"usb:hs"` in `service_access` (see `examples/switch_telemetry_demo/npdm_usbhs_snippet.json`). When running as an NRO via hbmenu on modern Atmosphere, `usb:hs` is inherited if permitted by the host title.

---

## Building & Running Tests

### Host Unit Tests (Linux / Windows / macOS)

```bash
cmake -B build -DSWITCH_USB_SIMWHEEL_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

### Switch Telemetry Demo (devkitPro / devkitA64 + libnx)

```bash
make -C examples/switch_telemetry_demo
```

---

## Contributing

Contributions are welcome — especially real-hardware USB descriptors, vendor mode-switch handshake packets (Logitech G25/G27/G29/G920/G923, Thrustmaster T150/T300/T248, MOZA, Fanatec, Simagic), and USB HID PID Force Feedback implementations over `send_raw_out_packet()`.

## License

[MIT](LICENSE) © 2026 ArakiW
