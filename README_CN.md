# switch-usb-simwheel

[English README](README.md) · [技术架构说明 (ARCHITECTURE.md)](docs/ARCHITECTURE.md)

一个面向 Nintendo Switch 自制赛车游戏与模拟器的 **纯 C++17 零外部依赖 Header-Only 开源库**。  
通过在游戏进程内直接调用 Switch 原生 **`usb:hs`** 服务读取外接 **USB 模拟器方向盘、线性踏板与外置手柄**，**无需任何硬件转接器（如 Ras1ution / GIMX）**，也**无需安装 `sys-con` 系统模块**，直接突破 Horizon OS 原生 `Npad` 协议的限制。

---

## 为什么需要这个方案？

在 Nintendo Switch 原生系统（Horizon OS）上做严肃赛车或模拟器移植，有三个硬限制：

1. **原装手柄与 `Npad` 协议没有线性扳机**：Joy-Con 和 Pro 手柄的 ZL / ZR 只是 0/1 开关，无法循迹刹车或半油门出弯（商业作品里仅有极少数通过 GameCube 适配器 `NpadGc` 曲线救国）。
2. **`sys-con` 等大气层系统模块的固有限制**：虽然 `sys-con` 也能读外接 USB 设备，但它最终必须把输入伪装成虚拟 Pro 手柄（`Npad`）喂给游戏，依然卡死在没有线性扳机和无独立离合轴的协议上限里。
3. **Horizon OS 没有 DirectInput / USB HID 方向盘驱动栈**：标准系统层不解析 `Usage Page 0x02 (Simulation Controls)` 的方向盘转向、油门、刹车、离合器轴。

本库在**游戏/自制程序进程内部**直连 `libnx` 的 `usb:hs` 服务，完整解析标准 USB HID Report Descriptor 与主流手柄协议，并以**双缓冲异步 DMA 零阻塞**方式向 60 FPS 渲染/物理主循环提供高精度转向与线性三踏板数据。

---

## 功能清单与现状说明（客观边界）

| 功能模块 | 当前状态 | 说明 |
|---|---|---|
| `usb:hs` 4 KiB 对齐双缓冲异步 Interrupt IN DMA | **已实现** | 主线程零阻塞等待，支持 1 ms 级输入刷新 |
| 内核事件驱动热插拔（`usbHsCreateInterfaceAvailableEvent`） | **已实现** | 空闲帧 0 次 HIPC 查询；非手柄设备按拓扑黑名单过滤 |
| 通用 USB HID Report Descriptor 解析（含 `Usage Page 0x02` 模拟控制） | **已实现并单测通过** | 支持 `Steering (0xC8)`、`Accelerator (0xC4)`、`Brake (0xC5)`、`Clutch (0xC6)`、独立 `Z/Rz` 踏板、多 Report ID 独立评分，支持最高 4096 字节大描述符（兼容带长 PID/FFB 段的盘） |
| 反转踏板（Active-Low）自动极性归零 | **已实现并单测通过** | 接入时静止在 `logical_max` 的模拟踏板自动识别极性并归零 |
| XInput 360（有线/无线）、Xbox One/Series GIP、DS4、DualSense、GC 适配器 | **已实现并单测通过** | 真线性油门/刹车扳机 + 任天堂物理键位布局对齐 |
| 安全 `NpadGc` 初始化与多设备单所有权热切换仲裁 | **已实现并单测通过** | `configure_switch_npad_styles`、`DriveDeviceOwner`、`StickActivityLatch`（防摇杆漂移误抢占） |
| 菜单退出/切设备防误触归零门控（`MenuDriveReleaseGate`） | **已实现并单测通过** | 退出暂停菜单或热切换设备时，按住的油门/刹车/转向需松回中立才生效 |
| 交互式方向盘/踏板校准向导 + 原子事务 INI 持久化 | **已实现并单测通过** | 支持 4 语种（EN / 简体中文 / 繁體中文 / 日本語），写盘前二次校验并保留 `.previous` 回滚备份 |
| 非阻塞 Interrupt OUT 异步发包队列（`send_raw_out_packet`） | **已实现** | 已用于 Xbox GIP / GC 初始化握手，预留给厂商握手与力反馈 |
| 厂商专属模式切换握手（如罗技 G29/G920 切 900° 原生模式、图马思特、MOZA、Fanatec） | **路线图 / 欢迎 PR** | 上电即暴露标准 HID 的盘可直接读；需厂商私有指令切模式的盘后续补充握手包 |
| 物理引擎直出真力反馈（USB HID PID / 厂商 FFB 报文） | **路线图 / 欢迎 PR** | 异步 Interrupt OUT DMA 管道已就绪，待接入 PID / 罗技 FFB 效果编码 |

---

## 目录结构

- `include/switch_usb_simwheel/`
  - `simwheel.hpp` — 统一入口头文件（在 Switch 环境下自动包含 `libnx` 驱动头）
  - `usb_gamepad_parser.hpp` — 零依赖跨平台 USB HID 描述符与手柄/方向盘报文解析器
  - `switch_usb_gamepad.hpp` — Switch 原生 `usb:hs` 非阻塞驱动（含 `VID 0x057E` 原装手柄共存保护与 `AppletFocusState` 系统菜单焦点门控）
  - `drive_device_owner.hpp` — 单所有权多槽位控制器仲裁器（带 `epoch` 变更代数）
  - `switch_drive_device.hpp` — 安全 `Npad + NpadGc` 初始化与多路复用器（`libnx`）
  - `menu_drive_release_gate.hpp` — 菜单切换与跨设备归零门控
  - `driving_controls.hpp` — 通用驾驶控制映射器（严格保护线性扳机/踏板不被数字按键拉满）
  - `external_drive_profile.hpp` — 严格 INI 序列化/反序列化、`ExternalDriveState` 运行时映射与 `ExternalDriveCalibration` 分步校准
  - `external_drive_store.hpp` — 原子落盘（写 `.new` → 回读校验哈希 → 轮转 `.previous`/`.rejected` → 原子重命名与失败回滚）
  - `external_drive_wizard.hpp` — 多语言分步校准向导（支持按键/线性扳机、共用踏板轴、独立双踏板轴）
- `examples/switch_telemetry_demo/` — 可直接用 devkitA64 编译的 Switch NRO 实时遥测演示程序与 NPDM 权限片段
- `tests/` — 完整宿主机 C++17 CTest 单元测试套件

---

## 快速接入

### 1. CMake 引入

```cmake
add_subdirectory(switch-usb-simwheel)
target_link_libraries(your_target PRIVATE switch_usb_simwheel::switch_usb_simwheel)
```

### 2. Switch 端最小调用示例

```cpp
#include "switch_usb_simwheel/simwheel.hpp"

using namespace switch_usb_simwheel;

configure_switch_npad_styles(8);
SwitchUsbGamepad usb;
usb.init();

while (appletMainLoop()) {
    usb.poll(); // 非阻塞：空闲 0 HIPC，已连接时异步收包
    if (usb.connected()) {
        const auto& st = usb.state();
        float steer    = float(st.lx) / 32767.f; // [-1, +1]
        float throttle = st.analog_throttle;     // [0, 1] 线性油门
        float brake    = st.analog_brake;        // [0, 1] 线性刹车
        float clutch   = st.analog_clutch;       // [0, 1] 线性离合
    }
}
usb.shutdown();
```

### 3. NSP 打包权限说明（NPDM）

若打包为独立 NSP，需要在 NPDM JSON 的 `service_access` 中声明 `"usb:hs"`（参考 [examples/switch_telemetry_demo/npdm_usbhs_snippet.json](examples/switch_telemetry_demo/npdm_usbhs_snippet.json)）。以 NRO 形式在 hbmenu 启动时，现代 Atmosphère 会在宿主标题允许的情况下自动继承 `usb:hs`。

---

## 编译与测试

### 宿主机单元测试（Windows / Linux / macOS）

```bash
cmake -B build -DSWITCH_USB_SIMWHEEL_BUILD_TESTS=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

### Switch 遥测演示 NRO（devkitPro / devkitA64 + libnx）

```bash
make -C examples/switch_telemetry_demo
```

---

## 欢迎贡献

非常欢迎社区提交真机抓包的 USB HID 描述符、各品牌方向盘（罗技 G25/G27/G29/G920/G923、图马思特 T150/T300/T248、MOZA、Fanatec、速魔等）的原生模式初始化握手报文，以及基于 `send_raw_out_packet()` 的 USB HID PID / 厂商力反馈实现 PR。

## 开源协议

[MIT License](LICENSE) © 2026 ArakiW
