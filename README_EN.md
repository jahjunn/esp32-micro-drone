<p align="center">
  <a href="README.md">中文</a> / <strong>English</strong>&nbsp; <a href="#quick-start">Try</a> · <a href="#software-architecture">Flow</a> · <a href="#hardware">PCB</a> · <a href="docs/BENCH.md">Bench</a>
</p>

# [![ESP32 Micro Drone · v9 PCB airframe, top view](docs/images/banner.svg)](#hardware)

<p align="center">
  <strong>The PCB doubles as the airframe.</strong> Try touch controls or a gamepad in the offline simulator.<br>
  A non-commercial student project reproducing parts of <a href="#references-and-acknowledgments">CF-Drone</a> with AI-assisted analysis and coding.
</p>

<p align="center">
  <a href="#validation-status"><img alt="18 simulation scenarios passed. Bench tests and first flight pending." src="docs/images/project-status-en.svg" height="24"></a>
  <a href="https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml?query=branch%3Amain"><img alt="Software tests and firmware builds on main" src="https://github.com/jahjunn/esp32-micro-drone/actions/workflows/software.yml/badge.svg?branch=main" height="24"></a>
</p>

## Ground station preview

![Offline simulator with dual sticks, artificial horizon, roll, pitch and heading](docs/images/controller-cockpit.jpg)

**Offline simulation** · The left stick controls throttle and yaw. The right controls pitch and roll. Use touch in portrait or landscape, or connect a gamepad. The readings are simulated. The UI and [ground station guide](controller/README.md) are in Chinese.

<details>
<summary><strong>View connection checks, link diagnostics and fault simulation</strong></summary>

Tap the gear icon for [connection checks](controller/README.md#连接自检) covering the page's security context, Bluetooth API support, current telemetry and any condition blocking an arm request. [Link diagnostics](controller/README.md#通信诊断) show write and telemetry rates, failed writes, sequence gaps and recent activity.

![Connection checks, link diagnostics and simulator controls](docs/images/controller-dialog.jpg)

</details>

## Quick start

Run all commands from the repository root.

### Try the ground station

For offline simulation, all you need is Node.js 24. You can skip the npm install and leave the board disconnected.

```sh
node controller/dev_server.mjs
```

Open [http://localhost:5173](http://localhost:5173) on your computer. The page starts in offline simulation mode. Tap the gear icon in the upper right to simulate low voltage or excessive tilt. The [link exercises](controller/README.md#离线通信演练) let you interrupt commands, pause telemetry or drop three telemetry frames.

**Try a gap and a timeout**

Leave the simulator disarmed. On a fresh page, open the gear menu and find the link exercises (通信演练).

1. Select **丢 3 帧遥测** to drop three frames. The sequence gap count rises from 0 to **3** and telemetry continues.
2. Select **中断遥测** to pause telemetry. The receive rate drops to **0 Hz** and a timeout appears. The simulator resumes sending after 1.5 seconds.

<p align="center">
  <img width="390" src="docs/images/demo-gap.png" alt="Offline exercise with a three-frame sequence gap and ongoing telemetry">
  <img width="390" src="docs/images/demo-timeout.png" alt="Telemetry timed out at 0 Hz while the simulator continues to send commands">
</p>

The simulator shows 50 Hz here. On the board, telemetry targets 20 Hz. Sequence gaps can include frames rejected by the checksum, so the count alone cannot measure radio packet loss.

On a phone, open the LAN address printed by the server to try the interface and simulator over HTTP. For a live BLE connection, follow the [ground station guide](controller/README.md). The BLE control characteristic currently accepts commands without operator authentication. Use it only in a controlled test environment.

### Run software tests

The host tests require Node.js 24, GCC and G++. They run without a development board.

```sh
node firmware/test/verify.mjs
npm --prefix controller ci
npm --prefix controller test
npm --prefix controller run build
```

The first command runs the C unit tests, 18 synthetic closed-loop scenarios, simulated driver tests for both IMU orientations and bidirectional protocol replay with the ground station. Append `--debug` to repeat the checks with compiler optimizations disabled.

### Build the firmware

Use PlatformIO Core 6.2.0 to build both firmware images.

```sh
pio run -d firmware -e esp32-s3-devkitc-1 -e esp32-s3-devkitc-1-n8
```

Omitting `-e` selects N16R8 by default. For an N8 board, select the environment ending in `-n8`. See the [board configuration table](docs/BENCH.md).

## Validation status

| Verified in software | Pending on hardware |
| --- | --- |
| Host-side flight controller tests, synthetic closed-loop simulations, BLE protocol replay and firmware builds for both ESP32-S3 configurations | BLE tests on a physical phone and board, propeller-free bench tests, tuning on the assembled aircraft and first flight |

<details>
<summary><strong>Project milestones · P0–P9</strong></summary>

## Project milestones

| Phase | Status |
| --- | --- |
| P0 · Component selection | Parts list complete. |
| P1 · Hardware | The v9 schematic, PCB design and matching BOM are available. Board footprint and physical assembly checks are pending. |
| P2 · Development environment | PlatformIO configuration, board settings and project structure are in place. |
| P3 · Drivers and communications | Both sensor drivers, motor output, battery sensing, WS2812 status and calibration indicators, BLE server and protocol compile together. |
| P4 · Algorithms and tests | Cascaded PID, host tests and firmware builds pass. See the [test coverage notes](docs/ERRATA.md). |
| P5 · Dual-core scheduling | The 400 Hz timer-driven control task and 20 Hz monitoring task build into `firmware.bin`. On-board testing is pending. |
| P6 · Ground station and tuning | Node.js tests and browser checks with simulated BLE pass. Hardware integration and tuning are pending. |
| P7–P8 · Flight and extensions | No flight data yet. Heading fusion remains pending. |
| P9 · Publication | Bilingual documentation and CI are available. Manufacturing files, hardware test records and licensing review remain pending. |

See the [work plan](docs/WORKPLAN.md) and [review log](docs/ERRATA.md).

</details>

## Capabilities

Our goals for this iteration are attitude stabilization, manual flight and brief hovering with some drift.

| Feature | Current status |
| --- | --- |
| Attitude stabilization | Implemented and tested on the host. Bench and flight tests are pending. |
| Magnetic heading hold | The magnetometer driver compiles but is not used by the control loop. Sensor fusion is pending, so yaw control currently tracks angular rate. |
| Manual control over BLE | The link targets 50 Hz. Range and latency measurements are pending. |
| Brief hovering | Awaiting flight tests. Some drift is expected. |
| Altitude hold, position hold and fixed-distance moves | Proposed for P8. |
| Wind compensation and autonomous routes | Unsupported. |

## Software architecture

The ground station sends commands over BLE and receives telemetry through GATT notifications. Offline, a local simulator handles commands. The rates below are design targets. Actual timing still needs to be measured on the board.

![13-byte commands at 50 Hz and 19-byte telemetry at 20 Hz. The 400 Hz controller drives four 8520 motors via 20 kHz, 10-bit PWM.](docs/images/control-path.svg)

<details>
<summary><strong>Full data flow · BLE, dual-core control and motor output</strong></summary>

```mermaid
flowchart TB
    GS["Ground station<br/>Touch sticks or gamepad"]
    subgraph FC["Dual-core ESP32-S3 flight controller"]
        BLE["BLE GATT service"]
        IMU["MPU6050 sampling<br/>and axis mapping"] --> AHRS["Low-pass filters<br/>and Mahony AHRS"]
        AHRS --> CTRL["Core 1 · 400 Hz loop<br/>Safety state machine<br/>and cascaded PID"]
        VBAT["Battery voltage"] --> CTRL
        BLE -->|Latest command and age| CTRL
        CTRL -->|Closed-loop flight| MIX["Quad-X mixer<br/>and idle mapping"]
        MIX --> PWM["Four LEDC PWM outputs"]
        CTRL -->|Ground idle or stop| PWM
        CTRL -.->|Telemetry snapshot| MON["Core 0<br/>Telemetry and loop monitor"]
        MON -.->|Pack telemetry| BLE
        MON -->|Stop on loop stall| PWM
    end
    GS -->|13-byte control frame| BLE
    BLE -.->|19-byte telemetry frame| GS
    PWM --> MOS["Four MOSFET drivers"] --> MOT["Four 8520 motors"]
    style FC fill:transparent,stroke:#6a93a7,stroke-width:1.5px
    classDef radio fill:#10374b,stroke:#599fb6,color:#edfaff
    classDef control fill:#085652,stroke:#52c4b7,color:#f2fffc
    classDef power fill:#ffdc9f,stroke:#ba8533,color:#38250c
    class GS,BLE,MON radio
    class IMU,AHRS,VBAT,CTRL,MIX control
    class PWM,MOS,MOT power
```

Dashed arrows trace the telemetry path. Motor percentages report commanded output. Actual RPM requires a separate measurement. See the [BLE adapter](controller/src/ble_adapter.ts), [FreeRTOS tasks](firmware/src/main.cpp) and [flight controller](firmware/src/flight/controller.h).

</details>

<details>
<summary><strong>Control rates, protocol and filtering</strong></summary>

- **Runtime** — Arduino and ESP-IDF with FreeRTOS on both ESP32-S3 cores.
  - Core 1 runs the 400 Hz control loop from IMU sampling through PWM output.
  - Core 0 handles telemetry at a target rate of 20 Hz, monitors the control loop and updates the status LED. The ground station targets 50 Hz for control frames. A `portMUX` protects the latest data shared between cores.
- **Protocol** — Little-endian frames with CRC-8. Control frames start with `0xAA 0x55` and telemetry frames with `0x55 0xAA`.
- **Control** — Second-order Butterworth filters use 80 Hz for the gyroscope and 40 Hz for the accelerometer. A quaternion-based Mahony estimator feeds cascaded PID control. The Quad-X mixer scales corrections to manage saturation while preserving mean output.
- **Outputs** — Four LEDC PWM channels at 20 kHz with 10-bit resolution.

</details>

**Protection** · The controller responds to command loss beyond 500 ms and excessive tilt. It warns when filtered voltage drops below 3.5 V and latches a level-attitude target and throttle limit below 3.3 V. Descent rate remains uncontrolled without altitude feedback. The ground station emergency stop depends on BLE. GPIO10 is a reserved net. The BOM lists no switch and the firmware does not read this pin.

## Hardware

[EasyEDA Pro project](hardware/current/ProPrj_飞控_2026-12-13.epro2) · [Board BOM (XLSX)](hardware/current/BOM_Board1_Schematic1_2026-12-13.xlsx) · [Hardware index and revision notes](hardware/README.md)

[![Center of the v9 PCB, with U32, P1 and P2 on top and projected locations of U1, J1 and C1 underneath](docs/images/pcb-map.svg)](docs/EDA_PCB_GUIDE.md)

**Top view, nose up.** Teal marks the controller and sensor headers. P2 is reserved for a magnetometer. Amber shows the underside components projected into the same view. See the [assembly coordinates](docs/EDA_PCB_GUIDE.md).

**Motor map** · Top view, nose up. Arrows in the banner show the intended rotation. Check the actual wiring and rotation with the propellers removed.

| Position | Left | Right |
| --- | --- | --- |
| Front | M4 · GPIO4 · CW | M1 · GPIO1 · CCW |
| Rear | M3 · GPIO6 · CCW | M2 · GPIO2 · CW |

The default GY-521 orientation places +X to the right and +Y forward. For older assemblies with +X forward, set `MPU6050_MOUNT_CW_DEG` to `0`. Check the wiring and board variant against the [December 13 design notes](docs/HARDWARE_PIN_AND_FIRMWARE_CHANGES.md) and [bench checklist](docs/BENCH.md).

| Component | Specification |
| --- | --- |
| Controller | ESP32-S3 DevKitC-1, N8 at U32 in the current design. A separate firmware build is available for N16R8. |
| IMU | MPU6050 on a GY-521 module, I²C |
| Magnetometer | P2 reserved for a magnetometer. The driver targets the QMC5883P at `0x2C` |
| Motors | Four 8520 brushed coreless motors, 1S |
| Motor drivers | Four AO3400A N-channel MOSFETs and four SS34 flyback diodes |
| Battery | 1S, 3.7 V, 600 mAh, rated at least 25C |
| Power | MT3608 boosts the 1S supply to 5 V for U32 and P1. P2 uses 3.3 V. A voltage divider feeds VBAT to the ADC. |
| Airframe | Custom v9 PCB with 118.8 mm diagonal motor spacing and 8.7 mm motor holes |
| Control link | ESP32-S3 BLE GATT with a requested 7.5–15 ms connection interval. The ground station supports Web Bluetooth, the Gamepad API and Capacitor. |

The [board BOM](docs/LCSC_BOM.md) lists five SS34 diodes, one for the boost converter and four for the motors. The [earlier estimate](docs/BOM.md) of about CNY 78 used an N16R8 board. The N8 build has yet to be priced.

## Test safety

- **Remove all propellers for ground tests.**
- Use a tether or a single-axis test rig for initial flight tests.
- The controller starts disarmed. Keep throttle low after arming.
- Test the failsafe before each flight.
- Keep everyone clear of the propeller discs.

## Repository layout

| Task | Start here |
| --- | --- |
| Trace a stick input to the motors | [Input mapping](controller/src/flight_logic.ts) → [Control frame](firmware/src/comm/protocol.h) → [Control task](firmware/src/main.cpp) → [Mixer](firmware/src/flight/mixer.h) |
| Compare the PCB, BOM and firmware pins | [Schematic nets](docs/EDA_SCHEMATIC_GUIDE.md) · [Automated checks](hardware/README.md#软硬件接口自动检查) |
| Share a reproducible serial issue | [Sample log](firmware/test/fixtures/bench-startup.txt) · [Log analysis](docs/BENCH.md#串口日志联调) · [Bench record template](docs/BENCH_RECORD.md) |

<details>
<summary><strong>Browse the source and documentation</strong></summary>

| Path | Contents |
| --- | --- |
| [docs/](docs/) | [Architecture](docs/ARCHITECTURE.md), [work plan](docs/WORKPLAN.md), [parts list](docs/BOM.md), [errata](docs/ERRATA.md) and review records |
| [hardware/](hardware/) | The [current design](hardware/current/) includes the schematic, PCB and matching BOM. [Archived files](hardware/archive/) include the earlier project and a legacy parts list. The v9 DXF and generation script live in the hardware directory. |
| [firmware/platformio.ini](firmware/platformio.ini) | N8 and N16R8 environments and partitions, pinned to `espressif32@6.9.0` |
| [firmware/src/config.h](firmware/src/config.h) | Pin assignments, PWM settings, 400 kHz I²C and sampling intervals |
| [firmware/src/main.cpp](firmware/src/main.cpp) | FreeRTOS task setup and scheduling |
| [drivers/](firmware/src/drivers/) | IMU, magnetometer, motors, battery voltage and status LED |
| [flight/](firmware/src/flight/) | Filters, attitude estimation, PID, mixer and safety logic |
| [comm/](firmware/src/comm/) | BLE GATT server and binary protocol |
| [firmware/test/](firmware/test/) | Host tests and closed-loop scenarios |
| [controller/](controller/) | Touch controls, Mode 2 sticks, separate throttle, gamepad support, BLE and offline simulation |

</details>

## Wokwi simulation

The [standalone Wokwi demo](https://wokwi.com/projects/483199611888096257) uses GPIO3 for the M3 LED. The current PCB and firmware use GPIO6. The demo reads the IMU over I²C, estimates attitude with a complementary filter and uses LEDs to display the mixer outputs. See the [simulation guide](docs/WOKWI_SIMULATION.md).

Run the [software tests](#run-software-tests) to check the current Mahony estimator, cascaded PID, BLE protocol and shutdown logic. For analog power and MOSFET switching analysis, use NGspice or LTspice.

## References and acknowledgments

We thank the authors and contributors of [CF-Drone](https://github.com/songge8/CF-Drone) for sharing their source code. It helped us understand how a quadcopter mixer handles motor outputs that reach their upper or lower limits.

When developing the [firmware's mixer desaturation function](firmware/src/flight/mixer.h#L41), we supplied the relevant CF-Drone source code to an AI tool for analysis and rewriting, then adapted the result to our mixer. The [offline ground station simulator](controller/src/flight_logic.ts#L303) follows our firmware's mixing logic so we can compare the two implementations on a computer.

See the [CF-Drone license](https://github.com/songge8/CF-Drone/blob/83ebe613ae0f893162de7545257fb6330693d8c0/LICENSE) for the upstream project's terms.

[Back to top](#top) · [简体中文](README.md)
