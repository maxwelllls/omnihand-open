# OmniHand 2025 Reverse Engineering and Custom Firmware

**English** | [简体中文](README.zh-CN.md)

## Background

We started this project to integrate an OmniHand dexterous hand into our robot system for force-control experiments and force-feedback teleoperation. We needed to command actuator output directly, read signed feedback, observe joint velocity and communication latency, and configure each axis's mechanical limits and output ceiling. The position-control capabilities of the firmware we were using did not cover these experimental needs.

Starting with hardware inspection, servo identification and bus captures, we mapped MCU signals, servo registers, tactile data and firmware-update behavior. We then developed custom STM32 firmware for the existing controller board, a Python ToolBox and a ROS 2 driver.

This repository shares the implementation and research notes so developers can reproduce, debug and extend the work on **OmniHand 2025 O10 (灵动款)** hardware. Tactile support applies to units equipped with tactile sensors. This is an independent, unofficial project. Device specifications and manufacturer resources are available on the [official product resources page](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand).

## Added Features

### Position and Effort Control for 10 Axes

The custom firmware retains position-control and status-query interfaces while adding a global effort-control mode, signed output feedback and per-axis output limits. These interfaces support experiments with hand-guiding, friction compensation and teleoperation.

The two servo families use different control mechanisms: **7 HLS magnetic-encoder axes use constant-current mode; 3 SCSCL potentiometer axes use motor/PWM mode**. HLS feedback represents current, while SCSCL feedback represents load/PWM. Converting these quantities into physical joint torque requires transmission modeling and calibration.

### Calibration, Limits and Persistent Settings

Each axis supports a center offset, mechanical limits, direction reversal and an Output Max setting. Position mode maps logical positions through the calibrated range; effort mode limits output using the corresponding current or PWM ceiling. Calibration and runtime settings can be saved to MCU Flash and exported or restored through the ToolBox.

The custom firmware starts with actuators disabled and waits for an explicit host enable command. Mode changes clear the target output, allowing communication, feedback and motion to be checked in stages.

### Independently Scheduled Servo Communication

Hardware timers schedule the two servo buses, with DMA and UART idle-line interrupts handling transfers. In V1.0.8, the configured periods are **3 ms for HLS** and **4 ms for SCSCL**.

The host task publishes complete target sets through double buffering, and queries read the latest cached feedback. This reduces waiting between host queries and servo cycles while keeping each set of 10-axis targets consistent. These periods describe bus scheduling; end-to-end response also depends on sampling, actuators and mechanics.

### Tools for Observing and Debugging the Hand

The Python ToolBox combines position control, effort control, calibration, configuration management and OTA updates. The companion Debug Scope displays targets, positions, observed velocities, loads and errors. Raw traffic capture, servo-latency tests and single-servo register tools help diagnose control and communication problems.

### Tactile Data and ROS 2 Integration

On tactile-equipped units, the firmware caches and exposes raw data from **7 sensors: five fingers, the palm and the back of the hand**. Logic-analyzer captures were used to determine record lengths and polling timing; the detailed findings are in the protocol documentation.

The ROS 2 driver connects to `ros2_control` through nonblocking SocketCAN. It supports position and effort control and exposes position, velocity, effort, temperature and fault feedback. The plugin manages 10 active axes; passive joints in the 16-DoF model are expressed through URDF mimic relationships. Kinematic conversions reuse the matching version of the official SDK.

## What We Reverse-Engineered and Implemented

| Area | Work completed | Implementation or documentation |
| --- | --- | --- |
| Controller and servos | Identified the STM32 MCU, project pin assignments, two servo buses and 10-axis ID mapping; handled HLS/SCSCL register byte order and mode differences. | [`omnihand.ioc`](firmware/omnihand.ioc), [`omnihand_controller.c`](firmware/Core/Src/omnihand_controller.c), [hardware interfaces](docs/hardware.md). |
| Host communication | Implemented USB CDC, RS485 and CAN-FD interfaces using manuals, captures and observed behavior; added calibration, effort-control and debugging commands. | ToolBox [`protocol.py`](tools/omnihand-toolbox/protocol.py), [communication protocol](docs/protocol.md). |
| Tactile bus | Decoded I²C captures, identified raw record lengths for all seven channels and recalculated polling periods. | [Protocol](docs/protocol.md) and [validation records](docs/validation.md). |
| Boot and updates | Established the application/bootloader layout and image reception/commit process; implemented a custom bootloader and matching OTA tools. | [`Bootloader/`](firmware/Bootloader/), [flashing and OTA guide](docs/firmware-update.md). |

## Hardware Interfaces and Initial Flashing

### Debug Interface

The controller uses an **STM32G474CET6**. Custom firmware is programmed and debugged over SWD. The three-pin connector at the top of the following board illustration, labeled “烧录口” (programming port), is the SWD interface.

![OmniHand controller interfaces, with the three-pin SWD programming port at the top](docs/assets/omnihand-controller-interfaces.png)

**Using the component-side view shown above, number the pins from right to left: 1, 2, 3.**

| Pin | Position in the illustration | Signal | Target connection |
| --- | --- | --- | --- |
| 1 | Rightmost | **SWDIO** | MCU `PA13`. |
| 2 | Center | **SWCLK** | MCU `PA14`. |
| 3 | Leftmost | **GND** | Target signal ground. |

This three-pin port does not provide power or `VTref`. Power the target normally. If the probe requires `VTref / Vtarget`, connect it separately to a verified target logic-voltage reference; its location and voltage still need to be checked on the actual board. USB, RS485, CAN-FD, servo and tactile mappings are collected in the [hardware and wiring guide](docs/hardware.md).

### Flashing Procedure

1. Secure the hand, stop host controllers and disable the actuators. Save the current version information and calibration settings. Connect the probe using the verified board wiring, and confirm target power and MCU type.
2. Import the firmware project into STM32CubeIDE and build the `Debug` configuration to obtain `Debug/omnihand.elf`. Generate `Debug/omnihand.bin` from the same build if an OTA image is needed. Prebuilt images are also provided under [`artifacts/v1.0.8/`](artifacts/v1.0.8/).
3. Configure J-Link for SWD, or select a compatible probe and SWD in STM32CubeProgrammer. Program and verify the application. **The application starts at `0x08011000`.** ELF/HEX files contain their addresses; when flashing an application BIN, specify this address explicitly.
4. For a first installation, flash the matching bootloader at **`0x08000000`**. An erased OTA status page keeps it in update mode. Complete one application OTA with the matching ToolBox; the commit step initializes normal boot status. For subsequent SWD updates, an already working, matching bootloader with valid boot status allows only the application region to be rewritten.
5. Reset the device and connect the ToolBox. Check the reported version, disabled state and feedback for all 10 axes, then begin with small, output-limited movements on one axis.

**After a full-chip erase, flashing only the current bootloader and application images still leaves the device in OTA mode.** These images do not initialize the OTA status page. Complete the initial OTA described above before checking normal application startup.

The application, bootloader, OTA staging area and configuration area occupy separate fixed regions. Match the programming range to the selected image. See the [flashing and OTA guide](docs/firmware-update.md) for the memory layout, build steps and post-update checks. [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)

## OTA Updates

The matching ToolBox updates the application over **USB CDC virtual serial or RS485**. The device must have a compatible bootloader. An update transfers, verifies and commits the image, then restarts the device.

1. Stop control programs, confirm that the hand is disabled, connect the custom ToolBox over serial and read the current firmware version.
2. Click `OTA` in the `Calibration / Output Max` section and select the target **application `.bin`**. For a local build, use `Debug/omnihand.bin`.
3. Check the selected file. This repository's ToolBox no longer automatically selects historical vendor images. The included application image is `artifacts/v1.0.8/app/omnihand_app.bin`.
4. Maintain power and communication until the tool reports that transfer, verification, commit and restart are complete.
5. Reconnect and check the firmware version, enable state, joint feedback and calibration settings.

If an update fails, keep the logs and query the running version before diagnosing the connection or image according to the failed stage. If the device remains in update mode, follow the recovery procedure for its bootloader. Vendor firmware can be updated using the official ToolBox and matching vendor packages. See [OTA operation and recovery](docs/firmware-update.md) and [official tools and firmware](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand).

## Development Environment

The published firmware baseline is **V1.0.8**, from source commit `5f12bf0`. **This repository includes MCU application, bootloader, ToolBox and ROS 2 driver sources, together with firmware images.** The application was rebuilt from source and is byte-for-byte identical to the historical V1.0.8 BIN. The bootloader builds successfully but has not been tested on hardware for this release. See [building from source](docs/build-and-artifacts.md), [images and checksums](artifacts/README.md) and [source/version provenance](docs/sources.md).

| Component | Environment and entry point |
| --- | --- |
| MCU application | STM32CubeIDE 1.12.x, the matching GNU Arm toolchain and STM32Cube FW_G4 V1.5.2. Import the `omnihand` project under `firmware/`, or run `python scripts/build_firmware.py`. |
| Custom bootloader | Import `omnihand_bootloader` under `firmware/Bootloader/`. It references HAL, CMSIS and USB files in its parent directory; preserve that directory layout. |
| Python ToolBox | Prepared with Python 3.11. The GUI requires Tkinter; serial communication requires `pyserial`. USB-CANFD features additionally require the appropriate ZLG driver and runtime for the adapter. |
| ROS 2 driver | Linux, SocketCAN, `ros2_control`, C++17 and the matching SDK kinematics sources. |

Start the ToolBox from the repository root:

```bash
cd tools/omnihand-toolbox
python -m pip install -r requirements.txt
python omnihand_toolbox.py
```

Run `python omnihand_debug_tool.py` in the same directory to launch the Debug Scope.

The ROS 2 driver uses SDK commit `bcbccf446a79e82728e798e36eaa05c2f6911fae`. The required kinematics sources and license are included under the driver's `Omnihand-2025-SDK/` directory. After loading your ROS 2 environment, build from the repository's `ros2/` directory:

```bash
colcon build --packages-select omnihand_driver_ros2
source install/setup.bash
```

Integrate the example xacro and controller YAML into your robot description, then configure the actual CAN interface, left/right hand and protocol mode. Before adopting a newer SDK, check its kinematics API and directory compatibility. [Official SDK](https://github.com/AgibotTech/agilink_omnihand_sdk)

## Validation Status and Remaining Work

Release preparation included source-provenance checks, offline validation of serial query frames and reanalysis of two tactile captures. In the capture with the back-of-hand sensor, each of the seven channels contains 137 complete transactions, with a median polling period of approximately 73 ms per channel. This measurement describes that specific tactile-equipped sample.

Later experiment records cover small unloaded damping/compensation tests on a left hand with V1.0.11, and update/read-only feedback tests with V1.0.13. Those records document later development and must be used with their corresponding versions. This release retains V1.0.8 as its traceable source baseline.

The application and bootloader were built independently, and the resulting images were checked. The three-pin SWD mapping for the illustrated board is now documented. Remaining work includes board-revision details, voltage-reference and physical measurement records, a full Linux/ROS 2 build, and hardware retesting of bootloader installation, full joint travel, contact behavior and the complete glove-to-hand control loop. Physical joint-torque calibration from current/PWM requires separate experiments. See [validation records and retest procedures](docs/validation.md).

## Documentation

The detailed guides are currently in Chinese. Start with the [documentation index](docs/README.md); protocol details are kept in the guides rather than on this page.

| Document | Contents |
| --- | --- |
| [Source and firmware images](docs/build-and-artifacts.md) | Repository layout, build commands, version mapping and image verification. |
| [Hardware interfaces](docs/hardware.md) | MCU signals, SWD wiring, external communication and internal buses. |
| [Flashing and OTA](docs/firmware-update.md) | Flash layout, image selection, SWD programming, OTA and recovery. |
| [Communication protocol](docs/protocol.md) | Frame format, CRC, commands, feedback units, tactile records and offline examples. |
| [ToolBox guide](docs/toolbox.md) | Connection, read-only checks, position/effort control, calibration, Scope and troubleshooting. |
| [ROS 2 integration](docs/ros2.md) | Build dependencies, SocketCAN, active-axis interfaces, modes and feedback units. |
| [Validation and retesting](docs/validation.md) | Available evidence, applicable conditions and target-environment retest steps. |
| [Versions and sources](docs/sources.md) | Source baseline, experimental versions, original references and release scope. |

Bug reports and documentation corrections are welcome through [Issues](https://github.com/maxwelllls/omnihand-open/issues) and pull requests. Include the hardware model, left/right hand, firmware/tool versions, connection method, minimal reproduction steps and relevant logs. Hardware mappings and protocol additions should include captures or measurements. See [contributing](CONTRIBUTING.md).

## License and Acknowledgments

Original project code, scripts and documentation are licensed under **Apache-2.0**. See [LICENSE](LICENSE) for the terms and [NOTICE](NOTICE) for attribution. Third-party code, vendor firmware, runtimes and models retain their respective copyrights and licenses. The bundled SDK kinematics subset uses Mulan PSL v2; ST, CMSIS and FreeRTOS components retain their original licenses. Some ST components use ST-specific terms with hardware restrictions. See [third-party notices](THIRD_PARTY_NOTICES.md) and [release and licensing scope](docs/sources.md#发布范围与第三方资料).

Thanks to AgiBot for hardware documentation, the SDK and robot models, and to the ST, FreeRTOS and ROS communities for the development foundations.

Copyright 2026 Maxwell Liu and contributors.
