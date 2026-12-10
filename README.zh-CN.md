# OmniHand 2025 逆向开发与自制固件

[English](README.md) | **简体中文**

## 项目背景

我们最初希望把 OmniHand 灵巧手接入自己的机器人系统，用于力控实验和力反馈遥操作。实际联调时，需要能够直接调整关节出力、读取带方向的反馈、观察速度和通信时延，并根据机械结构设置每个轴的限位与输出上限。当时使用的固件提供的位置控制能力，尚不足以支撑这套实验需求。

因此，我们从拆解硬件、识别舵机和抓取总线数据开始，逐步确认主控引脚、舵机寄存器、触觉数据和固件升级流程，进而开发了运行在原有控制板上的 STM32 固件、Python ToolBox 和 ROS 2 驱动。

这个项目把上述实现与研究记录整理出来，供使用 **OmniHand 2025 灵动款（O10）** 的开发者复现、调试和继续开发。触觉部分针对带触觉传感器的样机。这是针对该型号的非官方开发项目，设备规格和厂商资料可从智元下载页获取。[官方产品资料](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand)

## 新增功能与亮点

### 10 轴位置控制与出力控制

在兼容原有位置控制和状态读取接口的基础上，自制固件增加了全局力控模式、带方向的出力反馈和逐轴输出限制。上层可以调整各轴输出，观察关节运动与反馈，为拖动、摩擦补偿和遥操作实验提供接口。

两类舵机采用各自支持的控制方式。**7 个 HLS 磁编码轴使用恒流模式，3 个 SCSCL 电位器轴使用电机/PWM 模式**。HLS 的反馈量是电流，SCSCL 的反馈量是负载/PWM。将这些量转换为实际关节力矩，还需要考虑传动关系并进行物理标定。

### 校准、限位与参数保存

提供中心偏移、机械上下限、方向反转和 Output Max 设置。位置模式根据每轴校准范围映射逻辑位置，力控模式按对应舵机的电流或 PWM 上限约束输出。校准和运行参数可保存到 MCU Flash，并通过 ToolBox 导出、恢复。

自制固件上电默认失能，接收到主机使能指令后才输出。模式切换时清零目标输出，便于分阶段检查通信、反馈与动作。

### 独立调度的舵机通信

两路舵机总线由硬件定时器触发，结合 DMA 和串口空闲中断完成收发。V1.0.8 中 HLS 总线的配置周期为 **3 ms**，SCSCL 为 **4 ms**。

主机任务通过双缓冲发布整组目标，查询命令读取最近的反馈缓存。这样可以减少主机查询与舵机周期之间的等待，并保持同一轮 10 轴目标的一致性。这两个周期描述固件的总线调度配置，整机响应仍取决于采样、执行器和机械结构。

### 可观察的调试工具

自制 Python ToolBox 将位置控制、出力控制、校准、配置管理和 OTA 放在同一个工具中。配套 Debug Scope 可查看目标、位置、观测速度、负载和错误信息，还提供原始收发记录、舵机延迟测试及单舵机寄存器维护工具，方便定位控制与通信问题。

### 触觉读取与 ROS 2 接入

触觉款支持五指、手心和手背共 **7 路传感器**的原始数据缓存与读取。我们通过逻辑分析仪确认了各路数据长度和轮询时序，详细记录保存在通信协议文档中。

ROS 2 驱动通过非阻塞 SocketCAN 接入 `ros2_control`，支持位置与出力控制，并提供位置、速度、出力、温度和故障状态接口。插件管理 10 个主动轴，16 自由度模型中的被动关节由 URDF 的联动关系表达。运动学转换复用对应版本的官方 SDK。

## 我们完成了哪些逆向工作

| 研究对象 | 已完成的工作 | 对应实现或文档 |
| --- | --- | --- |
| 控制板与舵机 | 确认 STM32 主控、工程引脚配置、两路舵机总线和 10 轴 ID 映射，适配 HLS 与 SCSCL 的寄存器字节序和模式差异 | 固件 `omnihand.ioc`、`Core/Src/omnihand_controller.c`；硬件接口文档 |
| 主机通信 | 对照手册、抓包和设备行为实现 USB CDC、RS485 与 CAN-FD 通信，并增加校准、力控和调试接口 | ToolBox `protocol.py`；通信协议文档 |
| 触觉总线 | 解析 I²C 抓包，确认七路原始记录长度，复算每路读取的周期 | 通信协议与验证文档 |
| 固件启动和升级 | 梳理应用与 Bootloader 的布局、升级接收与提交过程，实现自制 Bootloader 和配套 OTA 工具 | 固件 `Bootloader/`；烧录与 OTA 文档 |

## 硬件接口与首次烧录

### 调试接口

主控为 **STM32G474CET6**，通过 SWD 下载和调试自制固件。下图上方标有“烧录口”的三针连接器就是 SWD 接口。

![OmniHand 控制板接口示意图：顶部为三针 SWD 烧录口](docs/assets/omnihand-controller-interfaces.png)

**以图中元件面视角为准，从右往左编号为 1、2、3：**

| 针脚 | 图中位置 | 信号 | 目标端 |
| --- | --- | --- | --- |
| 1 | 最右侧 | **SWDIO** | MCU `PA13` |
| 2 | 中间 | **SWCLK** | MCU `PA14` |
| 3 | 最左侧 | **GND** | 目标板信号地 |

这个三针口不提供供电或 `VTref`。目标板需正常供电；若调试器要求 `VTref / Vtarget`，应另接已确认的目标逻辑电压参考点，其位置和电压仍需实板核对。USB、RS485、CAN-FD、舵机总线及触觉接口的映射见[硬件接口与接线](docs/hardware.md)。

### 烧录步骤

1. 固定机械手、停止上层控制并使执行器失能，保存现有版本和校准参数。按已核对的板端接线连接调试器，确认目标供电和 MCU 型号。
2. 在 STM32CubeIDE 导入固件工程，构建 `Debug` 配置，得到应用 `Debug/omnihand.elf`。需要 OTA 镜像时，从同一构建生成 `Debug/omnihand.bin`。也可使用 [`artifacts/v1.0.8/`](artifacts/v1.0.8/) 中的预编译镜像。
3. 配置 J-Link 的 SWD 调试连接，或在 STM32CubeProgrammer 中选择匹配的探针及 SWD 接口，烧录应用并执行校验。**本项目应用的起始地址为 `0x08011000`**。ELF/HEX 自带地址，直接写入应用 BIN 时需填写该地址。
4. 首次安装时，将配套 Bootloader 写入 **`0x08000000`**。空白 OTA 状态页会使它停留在升级模式，随后通过配套 ToolBox 完成一次应用 OTA，由提交过程初始化正常启动状态。已有可用且匹配的 Bootloader，且启动状态正常时，日常 SWD 更新只写应用区。
5. 复位设备，连接 ToolBox，核对实际版本、失能状态和 10 轴反馈。随后从有限幅的小范围单轴动作开始联调。

**完全擦除后，仅写入当前发布的 Bootloader 和 App 镜像，设备仍会停留在 OTA 模式。** 这两个镜像不初始化 OTA 状态页，需要按上述流程完成首次 OTA，再检查应用正常启动。

应用、Bootloader、OTA 暂存区和配置区各有固定范围，烧录范围应与所选产物对应。完整布局、构建方式和更新后检查见下文。[固件烧录与 OTA](docs/firmware-update.md) · [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)

## OTA 在线升级

配套 ToolBox 可通过 **USB CDC 虚拟串口或 RS485** 更新应用。设备需要具备与应用配套的 Bootloader，更新过程依次完成镜像传输、校验、提交和重启。

1. 停止控制程序，确认机械手失能，通过串口连接自制 ToolBox，并读取当前版本。
2. 在 `Calibration / Output Max` 区点击 `OTA`，选择目标版本的 **应用 `.bin`**。自行构建时使用 `Debug/omnihand.bin`。
3. 核对所选文件。本仓库 ToolBox 已取消历史原厂镜像的自动选择。发布包中的应用镜像为 `artifacts/v1.0.8/app/omnihand_app.bin`。
4. 保持供电和通信，等待工具报告传输、校验、提交和重启完成。
5. 重新连接设备，读回固件版本、使能状态与关节反馈，并核对校准参数。

更新失败时，保留日志并先查询设备当前运行版本，再根据失败阶段检查串口连接或镜像。设备停留在升级模式时，应按对应 Bootloader 的恢复流程处理。原厂固件可使用官方 ToolBox 和相应厂商包更新，操作入口与恢复说明收录在升级文档中。[OTA 操作与恢复](docs/firmware-update.md) · [官方工具与固件](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand)

## 开发环境

本文采用的源码基线为自制固件 **V1.0.8**，对应提交 `5f12bf0`。**仓库现已包含 MCU 应用、Bootloader、ToolBox、ROS 2 驱动源码和配套镜像。** App 已从源码重建，并与历史 V1.0.8 BIN 逐字节一致。Bootloader 已编译，尚未完成本次实机验证。[源码构建](docs/build-and-artifacts.md) · [镜像与校验清单](artifacts/README.md) · [版本与资料来源](docs/sources.md)

| 组件 | 环境与入口 |
| --- | --- |
| MCU 应用 | STM32CubeIDE 1.12.x、配套 GNU Arm 工具链、STM32Cube FW_G4 V1.5.2。导入 `firmware/` 中的 `omnihand` 工程，或运行 `python scripts/build_firmware.py`。 |
| 自制 Bootloader | 导入 `firmware/Bootloader/` 的 `omnihand_bootloader` 工程。它引用父目录中的 HAL、CMSIS 和 USB 文件，需保留固件工程目录关系。 |
| Python ToolBox | 本地整理使用 Python 3.11，运行界面需带 Tkinter，串口依赖 `pyserial`。USB-CANFD 功能另需匹配适配器的 ZLG 驱动与运行库。 |
| ROS 2 驱动 | Linux、SocketCAN、`ros2_control`、C++17 和对应版本的 SDK 运动学源码。 |

在仓库根目录启动 ToolBox。

```bash
cd tools/omnihand-toolbox
python -m pip install -r requirements.txt
python omnihand_toolbox.py
```

同目录下运行 `python omnihand_debug_tool.py` 可启动调试示波器。

ROS 2 驱动使用历史 SDK 提交 `bcbccf446a79e82728e798e36eaa05c2f6911fae`。所需运动学源码和许可证已随驱动放入 `Omnihand-2025-SDK/`。加载 ROS 2 环境后，从仓库的 `ros2/` 目录构建。

```bash
colcon build --packages-select omnihand_driver_ros2
source install/setup.bash
```

将驱动的示例 xacro 与控制器 YAML 接入机器人描述，并设置实际 CAN 接口、左右手及协议模式。SDK 的新版本需核对运动学 API 与目录兼容性。[官方 SDK](https://github.com/AgibotTech/agilink_omnihand_sdk)

## 验证状态与后续工作

本次文档整理完成了源码对应关系检查、串口查询帧离线校验和两份触觉抓包的复算。带手背传感器的抓包中，七路各有 137 个完整事务，同一通道的中位轮询周期约为 73 ms。这描述该次触觉样机的采样行为。

后续实验记录包含 V1.0.11 的左手空载小幅阻尼和补偿测试，以及 V1.0.13 的升级与只读反馈测试。这些记录用于说明后续开发进展，相应改动需与各自版本配套。首版文档继续以可追溯的 V1.0.8 源码为基线。

本次源码整理已完成 App 与 Bootloader 的独立编译及镜像核对，并补充了图示板卡的三针 SWD 定义。后续需补齐板卡版本、参考电压与实物测量记录，完成 Linux/ROS 2 构建，以及 Bootloader 安装、全行程、接触和完整手套闭环复测。电流/PWM 到物理关节力矩的标定也需要独立实验。[验证记录与复测方法](docs/validation.md)

## 文档导航

按使用场景查找文档可从[文档目录](docs/README.md)开始。

| 文档 | 内容 |
| --- | --- |
| [源码与镜像](docs/build-and-artifacts.md) | 仓库布局、构建命令、版本对应、镜像校验。 |
| [硬件接口](docs/hardware.md) | MCU 信号、SWD 接线、外部通信与内部总线。 |
| [固件烧录与 OTA](docs/firmware-update.md) | Flash 布局、镜像选择、SWD 下载、OTA 与恢复。 |
| [通信协议](docs/protocol.md) | 帧格式、CRC、命令、反馈量纲、触觉记录和离线示例。 |
| [ToolBox 使用](docs/toolbox.md) | 连接、只读检查、位置与出力控制、校准、Scope 和常见问题。 |
| [ROS 2 接入](docs/ros2.md) | 构建依赖、SocketCAN、主动轴接口、模式与反馈单位。 |
| [验证与复测](docs/validation.md) | 已有证据、适用条件和目标环境复测步骤。 |
| [版本与资料来源](docs/sources.md) | 源码基线、实验版本、原始资料索引和当前发布范围。 |

欢迎通过 [Issues](https://github.com/maxwelllls/omnihand-open/issues) 反馈问题，或提交文档修订。请附硬件型号、左右手、固件与工具版本、连接方式、最小复现步骤和相关日志。硬件映射与协议补充请同时提供抓包或测量依据。[参与贡献](CONTRIBUTING.md)

## 许可证与致谢

本仓库原创代码、脚本和文档采用 **Apache-2.0**，完整条款见 [LICENSE](LICENSE)，署名信息见 [NOTICE](NOTICE)。文档引用的第三方代码、厂商固件、运行库和模型保留各自的版权与许可。随附 SDK 运动学子集采用 Mulan PSL v2，ST、CMSIS、FreeRTOS 等组件保留原许可。部分 ST 组件适用带硬件限制的 ST 条款。[第三方组件与许可](THIRD_PARTY_NOTICES.md) · [资料与许可范围](docs/sources.md#发布范围与第三方资料)

感谢智元提供的硬件资料、SDK 和机器人模型，以及 ST、FreeRTOS 和 ROS 社区提供的开发基础。

Copyright 2026 Maxwell Liu and contributors.
