# 固件烧录与 OTA

[文档目录](README.md) · [硬件接线](hardware.md)

本文对应 V1.0.8 源码。应用和 Bootloader 工程位于 `firmware/`，发布镜像位于 `artifacts/v1.0.8/`。[构建与镜像清单](build-and-artifacts.md)[版本与资料来源](sources.md)

调试自制应用时用 SWD。已安装匹配引导程序的设备可用 OTA 更新应用。开始前确认板卡版本、当前固件及要写入的镜像，保存已有校准参数，停止 ROS 2 或 ToolBox 的控制输出并让执行器保持失能。将手固定在台架上。

| 场景 | 工具与镜像 |
| --- | --- |
| SWD 烧录自制应用 | STM32CubeIDE 或配套探针的烧录工具，使用自制应用 `.elf` 或 `.hex`。 |
| OTA 更新自制应用 | 自制 OmniHand ToolBox，经 USB CDC 或 RS485 选择匹配引导程序的应用 `.bin`。 |
| OTA 更新原厂应用 | 智元官方 ToolBox 和适用于该设备的官方固件包。[官方工具与固件](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand) |

## Flash 布局与镜像

以下布局来自 V1.0.8 的应用链接脚本和配套 Bootloader。MCU 为 STM32G474CET6，片内 Flash 容量为 512 KiB。

| 区域 | 地址范围 | 用途 |
| --- | --- | --- |
| Bootloader | `0x08000000–0x080107FF` | 自制引导程序。 |
| OTA 启动状态页 | `0x08010800–0x08010FFF` | 记录是否进入 OTA，以及提交后的启动状态。 |
| App | `0x08011000–0x08047FFF` | 自制应用，最大 `0x37000` 字节，即 220 KiB。 |
| OTA 暂存区 | `0x08048000–0x0807EFFF` | 接收应用镜像，经校验后提交到 App 区。 |
| 配置与状态保留区 | `0x0807F000–0x0807FFFF` | 设备相关配置与状态，更新应用时保留。 |

ELF/HEX 包含装载地址。应用 BIN 的首字节对应 `0x08011000`，通过烧录器直接写 BIN 时需指定该地址。OTA 工具根据引导程序布局处理应用镜像，选择框中应选本次更新目标的 App BIN。

## 构建应用与 Bootloader

在 STM32CubeIDE 中通过 `File → Import → Existing Projects into Workspace` 导入 `firmware/` 目录，构建 `omnihand` 的 Debug 配置，得到 `Debug/omnihand.elf`。使用同一工具链的 `objcopy`，从固件根目录生成 OTA 所需的应用 BIN。

```bash
arm-none-eabi-objcopy -O binary Debug/omnihand.elf Debug/omnihand.bin
```

构建自制 Bootloader 时，以相同方式导入 `Bootloader/`，构建 `omnihand_bootloader`，IDE 产物为 `Bootloader/Debug/omnihand_bootloader.elf`。Bootloader 工程引用父目录的 HAL、USB 和 CMSIS 文件，需要保留目录关系。通过其 Makefile 构建时，产物位于 `Bootloader/build/`。

修改启动代码时还需保留应用对 Bootloader 跳转的处理。应用向量表位于 `0x08011000`，启动路径需要恢复中断状态并初始化外设。现有向量检查要求初始栈指针低于 SRAM 顶部，工程使用 `0x2001FFF0`。直接套用独立裸机应用的默认链接脚本可能导致引导失败。

## SWD 烧录自制固件

1. 按[硬件接线图](hardware.md#swd-调试线)核对板卡与观察方向。图示上方三针烧录口从右往左为 `1/SWDIO`、`2/SWCLK`、`3/GND`，分别接调试器同名信号。该接口不提供供电或 `VTref`；目标板正常供电，探针需要参考电压时另接已确认的逻辑电压参考点。用探针确认目标电压和 MCU 型号。
2. 在 STM32CubeIDE 打开 `omnihand` 工程并构建应用。现有工程的应用产物是 `Debug/omnihand.elf`，应用链接布局由 `STM32G474CETX_FLASH.ld` 定义。若使用 `.hex`，从同一个应用构建生成带地址的产物。[STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
3. 选择 J-Link 的 SWD 调试配置，或在 STM32CubeProgrammer 中选择受支持的探针及 SWD 接口。按应用镜像的地址烧录，并确认校验成功。直接烧录 `Debug/omnihand.bin` 时，应用起始地址填写 `0x08011000`。擦除和写入范围限定为所选镜像的应用区，以保留已有引导程序和设备配置。[STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)
4. 首次安装或修复引导程序时，从 `firmware/Bootloader/` 构建或选用配套发布镜像，将 Bootloader 写入 `0x08000000` 并校验。若 OTA 状态页为空白，设备会保持升级模式，即使已经用 SWD 写入 App 也不会自动跳转。此时通过 USB CDC 或 RS485 连接 ToolBox，完成一次应用 OTA，让提交过程写入正常启动状态，再重启并查询应用。日常更新应用时沿用已经验证配套的引导程序及状态页。
5. 复位并连接上位机，读回实际固件版本、使能状态和 10 轴位置。将编程工具的校验结果和设备回读结果一起记录。

## 自制固件 OTA

1. 确认设备当前引导程序、应用镜像和硬件版本相互匹配，准备该构建发布的应用 `.bin`。通过 USB 虚拟串口或 RS485 连接自制 ToolBox，确认设备在线且执行器失能。首次安装停留在 Bootloader 时，普通应用查询可能无回复，可直接使用配套 OTA 入口传入应用镜像。
2. 在 `Calibration / Output Max` 区点击 `OTA`，在文件选择窗口选择应用 `.bin`。公开版 ToolBox 已取消自动预填原厂镜像，请明确选择本次构建的 App BIN，或发布包中的 `artifacts/v1.0.8/app/omnihand_app.bin`。此入口使用串口传输，使用 USB-CANFD 的设备需切换到上述串口连接后再操作。
3. 在 ToolBox 界面观察进度。保持设备供电和连接，等待文件传输、校验、提交及重启结束。重启后重新连接并确认运行版本、使能状态和只读反馈。
4. 重新核对校准参数和限位，再恢复正常控制。若工具报告失败，按下面的步骤确认设备状态。

应用协议与 Bootloader OTA 协议的 CRC 参数不同。应用查询使用初值 `0x0000` 的 `0x1021` 算法，OTA 帧使用 CRC-16/MODBUS。开发自定义升级工具时，应分别处理这两种帧。[通信协议说明](protocol.md#应用帧与-ota-帧)

## 如何确认升级完成

| 检查项 | 完成依据 |
| --- | --- |
| 输入镜像 | 保存应用 BIN 的文件名、字节数和 SHA-256，确认镜像属于目标硬件及配套 Bootloader。 |
| 传输与提交 | 工具报告全部镜像块校验完成，提交得到确认，并完成重启。 |
| 运行版本 | 重连后独立读取设备版本，与本次目标版本一致。 |
| 初始状态 | 读回失能状态，确认 10 轴反馈可用，并核对升级前保存的校准参数。 |

传输进度到达 100% 仅说明发送阶段结束，应继续完成提交和重启后的查询。SHA-256 用于记录与核对所用文件，镜像兼容性仍需检查版本和布局。

## 升级中断后的处理

| 设备状态 | 处理步骤 |
| --- | --- |
| 应用仍可查询 | 保存升级日志并读回实际版本。若已是目标版本，继续确认使能状态与反馈。若仍为旧版本，检查串口、执行器失能状态和镜像匹配后重新开始升级。 |
| 停留在配套 Bootloader 的 OTA 模式 | 确认升级连接已恢复，使用同一套配套工具重新发送完整应用。升级成功提交后再重启和读回版本。中途断电后，启动状态可能仍指向 OTA。 |
| 应用与 OTA 入口均无法通信 | 核对供电和连接后，通过已确认接线的 SWD 探针检查目标。按当前 Flash 布局重新写入匹配的应用，必要时修复配套 Bootloader，并校验两者。 |

上位机日志显示提交或重启成功后，还需要读回设备实际运行版本。历史 V1.0.13 实验中曾因脚本预期版本落后而报错，独立查询确认升级已完成，随后按实际版本继续验证。

## 原厂固件 OTA

使用智元官方 ToolBox 和对应硬件版本的应用包。连接设备并确认在线，进入固件升级页，选择应用 `.bin`，等待界面确认升级与重启完成。重新连接后核对设备版本。界面名称和连接方式以该版本手册为准。[智元 OmniHand 手册、工具与固件下载](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand)

后续左手实验记录包含 V1.0.11 和 V1.0.13 的 OTA 完成、重启与版本读回。复测时以设备读回的实际版本作为完成依据。[验证与复测](validation.md)
