# 版本与资料来源

[文档目录](README.md) · [验证记录](validation.md)

本文说明文档结论来自哪个版本，以及当前仓库实际包含什么。发布日期为 2026 年 12 月 10 日。

## 版本对应关系

| 组件或记录 | 基线 | 本次用于核对的内容 |
| --- | --- | --- |
| 自制应用与配套 ToolBox | V1.0.8，提交 `5f12bf0` | 控制命令、反馈单位、外设引脚、调度周期、校准、OTA 界面与串口实现。 |
| 自制 Bootloader | 上述固件源码中的 `Bootloader/` | Flash 布局、OTA CRC、暂存与提交、应用跳转。 |
| ROS 2 力控驱动 | 提交 `7f41beb` | 非阻塞 SocketCAN、主动轴接口、模式和参数。 |
| SDK 运动学依赖 | `bcbccf446a79e82728e798e36eaa05c2f6911fae` | 历史运动学源码路径与依赖许可。 |
| MCU 本地阻尼实验 | V1.0.11，2026-09-16 报告 | 左手空载小范围对照、补偿和应用 OTA。 |
| SCS 反馈修复实验 | V1.0.13，2026-09-16 报告 | 失能状态下的只读测试、反馈年龄和应用 OTA。 |

后两项为历史台架记录。当前公开文档没有提供与这两个版本完整配套的源码和构建产物，其结果按实验条件引用。V1.0.8 的 SCS 调度为 4 ms，V1.0.13 报告中的 5 ms 是后续改动。

## 原始工程中的定位入口

以下路径相对于各自原始源码工程。核心源文件现已按 `firmware/`、`tools/omnihand-toolbox/` 与 `ros2/` 导出，原始路径和 Git blob 对应关系见 [source-manifest.json](../source-manifest.json)。原始抓包与实验报告仍按摘要引用。

| 结论 | 原始资料入口 |
| --- | --- |
| MCU 与外设引脚 | 固件 `omnihand.ioc`。 |
| 控制模式、轴映射与反馈 | 固件 `Core/Src/omnihand_controller.c` 及配套头文件。 |
| 应用地址和大小 | 固件 `STM32G474CETX_FLASH.ld`、`flash_omnihand.jlink`。 |
| Bootloader 与 OTA | 固件 `Bootloader/Src/omnihand_bootloader.c`、链接脚本、Makefile 与 IDE 工程。 |
| 应用帧编码与解析 | ToolBox 的 `protocol.py`、`serial_client.py`、`zlgcan_client.py`。 |
| 控制界面和 OTA 入口 | ToolBox 的 `omnihand_toolbox.py` 与配套 README。 |
| ROS 2 参数和示例 | 驱动 `src/omnihand_canfd_hardware.cpp`、`examples/`、`CMakeLists.txt`。 |
| 触觉轮询时序 | 两份逻辑分析仪导出 `decoder--260610-182741.csv`、`decoder--260611-084010.csv`。 |
| 后续实验 | V1.0.11 本地阻尼报告 `REPORT_zh.md`，V1.0.13 反馈修复报告 `OTA_REPORT_zh.md`。 |

文档使用核对后的参数和摘要。离线计算与历史实机报告的范围分别列在[验证记录](validation.md)。原始抓包和实验报告尚未在本仓库提供下载。

## 补充硬件资料

2026-12-10，项目维护者 Maxwell Liu 提供了[控制板接口示意图](assets/omnihand-controller-interfaces.png)，并确认上方“烧录口”为三针 SWD：以图示元件面视角，从右往左为 `1/SWDIO`、`2/SWCLK`、`3/GND`。该定义已收录到[硬件接口文档](hardware.md#swd-调试线)。这次补充记录了维护者提供的针脚定义，未新增板卡电压测量或实机烧录验证。

## 官方资料入口

- [智元 OmniHand 产品手册、工具与固件](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand)
- [智元 OmniHand SDK](https://github.com/AgibotTech/agilink_omnihand_sdk)
- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
- [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)

上游资料可能更新。复现时需保存取得的版本、文件名和哈希，并检查是否与本仓库的历史基线一致。

## 发布范围与第三方资料

当前仓库包含文档、MCU 应用与 Bootloader、Python ToolBox、ROS 2 驱动、固定 SDK 运动学子集、构建脚本和镜像。原创内容采用 [Apache-2.0](../LICENSE)，第三方组件遵循 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)列出的各自条款。

厂商固件、反汇编、第三方 DLL、机器人模型及设备备份未纳入发布。随附 SDK 仅包含构建驱动所需的历史运动学模块，保留 Mulan PSL v2。V1.0.6、V1.0.7 App 作为历史归档，V1.0.8 App 已与导出的源码逐字节对应，配套 Bootloader 为新构建产物。

源码与镜像的获取入口、构建结果及剩余验证事项见[构建与镜像说明](build-and-artifacts.md)。V1.0.11、V1.0.13 未提供完整配套源码，因此未发布可刷镜像。
