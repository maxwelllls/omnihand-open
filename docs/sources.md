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

以下路径相对于各自原始源码工程。它们用于定位结论依据，文件本身尚未随本次文档发布。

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

## 官方资料入口

- [智元 OmniHand 产品手册、工具与固件](https://www.agibot.com.cn/support/materials/omnihand-omnipicker/omnihand)
- [智元 OmniHand SDK](https://github.com/AgibotTech/agilink_omnihand_sdk)
- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
- [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)

上游资料可能更新。复现时需保存取得的版本、文件名和哈希，并检查是否与本仓库的历史基线一致。

## 发布范围与第三方资料

当前仓库包含原创整理的 Markdown 文档、文中示例、贡献说明，以及 Apache-2.0 的 [LICENSE](../LICENSE) 和署名 [NOTICE](../NOTICE)。许可适用于本仓库实际发布的原创内容。

厂商固件、反汇编文件、官方 SDK、第三方 DLL、机器人模型、原始源码工程和可烧录镜像均未打包进本次文档发布。读者应从对应来源取得这些材料，并保留其版权与许可。已核对的历史 SDK 版本采用 Mulan PSL v2，其许可不会被本仓库的 Apache-2.0 替换。

后续源码发布会补齐固定依赖、构建方法和组件许可信息。源码与镜像完成发布后，应同步更新这里的版本表和主页的获取说明。
