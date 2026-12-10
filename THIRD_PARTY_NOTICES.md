# 第三方组件与许可

根目录 Apache-2.0 适用于本项目原创代码、脚本和文档。以下组件保留其原始许可证，原有版权头和许可文本一并保留。

| 组件 | 位置与许可 |
| --- | --- |
| CMSIS Core 与 STM32G4 Device | `firmware/Drivers/CMSIS/`，Apache-2.0，保留 Arm 与 ST 署名及目录内 LICENSE。 |
| STM32 HAL | `firmware/Drivers/STM32G4xx_HAL_Driver/`，STM32CubeG4 1.5.2 包清单列为 BSD-3-Clause。原组件许可文件和[完整条款](licenses/BSD-3-Clause.txt)随包保留。 |
| ST 生成代码与 USB 设备库 | `firmware/Core/` 中带 ST 版权头的生成代码、`firmware/USB_Device/`、`firmware/Middlewares/ST/`，保留 [STM32CubeG4 包许可](licenses/STM32CubeG4-Package-license.md)及 USB 源码头指定的 [SLA0044](licenses/ST-SLA0044.txt)。这些 ST 专用条款含硬件使用限制，未改授 Apache-2.0。 |
| FreeRTOS | `firmware/Middlewares/Third_Party/FreeRTOS/Source/`，MIT；其中 Arm CMSIS-RTOS2 适配层按文件头使用 Apache-2.0。 |
| 智元 SDK 运动学子集 | `ros2/omnihand_driver_ros2/Omnihand-2025-SDK/`，固定提交 `bcbccf446a79e82728e798e36eaa05c2f6911fae`，保留 [Mulan PSL v2](ros2/omnihand_driver_ros2/Omnihand-2025-SDK/LICENSE)。源码未修改。 |
| GNU Arm Embedded 运行时 | 编译器链接进镜像的运行时许可与版权信息，见 [GNU Arm Embedded 10.3 发行许可](licenses/GNU-Arm-Embedded-10.3-license.txt)，其中包含 Newlib 和 GCC Runtime Library Exception 相关条款。工具链本体未打包。 |

原始项目的自研控制器、配套 Bootloader 与 Python 工具按 Apache-2.0 发布。与 ST 生成代码结合的部分仍保留对应 ST 文件头及适用条款。

ZLG Python 绑定、DLL、驱动和运行库未打包，使用者需按供应商条款自行取得。原厂固件、整片 Flash 导出、反汇编、设备配置备份及模型资产也未纳入发布包。

原始文件对应关系和此次修改记录见 [source-manifest.json](source-manifest.json)及[构建与镜像说明](docs/build-and-artifacts.md)。
