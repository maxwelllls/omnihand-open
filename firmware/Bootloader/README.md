# 配套 Bootloader

源码随 V1.0.8 固件基线导出。推荐从仓库根目录运行 `python scripts/build_firmware.py --target bootloader`，或用 STM32CubeIDE 导入本目录。

本目录依赖父目录的 HAL、CMSIS、USB 代码，需保留目录结构。原 `Makefile` 作为历史构建入口保留，其目录操作命令面向 Windows。跨平台命令行构建使用 Python 脚本。

引导区为 `0x08000000–0x080107FF`，OTA 状态页为 `0x08010800–0x08010FFF`，应用起点为 `0x08011000`。更新应用时保留状态和配置区域。镜像选择与操作步骤见[烧录与 OTA](../../docs/firmware-update.md)。

本次发布的 Bootloader 是从源码新构建的镜像，尚未完成本次实机安装和中断恢复测试。它与历史 V1.0.11 报告中使用的 Bootloader 1.0.3 不作版本等同声明。
