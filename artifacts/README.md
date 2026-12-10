# 固件镜像

## V1.0.8 配套源码构建

| 产物 | 用途 | 地址 |
| --- | --- | --- |
| [omnihand_app.bin](v1.0.8/app/omnihand_app.bin) | 应用 OTA；也可通过 SWD 指定地址写入 | `0x08011000` |
| [omnihand_app.hex](v1.0.8/app/omnihand_app.hex) | 带地址的应用 SWD 镜像 | 镜像自带地址 |
| [omnihand_app.elf](v1.0.8/app/omnihand_app.elf) | 带符号的应用调试产物 | 镜像自带地址 |
| [omnihand_bootloader.bin](v1.0.8/bootloader/omnihand_bootloader.bin) | 首次安装或修复自制 Bootloader | `0x08000000` |
| [omnihand_bootloader.hex](v1.0.8/bootloader/omnihand_bootloader.hex) | 带地址的 Bootloader SWD 镜像 | 镜像自带地址 |
| [omnihand_bootloader.elf](v1.0.8/bootloader/omnihand_bootloader.elf) | Bootloader 调试产物 | 镜像自带地址 |

App 为 **147,816 字节**，Bootloader 为 **26,468 字节**。每个目录中的 `build-info.json` 记录源码基线、编译器、固定构建时间、地址和 SHA-256。

App 使用本仓库源码重建，并与历史 V1.0.8 BIN 逐字节一致，SHA-256 为 `0970e0b529e8a65eee7416a51446ef70550bf05301e257af80d40bc4005d6b69`。Bootloader 为本次源码构建物，已做离线布局检查，尚未完成本次实机烧录与恢复验证。

OTA 选择应用 BIN。Bootloader、ELF、HEX 均不用于应用 OTA 文件选择。这里没有整片 Flash 镜像，设备校准与身份配置区不在这些产物中。[烧录与 OTA 操作](../docs/firmware-update.md)

## 历史镜像

`historical/` 保留原固件仓库提交中已有的三份自制 App BIN，文件内容保持原样。

| 版本 | 原始文件名 | 字节数 | 源码对应状态 |
| --- | --- | ---: | --- |
| V1.0.6 | `omnihand_V1.0.6_20260812_154705.bin` | 147544 | 历史归档，未提供该版本源码配套。 |
| V1.0.7 | `omnihand_V1.0.7_20260812_165120.bin` | 147768 | 历史归档，未提供该版本源码配套。 |
| V1.0.8 | `omnihand_V1.0.8_20260911_010503.bin` | 147816 | 已从 `5f12bf0` 基线逐字节重现。 |

文件名中的时间来自历史归档命名。V1.0.8 内部编译字符串为 `Sep 11 2026 01:05:02`，与文件名相差一秒，重建脚本按镜像内部字符串固定时间。

全量镜像哈希见 [SHA256SUMS](SHA256SUMS)，来源和用途见 [manifest.json](manifest.json)。V1.0.11、V1.0.13 目前只有实验记录，未作为可刷镜像发布。
