# STM32 应用与 Bootloader

本目录从固件提交 `5f12bf0004265eac5e9cff883afeeed485658744` 导出，应用版本 V1.0.8。控制逻辑、协议、链接脚本和硬件配置保持该提交的内容。

从仓库根目录使用已安装的 GNU Arm Embedded 工具链构建。

```bash
python scripts/build_firmware.py
```

编译器未在 PATH 中时，通过 `--toolchain-bin` 指定包含 `arm-none-eabi-gcc` 的目录。脚本默认生成 `firmware/build/app/` 和 `firmware/build/bootloader/` 中的 BIN、ELF、HEX、构建记录及诊断日志。已使用 GNU Tools for STM32 10.3-2021.10 实际构建。

脚本固定默认 `SOURCE_DATE_EPOCH=1789088702`，重现历史 App 的 `Sep 11 2026 01:05:02` 字符串。本次 App 重建结果与历史 V1.0.8 BIN 逐字节相同。修改代码后应设置新的构建时间并维护固件版本，不能仅用该历史字符串判断镜像来源。

应用使用 `-O0` 和硬浮点 ABI，Bootloader 按原 Makefile 使用 `-Og` 和软浮点 ABI。两者分别链接，不共享 C 调用边界。Bootloader 编译保留一条 USB 描述符尾部字段缺省初始化警告，记录在[构建说明](../docs/build-and-artifacts.md)中。

CubeIDE 用户可导入本目录的 `omnihand` 工程及 `Bootloader/` 中的 `omnihand_bootloader` 工程。IDE 生成的时间戳和配置可能与脚本构建不同。

镜像见 [artifacts](../artifacts/README.md)。应用 BIN 写入 `0x08011000`，Bootloader BIN 写入 `0x08000000`。ELF/HEX 自带地址，OTA 仅使用应用 BIN。完整操作见[烧录与 OTA](../docs/firmware-update.md)。本次构建未连接或烧录实机。

原创代码采用根目录 Apache-2.0。ST、CMSIS、FreeRTOS 与工具链运行时保留各自许可，详见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。
