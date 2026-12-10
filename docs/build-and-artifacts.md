# 源码构建与镜像对应关系

[文档目录](README.md) · [镜像下载与选择](../artifacts/README.md)

## 发布目录

```text
firmware/                  STM32 应用、Bootloader、HAL/CMSIS/USB/FreeRTOS
tools/omnihand-toolbox/     Python 主界面、协议、Scope、舵机维护
ros2/omnihand_driver_ros2/  驱动与固定版本的 SDK 运动学子集
scripts/                   无 IDE 工作区依赖的固件构建入口
tests/                     离线协议测试
artifacts/                 配套构建物、历史镜像、校验清单
licenses/                  第三方完整许可文本
```

固件和工具来自 `5f12bf0004265eac5e9cff883afeeed485658744`，ROS 2 驱动来自 `7f41bebbedf44ec2c36385c723441c5b4d35e972`，SDK 运动学来自 `bcbccf446a79e82728e798e36eaa05c2f6911fae`。导出逐文件来源见 [source-manifest.json](../source-manifest.json)。

## 固件命令行构建

安装 Python 3.11 和 GNU Arm Embedded 工具链，将工具链 bin 目录放入 PATH，或使用 `--toolchain-bin` 指定。从仓库根目录执行。

```bash
python scripts/build_firmware.py
python -B -m unittest discover -s tests -v
```

默认输出为 `firmware/build/app/` 和 `firmware/build/bootloader/`。可用 `--target app`、`--target bootloader` 选择目标，用 `--build-dir` 指定输出目录。构建脚本不连接设备。

本次验证使用 STM32CubeIDE 1.12.0 配套的 GNU Tools for STM32 10.3-2021.10。应用保留 Debug 的 `-O0`、硬浮点选项，Bootloader 保留原 Makefile 的 `-Og`、软浮点选项。其他编译器版本或优化级别可能产生不同镜像。

## 构建结果

| 项目 | 结果 |
| --- | --- |
| App 编译与链接 | 通过，BIN 147,816 字节，小于 220 KiB 应用区。 |
| App 源码与历史镜像对应 | 固定内部编译时间后，重建 BIN 与 V1.0.8 历史 BIN 逐字节一致。 |
| Bootloader 编译与链接 | 通过，BIN 26,468 字节，位于 `0x08000000–0x080107FF` 引导区内。 |
| 向量检查 | 两个镜像的初始栈指针、Thumb 复位入口与地址范围通过检查，App 满足配套引导程序的栈指针规则。 |
| Python 工具 | 模块语法、依赖导入和离线协议测试检查，不连接串口或 CAN 设备。 |
| ROS 2 | 运动学依赖已固定并补齐；完整 Linux/ROS 2 构建和控制器加载尚未执行。 |
| 实机 | 本次未执行 SWD、OTA 或动作测试。历史实机结果见[验证记录](validation.md)。 |

Bootloader 构建保留一条 `GetBOSDescriptor` 缺省初始化警告。原 USB 描述符聚合体未显式初始化该尾字段，C 会将其置零。此次保持基线源文件，未为消除警告修改 USB 行为。

## 构建时间与版本

脚本默认 `SOURCE_DATE_EPOCH=1789088702`，用于重现历史 App 内部字符串 `Sep 11 2026 01:05:02`。本次整理和构建日期为 2026-12-10，二者分别记录。

修改代码后，应更新固件版本，并在构建环境中设置新的 `SOURCE_DATE_EPOCH`。固件字符串不足以唯一标识文件，请同时保存 SHA-256、源码版本与构建配置。

## 发布整理改动

- 保留 MCU 控制、协议、链接脚本和硬件配置原文，新增独立构建脚本与镜像校验清单。
- ToolBox OTA 不再自动查找历史原厂 BIN，改为显式选择目标文件。
- ROS 2 随附固定 SDK 的运动学子集，增加依赖缺失提示和许可证安装，维护者邮箱改为公开 noreply 地址。
- 排除 IDE 缓存、调试器个人配置、运行日志、设备备份、厂商镜像与 ZLG 二进制运行库，补充组件许可。

原创代码与第三方组件的许可范围见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。
