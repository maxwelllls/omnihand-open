# ROS 2 接入

[文档目录](README.md) · [通信协议](protocol.md) · [验证状态](validation.md)

本页对应已核对的 `omnihand_driver_ros2` 力控开发版本，提交 `7f41beb`。驱动通过非阻塞 SocketCAN 接入 `ros2_control`，运动学使用历史官方 SDK。驱动源码位于 `ros2/omnihand_driver_ros2/`，所需 SDK 运动学子集和许可证已随包固定。

## 构建依赖

需要 Linux、可用的 SocketCAN、匹配 ROS 2 发行版的 `ros2_control` 构建环境及 C++17 工具链。历史 SDK 固定在提交 `bcbccf446a79e82728e798e36eaa05c2f6911fae`。

在 ROS 2 工作区放置驱动源码，并确保下列文件与配套头文件存在。

```text
ros2/omnihand_driver_ros2/
├── CMakeLists.txt
├── package.xml
├── examples/
│   ├── omnihand.ros2_control.xacro
│   └── controllers.yaml
└── Omnihand-2025-SDK/
    └── src/kinematics_solver/kinematics_solver.cc
```

该驱动直接编译 SDK 的运动学源码。历史工程缺少完整子模块配置，本次发布已直接包含固定提交的两个运动学源文件和许可证，无需执行子模块初始化。上游 SDK 的新版结构和 API 可能不同，依赖迁移应单独验证。[官方 SDK](https://github.com/AgibotTech/agilink_omnihand_sdk)

加载所用 ROS 2 环境后，从仓库的 `ros2/` 目录构建。

```bash
colcon build --packages-select omnihand_driver_ros2
source install/setup.bash
```

本次文档整理未执行目标环境的完整构建，适配结果见[验证与复测](validation.md)。

## CAN 与机器人描述

先让 Linux 中的目标 SocketCAN 接口可用，核对硬件适配器支持的 CAN-FD 参数。原生协议基线为仲裁 1 Mbit/s、数据 5 Mbit/s。接口名称应填写当前系统的实际名称，示例中的 `vcan1` 需要按部署环境替换。

将 `examples/omnihand.ros2_control.xacro` 接入机器人描述，并按机器人系统载入 `examples/controllers.yaml` 中所需的控制器。

| 参数 | 含义及检查项 |
| --- | --- |
| `can_interface` | 实际 SocketCAN 接口，核对其对应的设备或网关。 |
| `protocol` | `native` 使用标准 11 位 CMD 帧，`sdk` 使用 SDK 的 29 位扩展帧。 |
| `node_id` / `device_id` | 分别用于 native 和 sdk，基线默认 `0x09` / `0x01`。 |
| `hand_type` | `left` 或 `right`，需与实体机械手和模型一致。 |
| `use_kinematics` | 默认启用 SDK 的关节角与原始电机位置转换。 |
| `read_aux_state` | 默认 `false`，决定是否轮询电流、温度和全局错误等辅助状态。 |
| `state_poll_divider` | 辅助轮询分频，基线默认 `0`。启用辅助读取时需同时设置有效分频。 |

插件只管理 10 个主动轴。16 自由度模型中的被动关节由 URDF 联动关系表达，主动关节通过 `axis` 或 `active_index` 对应 ID `1..10`，并配置运动学所需的 `joint_index`。

## 控制模式与接口

| `operation_mode` | 行为 |
| --- | --- |
| `0` | 初始化/只读，不发送周期运动命令。 |
| `8` | 位置模式。native 使用 `0x32`，发送位置、速度和出力上限。 |
| `9` | 保留，基线驱动未实现独立速度模式。 |
| `10` | 出力模式。native 使用 `0x89` 的 10 路带符号原始目标。 |

主动轴提供 `position`、`velocity`、`effort` 命令接口，以及使能、失能、故障复位和模式切换接口。整机控制命令读取第一个主动 joint 的值，`set_enable`、`set_disable`、`reset_fault` 使用上升沿触发。

位置模式默认从每轴 `max_velocity_raw`、`max_torque_raw` 取得速度和输出上限。启用 `use_velocity_cmd_as_max_velocity` 或 `use_effort_cmd_as_max_torque` 后，相应命令接口才覆盖这些值。出力模式通过 `effort_command_scale` 把 `effort` 转成 raw 并限幅。

初次接入保持模式 `0`，先核对轴序、左右手、反馈与停止方式。动作测试采用低输出上限和小范围单轴目标，结束后显式失能并回读状态。

## 反馈与实时周期

`read()` 非阻塞地处理已经收到的 CAN-FD 帧，更新状态缓存。`write()` 发送运动命令和需要的状态查询，不等待回复。控制循环读到的状态通常来自之前发出的请求，应记录反馈新鲜度，而不能仅凭控制器频率推定设备反馈频率。

声明的状态接口包含位置、速度、出力、状态字、模式、错误、电流和温度。辅助轮询默认关闭，接口存在不代表对应值持续刷新。基线驱动还使用可配置的比例系数解释原始量，使用前应与固件版本和轴类型核对。

特别是 HLS 电流、SCSCL 负载/PWM 和关节力矩有不同物理含义。ROS 接口名 `effort` 本身不足以证明数值已标定为 N·m。有关 V1.0.11 非线性映射与本地阻尼的后续实验见[验证记录](validation.md#mcu-本地阻尼实验)，这些实验功能不属于本页的驱动基线。
