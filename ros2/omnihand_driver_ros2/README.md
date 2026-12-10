# omnihand_driver_ros2

通过 SocketCAN 为 OmniHand 2025 提供 `ros2_control` 硬件接口。驱动源码来自力控分支提交 `7f41bebbedf44ec2c36385c723441c5b4d35e972`。

所需 SDK 运动学源码已放入 `Omnihand-2025-SDK/src/kinematics_solver/`，固定在 `bcbccf446a79e82728e798e36eaa05c2f6911fae`，无需初始化子模块。此目录仅包含所需运动学模块及 Mulan PSL v2 许可证。

加载 ROS 2 环境后，在仓库的 `ros2/` 目录构建。

```bash
colcon build --packages-select omnihand_driver_ros2
source install/setup.bash
```

将 `examples/omnihand.ros2_control.xacro` 和 `examples/controllers.yaml` 接入机器人描述，按实际系统设置 CAN 接口、左右手、协议及限幅。初次联调从只读模式开始。[完整接入说明](../../docs/ros2.md)

本次整理未在 Linux/ROS 2 环境进行完整编译或控制器加载。原生驱动代码保持基线，构建配置增加了依赖缺失检查和许可文件安装。

自研插件采用 [Apache-2.0](LICENSE)，随附 SDK 运动学代码采用其目录内的 [Mulan PSL v2](Omnihand-2025-SDK/LICENSE)。
