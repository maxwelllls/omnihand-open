# OmniHand ToolBox

从本目录安装串口依赖并启动。

```bash
python -m pip install -r requirements.txt
python omnihand_toolbox.py
```

使用带 Tkinter 的 Python 3.11。调试 Scope 入口为 `omnihand_debug_tool.py`，单舵机维护入口为 `servo_passthrough_tool.py`。[操作文档](../../docs/toolbox.md)

串口和 USB CDC 不需要 ZLG 运行库。使用 ZLG CAN-FD 时，从供应商取得相应 Python SDK、`zlgcan.dll` 和完整 `kerneldlls/`，将环境变量 `ZLGCAN_SDK_DIR` 指向同时包含这些文件的目录。运行库未随仓库分发。

本目录来自固件基线 `5f12bf0`。发布整理只修改了 OTA 默认文件选择，取消自动查找历史原厂镜像，要求使用者明确选择目标应用 BIN。协议与控制实现保持基线内容。
