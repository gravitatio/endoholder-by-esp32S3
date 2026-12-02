"""RCM 实时控制上位机（tools/rt_gui）。

实现依据：docs/superpowers/plans/2026-12-01-realtime-gui-plan.md
协议依据：docs/realtime_protocol_v2.md（协议V2，proto=2）。

包导入必须无副作用：不打开串口、不发送命令、不创建窗口。
"""

__version__ = "0.1.0"
PROTO_VERSION = 2
