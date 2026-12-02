"""RCM EndoHolder 实时控制台入口（协议 v2）。

运行方式：
    python -m rt_gui                    # 交互选择串口
    python -m rt_gui --port COM3        # 启动并自动连接 COM3
    python -m rt_gui --mock             # 模拟设备（不打开串口）
    python -m rt_gui --replay <目录>    # 离线回放记录目录（通信禁用）
    python -m rt_gui --list-ports       # 列出串口后退出

导入本模块不打开串口、不发送命令、不创建窗口。
"""
from __future__ import annotations

import argparse
import sys


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="rt_gui",
        description="RCM EndoHolder 实时控制台（协议 v2）。"
                    "无参数启动后从串口下拉框选择设备。",
    )
    p.add_argument("--mock", action="store_true",
                   help="以模拟设备运行：不打开任何串口，窗口标注“模拟设备”。")
    p.add_argument("--port", "-p", metavar="PORT",
                   help="启动后自动连接指定串口（例如 COM3）。")
    p.add_argument("--replay", metavar="DIR",
                   help="载入指定记录目录，以离线回放模式启动（通信禁用，仅驱动显示）。")
    p.add_argument("--list-ports", action="store_true",
                   help="列出可用串口后退出。")
    p.add_argument("--version", action="store_true",
                   help="显示版本后退出。")
    return p


def _list_ports() -> int:
    try:
        import serial.tools.list_ports
        ports = [p.device for p in serial.tools.list_ports.comports()]
    except Exception as exc:  # 枚举失败不阻止其它用法
        print(f"无法枚举串口：{exc}", file=sys.stderr)
        return 1
    if ports:
        for name in ports:
            print(name)
    else:
        print("(未发现串口)")
    return 0


def main(argv: list | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.version:
        from . import PROTO_VERSION, __version__
        print(f"rt_gui {__version__} (protocol v{PROTO_VERSION})")
        return 0
    if args.list_ports:
        return _list_ports()

    # Qt 导入放到参数解析之后：--version/--list-ports 无需拉起 GUI。
    from PySide6 import QtWidgets

    QtWidgets.QApplication.setApplicationName("RCM EndoHolder 实时控制台")
    QtWidgets.QApplication.setOrganizationName("RCM")
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setStyle("Fusion")

    from .window import MainWindow
    win = MainWindow(mock=args.mock, port=args.port, replay=args.replay)
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
