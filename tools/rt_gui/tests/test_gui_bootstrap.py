"""GUI 引导冒烟：确保入口模块/主窗口可导入、可构造（无串口、不连接）。

回归目标：window.py 等模块级错误（如 Signal 未导入）在 CI 里暴露，而不是启动时才炸。

线程纪律：这些测试一律 auto_connect=False，不启动 CommsThread——
pytest teardown 会销毁 Qt 对象，若通信线程仍在运行并发信号，会导致挂起乃至
QThread 销毁时的访问违例崩溃。连接路径的端到端行为由 test_integration_mock.py
（waitSignal + 显式等待线程退出）覆盖，真机路径由 --mock 冒烟覆盖。
"""
from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6 import QtWidgets  # noqa: E402


def test_main_module_imports(qtbot) -> None:
    import rt_gui.main
    import rt_gui.window
    import rt_gui.__main__  # noqa: F401（python -m rt_gui 入口）
    assert callable(rt_gui.main.main)
    assert hasattr(rt_gui.main, "build_arg_parser")


def test_arg_parser_cli_flags() -> None:
    from rt_gui.main import build_arg_parser
    p = build_arg_parser()
    a = p.parse_args(["--mock"])
    assert a.mock and not a.port
    a = p.parse_args(["--port", "COM3", "--replay", "some/dir", "--list-ports"])
    assert a.port == "COM3" and a.replay == "some/dir" and a.list_ports


def test_main_window_constructs_mock_no_thread(qtbot) -> None:
    from rt_gui.window import MainWindow
    win = MainWindow(mock=True, auto_connect=False)
    qtbot.addWidget(win)
    qtbot.wait(50)
    win._refresh_top()
    assert win.windowTitle() == "RCM EndoHolder 实时控制台 v0.1.0"
    # 窗口未 show 时 isVisible() 恒为 False，用 isHidden() 验证横幅已启用
    assert not win.mock_banner.isHidden()
    assert not win.stop_btn.isEnabled()  # 未连接 → 全局停止不可用
    assert not win.ctrl.comms.isRunning()  # auto_connect=False → 无线程


def test_main_window_close_safe(qtbot) -> None:
    # mock=False 且无 port：不自动连接，不启动线程；closeEvent 应安全返回
    from rt_gui.window import MainWindow
    win = MainWindow(mock=False, auto_connect=False)
    qtbot.addWidget(win)
    win._refresh_top()
    assert not win.stop_btn.isEnabled()  # 未连接
    win.close()
    assert not win.ctrl.comms.isRunning()
