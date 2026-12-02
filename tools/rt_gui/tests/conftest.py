"""pytest 共享夹具。

QT_QPA_PLATFORM=offscreen 必须在任何 Qt 导入之前设置（本文件在收集阶段先于
测试模块执行，且 pytest-qt 只在 qapp 首次使用时才创建 QApplication）。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

# 让 `import rt_gui` 可用：包位于 tools/rt_gui/（tools/ 才是 sys.path 条目）
_TOOLS_DIR = str(Path(__file__).resolve().parents[2])
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)
_PKG_DIR = str(Path(__file__).resolve().parents[1])

import pytest  # noqa: E402
from PySide6 import QtCore  # noqa: E402

from rt_gui.models import AppState  # noqa: E402
from rt_gui.recording import Recorder  # noqa: E402


@pytest.fixture()
def state() -> AppState:
    return AppState()


@pytest.fixture()
def state_with_recorder(state: AppState) -> AppState:
    state.recorder = Recorder()
    return state


class FakeCtrl(QtCore.QObject):
    """GUI 面板用假控制器：记录 request/set_target 调用，不启动任何线程。"""

    changed = QtCore.Signal()
    event_log = QtCore.Signal(str, object)

    def __init__(self):
        super().__init__()
        self.requests: list = []          # [(kind, kw), ...]
        self.targets: list = []           # [(x, y, yaw), ...]
        self.enabled: list = []
        self.hz: list = []
        self.sources: list = []
        self.source_stops = 0
        self.raw: list = []
        self.replays: list = []
        self.disconnects: list = []

    def request(self, kind, **kw):
        self.requests.append((kind, kw))

    def set_target(self, x, y, yaw):
        self.targets.append((x, y, yaw))

    def set_target_enabled(self, on):
        self.enabled.append(on)

    def set_target_hz(self, hz):
        self.hz.append(("target", hz))

    def set_hb_hz(self, hz):
        self.hz.append(("hb", hz))

    def set_target_source(self, name):
        self.sources.append(name)

    def stop_target_source(self):
        self.source_stops += 1

    def debug_raw(self, data):
        self.raw.append(data)

    def load_replay(self, path):
        self.replays.append(path)

    def disconnect(self, reason=""):
        self.disconnects.append(reason)


@pytest.fixture()
def fake_ctrl() -> FakeCtrl:
    return FakeCtrl()
