"""Full Qt window + communication thread smoke, isolated with a hard timeout."""
import os
from pathlib import Path
import subprocess
import sys


def test_connected_window_workflow():
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
    env["PYTHONPATH"] = str(Path(__file__).resolve().parents[2])
    try:
        result = subprocess.run([sys.executable, __file__], env=env,
                                capture_output=True, text=True, timeout=35)
    except subprocess.TimeoutExpired as error:
        raise AssertionError(f"window stalled: {error.stdout!r}\n{error.stderr!r}") from error
    assert result.returncode == 0, result.stdout + result.stderr
    assert "WINDOW_SMOKE_OK" in result.stdout


def _smoke():
    import time
    import traceback
    from PySide6 import QtCore, QtWidgets
    from rt_gui.mock_device import MockDevice, MockLink
    from rt_gui.models import State
    from rt_gui.window import MainWindow

    app = QtWidgets.QApplication([])
    window = MainWindow(mock=True, auto_connect=False)
    link = MockLink(MockDevice(home_ms=150, cal_ms=250))
    window.ctrl.comms._port_factory = lambda name: link.port
    window.show()
    stage = 0
    start = time.monotonic()
    failed = []

    def finish(error=None):
        timer.stop()
        if error:
            failed.append(error)
            print(error, flush=True)
        window.close()
        app.quit()

    def step():
        nonlocal stage
        try:
            if time.monotonic() - start > 25:
                raise AssertionError(f"workflow timed out at stage {stage}, state={window.state.state()}, "
                                     f"target={window.state.snapshot.q_target}, enabled={window.state.target_send_enabled}, "
                                     f"recent_tx={link.fed[-12:]}, events={window.state.events[-5:]}")
            state, panel = window.state, window.motion_panel
            if stage == 0 and state.params and state.params.rev is not None and state.state() == State.IDLE:
                panel.btn_zero.click()
                stage = 1
            elif stage == 1 and state.snapshot.zero_valid:
                panel.btn_start.click()
                stage = 2
            elif stage == 2 and state.state() == State.RUN and state.calibration and len(state.calibration.axes) == 4:
                panel.x_box.setValue(1.0)
                panel.send_toggle.setChecked(True)
                stage = 3
            elif stage == 3 and state.snapshot.q_target.x == 1.0:
                panel.src_combo.setCurrentIndex(2)
                stage = 4
            elif stage == 4 and state.target_source == "circle" and state.target_source_active:
                assert panel.src_stop_btn.isEnabled()
                panel.src_stop_btn.click()
                stage = 5
            elif stage == 5 and state.state() == State.PAUSED:
                assert not panel.send_toggle.isChecked()
                window.stop_btn.click()
                stage = 6
            elif stage == 6 and state.state() == State.HOLD:
                assert "无需重新 ZERO" in panel.hint_lbl.text()
                assert state.torque_on is True
                print("WINDOW_SMOKE_OK: connect -> ZERO -> START -> TARGET -> circle -> PAUSED -> STOP/HOLD", flush=True)
                finish()
            if stage and getattr(step, "last_stage", None) != stage:
                print(f"stage={stage}", flush=True)
                step.last_stage = stage
        except Exception:
            finish(traceback.format_exc())

    # A separate watchdog can report progress even if GUI event processing stalls.
    import threading
    done = threading.Event()
    def watchdog():
        while not done.wait(5):
            print(f"watch: stage={stage}, device={link.device.state}, "
                  f"target={link.device.applied_target}, tx={link.fed[-4:]}, "
                  f"ui_send={window.state.target_send_enabled}", flush=True)
    threading.Thread(target=watchdog, daemon=True).start()

    timer = QtCore.QTimer()
    timer.timeout.connect(step)
    timer.start(50)
    window.ctrl.connect_port("MOCK")
    app.exec()
    done.set()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_smoke())
