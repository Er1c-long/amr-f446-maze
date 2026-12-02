"""Exercise the field script with timed P/N/D frames and no attached hardware."""

from collections import deque
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from io import StringIO
from pathlib import Path
from threading import Event
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.modules.setdefault("serial", SimpleNamespace())
loader = SourceFileLoader("turn_check", str(ROOT / "turn_check.pyw"))
spec = spec_from_loader(loader.name, loader)
turn_check = module_from_spec(spec)
loader.exec_module(turn_check)


class SimulatedBoard:
    def __init__(self, issue, cancel):
        self.issue = issue
        self.cancel = cancel
        self.clock = 0
        self.commands = []
        self.pending = deque()
        self.armed, self.code, self.result, self.state = 0, 2, 1, 0
        self.heading = 3100
        self.left = self.right = self.sign = self.cycles_left = 0

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def write(self, payload):
        cmd = payload.decode("ascii").strip()
        self.commands.append(cmd)
        if cmd == "STOP":
            self.armed, self.code, self.result, self.state = 0, 2, 1, 0
            self.cycles_left = self.left = self.right = 0
        elif cmd == "ARM":
            self.armed, self.code = 1, 4
        else:
            self.code = {value[0]: value[1] for value in turn_check.COMMANDS.values()}[cmd]
            self.sign = 1 if cmd.endswith("LEFT") else -1
            self.result = 2 if self.issue == "rejected" else 1
            if self.result == 1:
                self.state = 1
                self.cycles_left = 18
        return len(payload)

    def readline(self):
        self.clock += .02
        if not self.pending:
            if self.cycles_left:
                self.cycles_left -= 1
                sign = -self.sign if self.issue == "reversed" else self.sign
                self.right = sign * 60
                self.left = self.right if self.code == 18 else -self.right
                if self.issue == "cancel" and self.cycles_left == 12:
                    self.cancel.set()
                if not self.cycles_left and self.issue != "no_auto_stop":
                    self.armed = self.state = self.left = self.right = 0
                    if self.code >= 16:
                        change = 500 if self.issue == "short_angle" else 1571
                        self.heading = (self.heading + self.sign * change + 3142) % 6284 - 3142
            tick = round(self.clock * 1000)
            imu = 200 + tick // 10
            lidar = 400 if self.issue == "stale_lidar" else 400 + tick
            self.pending.extend((
                f"P,{tick},10,20,{self.heading},{self.state},0,0,0,{imu},{lidar},0,0,0,0",
                f"N,0,0,0,0,0,0,0,0,0,{self.armed},{self.code},{self.result},0,0,0",
                f"D,0,0,{self.left},{self.right},0,1,0",
            ))
        return (self.pending.popleft() + "\n").encode("ascii")


class TurnSerialTest(unittest.TestCase):
    def run_trial(self, phase, direction, issue=None, expected_error=None):
        cancel = Event()
        board = SimulatedBoard(issue, cancel)
        log = StringIO()
        with patch.dict(sys.modules, {"serial": SimpleNamespace(Serial=lambda *a, **kw: board)}):
            with patch.object(turn_check, "monotonic", lambda: board.clock):
                args = ("COM5", phase, direction, log, cancel, lambda message: None)
                if expected_error:
                    with self.assertRaisesRegex(RuntimeError, expected_error):
                        turn_check.measure(*args)
                else:
                    self.assertTrue(turn_check.measure(*args))
        if issue == "stale_lidar":
            self.assertEqual(board.commands, ["STOP"])
        else:
            command, _ = turn_check.COMMANDS[phase, direction]
            self.assertEqual(board.commands, ["STOP", "ARM", command, "STOP"])
        self.assertEqual(board.armed, 0)
        return log.getvalue()

    def test_each_motion_command(self):
        for phase, direction in turn_check.COMMANDS:
            with self.subTest(phase=phase, direction=direction):
                self.assertIn("RESULT", self.run_trial(phase, direction))

    def test_refuses_stale_sensor_input_before_arm(self):
        self.run_trial("bench", "left", "stale_lidar", "传感器计数")

    def test_rejected_command_sends_stop(self):
        self.run_trial("bench", "left", "rejected", "回执异常")

    def test_wrong_direction_sends_stop(self):
        self.run_trial("bench", "left", "reversed", "轮速方向")

    def test_missing_auto_stop_sends_stop(self):
        self.run_trial("ground", "right", "no_auto_stop", "自动撤销")

    def test_angle_outside_range_sends_stop(self):
        self.run_trial("ground", "right", "short_angle", "超出本轮复核范围")

    def test_cancellation_sends_stop(self):
        self.run_trial("ground", "right", "cancel", "现场中止")


if __name__ == "__main__":
    unittest.main()
