"""Regression guard: FINISHED must remain latched after mission motion is disabled."""
from pathlib import Path


def test_finish_guard_precedes_disabled_mission_branch():
    source = (Path(__file__).resolve().parents[1] / "project1_sim" / "camera_gate_navigator.py").read_text(encoding="utf-8")
    loop = source.split("    def loop(self):", 1)[1].split("    def _status(", 1)[0]
    assert "if self.phase == 'FINISHED':" in loop
    assert loop.index("if self.phase == 'FINISHED':") < loop.index("if not self.enabled:")
    terminal = loop.split("if self.phase == 'FINISHED':", 1)[1].split("if not self.enabled:", 1)[0]
    assert "self.pub_cmd.publish(cmd)" in terminal
    assert "self._status()" in terminal
