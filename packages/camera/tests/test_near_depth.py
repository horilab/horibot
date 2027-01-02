"""카메라 파이 서비스의 가까이 재기 명령 (pi/camera/serve.py의 disparity, docs/decisions/0039-camera-stream.md)."""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path
from typing import Any

import pytest

SERVE = Path(__file__).resolve().parents[3] / "pi" / "camera" / "serve.py"


class Table:
    def __init__(self, shift: int) -> None:
        self.disparityShift = shift


class Device:
    """시차 표 하나를 든 가짜 D405"""

    def __init__(self, *, advanced: bool = True) -> None:
        self.shift = 0
        self.advanced = advanced
        self.writes = 0


class Advanced:
    def __init__(self, device: Device) -> None:
        self.device = device

    def is_enabled(self) -> bool:
        return self.device.advanced

    def get_depth_table(self) -> Table:
        return Table(self.device.shift)

    def set_depth_table(self, table: Table) -> None:
        self.device.shift = table.disparityShift
        self.device.writes += 1


@pytest.fixture
def serve(monkeypatch: pytest.MonkeyPatch) -> Any:
    rs = types.ModuleType("pyrealsense2")
    rs.rs400_advanced_mode = Advanced  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "pyrealsense2", rs)
    spec = importlib.util.spec_from_file_location("camera_serve", SERVE)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_shift_is_a_whole_number_in_the_table_range(serve: Any) -> None:
    assert serve.disparity_setting({"cmd": "disparity", "shift": 60}) == 60
    assert serve.disparity_setting({"cmd": "disparity", "shift": 0}) == 0
    for bad in ({}, {"shift": None}, {"shift": -1}, {"shift": 128}, {"shift": "가까이"}):
        with pytest.raises(ValueError, match="shift"):
            serve.disparity_setting({"cmd": "disparity", **bad})


def test_the_shift_is_written_and_read_back(serve: Any) -> None:
    device = Device()
    assert serve.apply_disparity(device, 60) == 60
    assert device.shift == 60
    assert serve.apply_disparity(device, 60) == 60
    assert device.writes == 1  # 같은 값이면 다시 쓰지 않는다
    assert serve.apply_disparity(device, 0) == 0


def test_a_camera_without_the_table_says_so(serve: Any) -> None:
    with pytest.raises(ValueError, match="시차"):
        serve.apply_disparity(Device(advanced=False), 60)
    # 처음 값(0)으로 두는 것은 표가 없는 카메라에서도 된다: 카메라를 열 때마다 한다
    assert serve.apply_disparity(Device(advanced=False), 0) == 0


def test_the_closed_camera_refuses_the_near_depth(serve: Any) -> None:
    """가까이 재기는 카메라가 켜져 있는 동안만 이어진다: 꺼져 있으면 걸어 두지 않는다."""
    camera = serve.D405(640, 480, 30, None)
    answer = camera.request({"cmd": "disparity", "shift": 60})
    assert answer["ok"] is False
    assert "켜진" in answer["error"]
    assert camera.request({"cmd": "disparity", "shift": 0})["ok"] is True
    assert camera.state()["disparity_shift"] == 0


def test_the_open_camera_takes_the_near_depth(serve: Any) -> None:
    camera = serve.D405(640, 480, 30, None)
    camera.device = Device()
    answer, previous = camera._online({"cmd": "disparity", "shift": 60}, None)
    assert previous is None
    assert answer["ok"] is True
    assert answer["disparity_shift"] == 60
    bad, _ = camera._online({"cmd": "disparity", "shift": 500}, None)
    assert bad["ok"] is False
    assert camera.disparity_shift == 60
