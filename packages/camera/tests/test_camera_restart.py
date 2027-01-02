"""영상을 내지 않는 카메라를 스스로 다시 켜기 (pi/camera/serve.py, docs/decisions/0039-camera-stream.md)."""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path
from typing import Any

import pytest

SERVE = Path(__file__).resolve().parents[3] / "pi" / "camera" / "serve.py"


class Camera:
    """물음에는 답하지만 다시 켤 때까지 영상을 내지 않는 가짜 D405"""

    def __init__(self, *, stuck: bool) -> None:
        self.stuck = stuck
        self.opened = 0
        self.closed = 0
        self.resets = 0
        self.away = 0  # 다시 켠 뒤 목록에 없는 동안의 물음 수
        self.shift = 0

    def hardware_reset(self) -> None:
        self.resets += 1
        self.away = 2
        self.stuck = False
        self.shift = 0

    def first_depth_sensor(self) -> Any:
        return types.SimpleNamespace(get_depth_scale=lambda: 0.0001)


class Pipeline:
    def __init__(self, camera: Camera) -> None:
        self.camera = camera

    def start(self, config: Any) -> Any:
        self.camera.opened += 1
        return types.SimpleNamespace(
            get_device=lambda: self.camera, get_stream=lambda stream: stream
        )

    def try_wait_for_frames(self, wait_ms: int) -> tuple[bool, None]:
        return not self.camera.stuck, None

    def stop(self) -> None:
        self.camera.closed += 1


class Advanced:
    def __init__(self, camera: Camera) -> None:
        self.camera = camera

    def is_enabled(self) -> bool:
        return True

    def get_depth_table(self) -> Any:
        return types.SimpleNamespace(disparityShift=self.camera.shift)

    def set_depth_table(self, table: Any) -> None:
        self.camera.shift = table.disparityShift


def service(monkeypatch: pytest.MonkeyPatch, camera: Camera) -> Any:
    """가짜 카메라 하나가 꽂힌 카메라 서비스"""

    def devices() -> list[Camera]:
        if camera.away > 0:
            camera.away -= 1
            return []
        return [camera]

    rs = types.ModuleType("pyrealsense2")
    names = {
        "config": lambda: types.SimpleNamespace(enable_stream=lambda *a: None),
        "pipeline": lambda: Pipeline(camera),
        "context": lambda: types.SimpleNamespace(query_devices=devices),
        "stream": types.SimpleNamespace(depth="depth", color="color", infrared="infrared"),
        "format": types.SimpleNamespace(z16="z16", yuyv="yuyv", uyvy="uyvy"),
        "rs400_advanced_mode": Advanced,
    }
    for name, value in names.items():
        setattr(rs, name, value)
    monkeypatch.setitem(sys.modules, "pyrealsense2", rs)
    spec = importlib.util.spec_from_file_location("camera_serve", SERVE)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "apply_exposure", lambda sensor, setting: None)
    monkeypatch.setattr(module, "lens_values", lambda stream: {})
    monkeypatch.setattr(module, "stream_extrinsics", lambda streams: {})
    monkeypatch.setattr(module.time, "sleep", lambda s: None)
    return module


def test_a_camera_that_sends_no_frames_is_restarted(monkeypatch: pytest.MonkeyPatch) -> None:
    camera = Camera(stuck=True)
    serve = service(monkeypatch, camera)
    d405 = serve.D405(640, 480, 30, None)
    d405._open()
    assert camera.resets == 1
    assert camera.opened == serve.RESTART_AFTER + 1  # 다시 켠 뒤 바로 열린다
    assert camera.closed == serve.RESTART_AFTER  # 장이 오지 않은 것은 모두 닫았다
    assert d405.state()["restarted"] == 1


def test_a_working_camera_is_not_restarted(monkeypatch: pytest.MonkeyPatch) -> None:
    camera = Camera(stuck=False)
    d405 = service(monkeypatch, camera).D405(640, 480, 30, None)
    d405._open()
    assert (camera.opened, camera.resets) == (1, 0)
    assert d405.state()["restarted"] == 0


def test_a_mode_without_frames_goes_back_without_a_restart(monkeypatch: pytest.MonkeyPatch) -> None:
    """대역이 모자란 모드는 원래 장이 오지 않는다: 카메라 탓이 아니라 다시 켜지 않고 앞 모드로 돌아간다."""
    camera = Camera(stuck=True)
    d405 = service(monkeypatch, camera).D405(640, 480, 30, None)
    with pytest.raises(RuntimeError, match="영상이 오지 않았다"):
        d405._open(1)
    assert camera.resets == 0


def test_a_camera_that_does_not_come_back_is_reported(monkeypatch: pytest.MonkeyPatch) -> None:
    camera = Camera(stuck=True)
    serve = service(monkeypatch, camera)
    clock = iter(range(0, 10_000))
    monkeypatch.setattr(serve.time, "monotonic", lambda: float(next(clock)))

    def gone() -> None:
        camera.away = 10_000

    monkeypatch.setattr(camera, "hardware_reset", gone)
    assert serve.restart_device(camera) is False


def test_closing_puts_the_near_depth_back(monkeypatch: pytest.MonkeyPatch) -> None:
    """시차 옮기기는 카메라 안에 남는다: 서비스를 거치지 않는 프로그램이 틀린 깊이를 쓰지 않게 끄기 전에 돌려놓는다."""
    camera = Camera(stuck=False)
    d405 = service(monkeypatch, camera).D405(640, 480, 30, None)
    pipe, *_ = d405._open()
    d405._online({"cmd": "disparity", "shift": 60}, None)
    assert camera.shift == 60
    d405._close(pipe)
    assert (camera.shift, d405.disparity_shift, camera.closed) == (0, 0, 1)


def test_closing_a_camera_that_is_gone_still_stops(monkeypatch: pytest.MonkeyPatch) -> None:
    camera = Camera(stuck=False)
    d405 = service(monkeypatch, camera).D405(640, 480, 30, None)
    pipe, *_ = d405._open()
    d405._online({"cmd": "disparity", "shift": 60}, None)

    def gone(self: Advanced, table: Any) -> None:
        raise RuntimeError("카메라가 없다")

    monkeypatch.setattr(Advanced, "set_depth_table", gone)
    d405._close(pipe)
    assert camera.closed == 1
