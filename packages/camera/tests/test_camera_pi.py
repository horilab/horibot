"""카메라 파이 서비스의 D405 (pi/camera/serve.py): 가까이 재기 명령과 영상을 내지 않는 카메라를 스스로 다시 켜기
(docs/decisions/0039-camera-stream.md)."""

from __future__ import annotations

import importlib.util
import sys
import types
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

SERVE = Path(__file__).resolve().parents[3] / "pi" / "camera" / "serve.py"


class Camera:
    """가짜 D405. 진짜처럼 시차 옮기기는 켤 때의 값만 깊이에 먹고(컬러와 같이 켜진 뒤에 쓴 것은 값만 남는다), 멈춘
    카메라는 물음에는 답하지만 다시 켤 때까지 영상을 내지 않는다."""

    def __init__(self, *, stuck: bool = False, advanced: bool = True) -> None:
        self.stuck = stuck
        self.advanced = advanced
        self.shift = 0  # 카메라 안의 표
        self.writes = 0
        self.used: int | None = None  # 켜진 흐름의 깊이에 먹은 값
        self.opened = self.closed = self.resets = 0
        self.away = 0  # 다시 켠 뒤 목록에 없는 동안의 물음 수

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
        self.camera.used = self.camera.shift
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
        return self.camera.advanced

    def get_depth_table(self) -> Any:
        return types.SimpleNamespace(disparityShift=self.camera.shift)

    def set_depth_table(self, table: Any) -> None:
        self.camera.shift = table.disparityShift
        self.camera.writes += 1


Service = Callable[[Camera], Any]


@pytest.fixture
def service(monkeypatch: pytest.MonkeyPatch) -> Service:
    """가짜 카메라 하나가 꽂힌 카메라 서비스의 모듈을 내는 함수"""

    def load(camera: Camera) -> Any:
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

    return load


def near(shift: Any) -> dict[str, Any]:
    return {"cmd": "disparity", "shift": shift}


# --- 가까이 재기 ---


def test_the_shift_is_a_whole_number_in_the_table_range(service: Service) -> None:
    serve = service(Camera())
    assert serve.disparity_setting(near(60)) == 60
    assert serve.disparity_setting(near(0)) == 0
    for bad in (None, -1, 128, "가까이"):
        with pytest.raises(ValueError, match="shift"):
            serve.disparity_setting(near(bad))
    with pytest.raises(ValueError, match="shift"):
        serve.disparity_setting({"cmd": "disparity"})


def test_the_shift_is_written_and_read_back(service: Service) -> None:
    camera = Camera()
    serve = service(camera)
    assert serve.apply_disparity(camera, 60) == 60
    assert serve.apply_disparity(camera, 60) == 60
    assert camera.writes == 1  # 같은 값이면 다시 쓰지 않는다
    assert serve.apply_disparity(camera, 0) == 0


def test_a_camera_without_the_table_says_so(service: Service) -> None:
    camera = Camera(advanced=False)
    serve = service(camera)
    with pytest.raises(RuntimeError, match="시차"):
        serve.apply_disparity(camera, 60)
    # 처음 값(0)으로 두는 것은 표가 없는 카메라에서도 된다: 카메라를 열 때마다 한다
    assert serve.apply_disparity(camera, 0) == 0


def test_the_closed_camera_refuses_the_near_depth(service: Service) -> None:
    """가까이 재기는 카메라가 켜져 있는 동안만 이어진다: 꺼져 있으면 걸어 두지 않는다."""
    d405 = service(Camera()).D405(640, 480, 30, None)
    answer = d405.request(near(60))
    assert answer["ok"] is False
    assert "켜진" in answer["error"]
    assert d405.request(near(0))["ok"] is True
    assert d405.state()["disparity_shift"] == 0


def test_the_near_depth_opens_the_camera_again(service: Service) -> None:
    """켜진 뒤에 쓴 값은 깊이에 먹지 않는다 (2027-01-02에 잼): 모드를 바꾸는 것처럼 다시 열며 건다."""
    camera = Camera()
    d405 = service(camera).D405(640, 480, 30, None)
    d405._open()
    assert camera.used == 0
    _, previous = d405._online(near(60), None)
    assert previous == (640, 480, 30, False, 0)  # 다시 열지 못하면 돌아갈 자리
    d405._open(1)
    assert camera.used == 60
    answer, previous = d405._online(near(60), None)
    assert (answer["ok"], previous) == (True, None)  # 같은 값이면 다시 열지 않는다
    bad, previous = d405._online(near(500), None)
    assert (bad["ok"], previous, d405.disparity_shift) == (False, None, 60)


def test_the_near_depth_stays_over_a_mode_change(service: Service) -> None:
    camera = Camera()
    d405 = service(camera).D405(640, 480, 30, None)
    d405._online(near(60), None)
    d405._online({"cmd": "mode", "width": 1280, "height": 720, "fps": 5}, None)
    d405._open(1)
    assert (d405.width, camera.used) == (1280, 60)


def test_a_value_left_by_another_program_is_put_back_first(service: Service) -> None:
    camera = Camera()
    camera.shift = 60
    service(camera).D405(640, 480, 30, None)._open()
    assert camera.used == 0


def test_the_near_depth_ends_when_the_camera_is_turned_off(service: Service) -> None:
    camera = Camera()
    d405 = service(camera).D405(640, 480, 30, None)
    d405._online(near(60), None)
    d405._open(1)
    d405._put_back()
    assert (camera.shift, d405.disparity_shift) == (0, 0)


def test_turning_off_a_camera_that_is_gone(
    service: Service, monkeypatch: pytest.MonkeyPatch
) -> None:
    d405 = service(Camera()).D405(640, 480, 30, None)
    d405._online(near(60), None)
    d405._open(1)

    def gone(self: Advanced, table: Any) -> None:
        raise RuntimeError("카메라가 없다")

    monkeypatch.setattr(Advanced, "set_depth_table", gone)
    d405._put_back()
    assert d405.disparity_shift == 0


# --- 다시 켜기 ---


def test_a_camera_that_sends_no_frames_is_restarted(service: Service) -> None:
    camera = Camera(stuck=True)
    serve = service(camera)
    d405 = serve.D405(640, 480, 30, None)
    d405._open()
    assert camera.resets == 1
    assert camera.opened == serve.RESTART_AFTER + 1  # 다시 켠 뒤 바로 열린다
    assert camera.closed == serve.RESTART_AFTER  # 장이 오지 않은 것은 모두 닫았다
    assert d405.state()["restarted"] == 1


def test_a_working_camera_is_not_restarted(service: Service) -> None:
    camera = Camera()
    d405 = service(camera).D405(640, 480, 30, None)
    d405._open()
    assert (camera.opened, camera.resets, d405.state()["restarted"]) == (1, 0, 0)


def test_a_mode_without_frames_goes_back_without_a_restart(service: Service) -> None:
    """대역이 모자란 모드는 원래 장이 오지 않는다: 카메라 탓이 아니라 다시 켜지 않고 앞 모드로 돌아간다."""
    camera = Camera(stuck=True)
    d405 = service(camera).D405(640, 480, 30, None)
    with pytest.raises(RuntimeError, match="영상이 오지 않았다"):
        d405._open(1)
    assert camera.resets == 0


def test_a_camera_that_does_not_come_back_is_reported(
    service: Service, monkeypatch: pytest.MonkeyPatch
) -> None:
    camera = Camera(stuck=True)
    serve = service(camera)
    clock = iter(range(0, 10_000))
    monkeypatch.setattr(serve.time, "monotonic", lambda: float(next(clock)))

    def gone() -> None:
        camera.away = 10_000

    monkeypatch.setattr(camera, "hardware_reset", gone)
    assert serve.restart_device(camera) is False


def test_turning_off_while_opening_stops_trying(service: Service) -> None:
    """보는 쪽이 떠났는데 계속 열고 다시 켜면, 다음에 켜는 스레드와 같은 카메라를 두고 부딪힌다."""
    camera = Camera(stuck=True)
    d405 = service(camera).D405(640, 480, 30, None)
    d405._stop.set()
    with pytest.raises(RuntimeError, match="껐다"):
        d405._open()
    assert camera.opened == 0
