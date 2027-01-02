"""카메라 파이 서비스 (docs/decisions/0048-pendant-screen.md의 5, 0039, 0044의 5): 꽂힌 카메라의 미리보기를 HTTPS로
화면에 내고(horibot_camera.preview), D405면 PC로 가는 원본(컬러·뎁스, 0039)도 낸다. 유닛 horilab-camera가 늘 띄운다.

uv run serve.py [--tls /var/lib/horilab/tls/home.pem] [--port 443] [--camera auto|d405|uvc] [--device /dev/video0]
                [--raw-port 5555]

- 카메라는 켤 때 고른다(auto): RealSense가 있으면 D405, 없으면 MJPEG를 내는 USB 카메라(UVC, 셀 카메라).
- 카메라는 보는 쪽(화면, PC의 원본 받기)이 있을 때만 켠다. 원본은 zmq XPUB라 PC가 구독하면 보는 쪽으로 센다.
- 원본(D405): 포트에 영상(머리 + 뎁스 Z16 + 컬러 YUYV [+ 왼쪽 눈 영상 UYVY], horibot_camera.message), 포트 + 1에 시계
  재기, 포트 + 2에 조작 통로(노출 고정, 모드 바꾸기, 가까이 재기, 상태, horibot_camera.control). 받는 쪽은 PC의
  tools/d405_view.py와 horibot_camera.receiver, 조작은 tools/d405_control.py다. 머리에는 장마다 노출 값과 흐름 사이
  외부 값을 싣는다.
- 미리보기(D405): 컬러 YUYV를 Y, U, V 평면으로 나눠 simplejpeg로 누른다. 보낼 장만 누른다.
- 미리보기(UVC): 카메라가 낸 640×480 MJPEG를 다시 누르지 않고 보낸다 (장마다 16 kB쯤, hori3 2026-12-01).
- D405는 장이 STALL_S 동안 오지 않으면 카메라를 다시 연다 (꽂고 처음 켤 때 영상이 오지 않을 때가 있다, 0031). 다시
  열어도 오지 않으면 카메라를 소프트웨어로 다시 켠다 (restart_device, 0039).
- 10분마다 보는 쪽, 낸 장, 빠진 장, 온도를 한 줄 쓴다 (journalctl -u horilab-camera).
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import queue
import signal
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import zmq

from horibot_camera import preview
from horibot_camera.control import COMMANDS, CONTROL_OFFSET
from horibot_camera.message import Header, encode, end_message, exposure_middle
from horibot_camera.preview import Hub, Picture, Sink

# 원본을 보내는 쪽 큐 (장): 1280×720 5장/s의 1초치. 넘으면 버리므로 메모리와 늦음이 끝없이 늘지 않는다. 30장이면
# 큐가 찰 때 472 MiB로 쓸 수 있는 메모리의 10 %(309 MiB)를 넘었다 (재기 ①, 2026-12-08, docs/decisions/0053의 7)
RAW_QUEUE = 5
FIRST_FRAME_MS = 5000  # 카메라를 연 뒤 첫 장을 기다리는 시간
STALL_S = 5.0  # 이만큼 장이 오지 않으면 카메라를 다시 연다
OPEN_TRIES = 4
RESTART_AFTER = 2  # 이만큼 열어도 장이 오지 않으면 카메라를 다시 켠다
RESTART_GONE_S = 3.0  # 다시 켠 카메라가 목록에서 빠졌다 돌아오기 시작할 때까지 두는 시간
RESTART_S = 25.0  # 다시 켠 카메라가 다시 잡히기를 기다리는 한도
RETRY_S = 10.0  # 카메라를 열지 못했을 때 다시 해 보기까지
REPORT_S = 600.0
COMMAND_WAIT_S = (
    15.0  # 조작 통로가 카메라 스레드의 답을 기다리는 시간 (모드 바꾸기는 다시 열어 첫 장까지)
)
MAX_SHIFT = 127  # 시차 옮기기의 가장 큰 값 (깊이 계산이 찾는 시차가 128칸이다)
# 장의 노출 메타데이터 (pyrealsense2 frame_metadata_value) → 머리의 이름. 깊이 장에서 먼저 읽는다: 노출 옵션과 같은
# 단위(µs)다. 화이트밸런스는 컬러 장에만 있다
EXPOSURE_META = (
    ("actual_exposure", "exposure_us"),
    ("gain_level", "gain"),
    ("auto_exposure", "auto_exposure"),
    ("white_balance", "white_balance"),
)
STATE_OPTIONS = (  # 상태에 보이는 센서 옵션 (pyrealsense2 option)
    "enable_auto_exposure",
    "exposure",
    "gain",
    "enable_auto_white_balance",
    "white_balance",
)


def temperature() -> float | None:
    try:
        return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        return None


# --- PC로 가는 원본 (D405) ----------------------------------------------------------------------------


class Raw:
    """원본을 PC로 보내는 zmq XPUB 하나와 시계 재기 REP. 소켓은 제 스레드에서만 쓴다: 카메라 스레드는 큐에 넣는다.

    구독하는 쪽이 생기면(XPUB는 첫 구독과 마지막 구독 끊김만 알린다) demand(+1), 다 떠나면 demand(-1)을 부른다.
    """

    def __init__(self, port: int) -> None:
        self.port = port
        self.ctx = zmq.Context()
        self.queue: queue.Queue[list[Any]] = queue.Queue(maxsize=RAW_QUEUE)
        self.demand: Callable[[int], None] = lambda _: None
        self.subscribed = False
        self._stop = threading.Event()
        self._threads = [
            threading.Thread(target=self._publish, daemon=True),
            threading.Thread(target=self._clock, daemon=True),
        ]

    def start(self) -> None:
        for thread in self._threads:
            thread.start()

    def send(self, parts: list[Any]) -> None:
        with contextlib.suppress(queue.Full):
            self.queue.put_nowait(parts)

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(2)
        self.ctx.term()

    def _publish(self) -> None:
        pub = self.ctx.socket(zmq.XPUB)
        pub.setsockopt(zmq.SNDHWM, RAW_QUEUE)
        pub.bind(f"tcp://*:{self.port}")
        poller = zmq.Poller()
        poller.register(pub, zmq.POLLIN)
        try:
            while not self._stop.is_set():
                if poller.poll(20):
                    event = pub.recv()
                    if event[:1] == b"\x01" and not self.subscribed:
                        self.subscribed = True
                        self.demand(+1)
                    elif event[:1] == b"\x00" and self.subscribed:
                        self.subscribed = False
                        self.demand(-1)
                while True:
                    try:
                        parts = self.queue.get_nowait()
                    except queue.Empty:
                        break
                    with contextlib.suppress(zmq.Again):
                        pub.send_multipart(parts, zmq.NOBLOCK)
        finally:
            pub.close(linger=1000)

    def _clock(self) -> None:
        rep = self.ctx.socket(zmq.REP)
        rep.bind(f"tcp://*:{self.port + 1}")
        try:
            while not self._stop.is_set():
                if rep.poll(200):
                    rep.recv()
                    rep.send(repr(time.time()).encode())
        finally:
            rep.close(0)


class Control:
    """조작 통로 (zmq REP, 원본 포트 + 2, horibot_camera.control): JSON 명령 하나에 JSON 답 하나. 명령 하나가 틀려도
    통로는 계속 돈다."""

    def __init__(self, port: int, handle: Callable[[dict[str, Any]], dict[str, Any]]) -> None:
        self.port = port
        self.handle = handle
        self.ctx = zmq.Context()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(2)
        self.ctx.term()

    def _serve(self) -> None:
        rep = self.ctx.socket(zmq.REP)
        rep.bind(f"tcp://*:{self.port}")
        try:
            while not self._stop.is_set():
                if not rep.poll(200):
                    continue
                raw = rep.recv()
                try:
                    command = json.loads(raw)
                    if not isinstance(command, dict) or command.get("cmd") not in COMMANDS:
                        raise ValueError(
                            f"cmd는 {', '.join(COMMANDS)} 가운데 하나다: {raw[:200]!r}"
                        )
                    answer = self.handle(command)
                except Exception as error:
                    answer = {"ok": False, "error": str(error)}
                rep.send(json.dumps(answer, ensure_ascii=False).encode())
        finally:
            rep.close(0)


# --- D405 ---------------------------------------------------------------------------------------------


def lens_values(stream: Any) -> dict[str, Any]:
    """흐름(pyrealsense2 stream_profile)의 공장 렌즈 값: 원본 머리에 실어 기록이 렌즈 값을 같이 남긴다 (0049)."""
    i = stream.as_video_stream_profile().get_intrinsics()
    return {
        "fx": i.fx,
        "fy": i.fy,
        "cx": i.ppx,
        "cy": i.ppy,
        "width": i.width,
        "height": i.height,
        "model": str(i.model),
        "coeffs": [float(c) for c in i.coeffs],
    }


def frame_meta(frame: Any, key: Any) -> float | None:
    """장의 메타데이터 하나 (pyrealsense2 frame_metadata_value). 없으면 None."""
    return frame.get_frame_metadata(key) if frame.supports_frame_metadata(key) else None


def stream_extrinsics(streams: dict[str, Any]) -> dict[str, Any]:
    """흐름 사이의 공장 외부 값 ({"color->depth": …}): rotation은 librealsense대로 열 차례 9개, translation은 m."""
    out: dict[str, Any] = {}
    names = list(streams)
    for k, a in enumerate(names):
        for b in names[k + 1 :]:
            e = streams[a].get_extrinsics_to(streams[b])
            out[f"{a}->{b}"] = {
                "rotation": [float(v) for v in e.rotation],
                "translation_m": [float(v) for v in e.translation],
            }
    return out


def exposure_setting(command: dict[str, Any]) -> dict[str, Any]:
    """exposure 명령 → 카메라에 걸 노출: {"auto": True} 또는 exposure_us, gain(, white_balance). lock은 D405가 푼다."""
    if command.get("auto"):
        return {"auto": True}
    try:
        out = {"exposure_us": float(command["exposure_us"]), "gain": float(command["gain"])}
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(
            "노출을 고정하려면 exposure_us와 gain을 준다 (아니면 auto나 lock)"
        ) from error
    if command.get("white_balance") is not None:
        out["white_balance"] = float(command["white_balance"])
    return out


Mode = tuple[
    int, int, int, bool, int
]  # 폭, 높이, 초당 장, 왼쪽 눈 영상, 시차 옮기기: 바꾸면 카메라를 다시 연다


def mode_setting(command: dict[str, Any]) -> tuple[int, int, int, bool]:
    """mode 명령 → (폭, 높이, 초당 장, 왼쪽 눈 영상을 같이 받는지)."""
    try:
        width, height, fps = int(command["width"]), int(command["height"]), int(command["fps"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("mode 명령에는 width, height, fps를 준다") from error
    return width, height, fps, bool(command.get("infrared", False))


def disparity_setting(command: dict[str, Any]) -> int:
    """disparity 명령 → 시차 옮기기 [칸] (0이 처음 값)."""
    try:
        shift = int(command["shift"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("disparity 명령에는 shift를 준다 (0이면 처음 값)") from error
    if not 0 <= shift <= MAX_SHIFT:
        raise ValueError(f"shift는 0 ~ {MAX_SHIFT}이다: {shift}")
    return shift


def apply_disparity(device: Any, shift: int) -> int:
    """카메라의 깊이 표에 시차 옮기기를 쓰고, 표에서 다시 읽은 값을 낸다. 같은 값이면 쓰지 않는다."""
    import pyrealsense2 as rs

    advanced = rs.rs400_advanced_mode(device)
    if not advanced.is_enabled():
        if shift == 0:
            return 0
        raise RuntimeError("이 카메라에서는 시차를 옮기지 못한다 (고급 모드가 꺼져 있다)")
    table = advanced.get_depth_table()
    if table.disparityShift != shift:
        table.disparityShift = shift
        advanced.set_depth_table(table)
    return int(advanced.get_depth_table().disparityShift)


def restart_device(device: Any) -> bool:
    """카메라를 소프트웨어로 다시 켠다 (선을 뺐다 꽂는 것과 같다). 다시 잡히면 True.

    카메라가 물음에는 답하면서 영상만 내지 않은 일이 있었다 (2027-01-02). 다시 열기와 서비스 다시 띄우기로는 살아나지
    않았고 이것으로 살아났다."""
    import pyrealsense2 as rs

    device.hardware_reset()
    end = time.monotonic() + RESTART_S
    time.sleep(RESTART_GONE_S)
    while time.monotonic() < end:
        if len(rs.context().query_devices()) > 0:
            return True
        time.sleep(0.5)
    return False


def apply_exposure(sensor: Any, setting: dict[str, Any]) -> None:
    """센서(D405는 Stereo Module 하나)에 노출을 건다. 값은 옵션의 걸음과 범위에 맞춘다."""
    import pyrealsense2 as rs

    def put(option: Any, value: float) -> None:
        r = sensor.get_option_range(option)
        step = r.step if r.step > 0 else 1.0
        sensor.set_option(
            option, min(max(round((value - r.min) / step) * step + r.min, r.min), r.max)
        )

    if setting.get("auto"):
        sensor.set_option(rs.option.enable_auto_exposure, 1)
        if sensor.supports(rs.option.enable_auto_white_balance):
            sensor.set_option(rs.option.enable_auto_white_balance, 1)
        return
    # 값을 먼저 넣고 자동을 끈다 (끄는 순간의 장이 공장 기본 값으로 찍히지 않게). 자동이 켜진 동안 값을 받지 않는
    # 센서면 끈 뒤에 다시 넣는다
    with contextlib.suppress(RuntimeError):
        put(rs.option.exposure, setting["exposure_us"])
        put(rs.option.gain, setting["gain"])
    sensor.set_option(rs.option.enable_auto_exposure, 0)
    put(rs.option.exposure, setting["exposure_us"])
    put(rs.option.gain, setting["gain"])
    if "white_balance" in setting and sensor.supports(rs.option.white_balance):
        sensor.set_option(rs.option.enable_auto_white_balance, 0)
        put(rs.option.white_balance, setting["white_balance"])


def sensor_options(sensor: Any) -> dict[str, float]:
    import pyrealsense2 as rs

    out = {}
    for name in STATE_OPTIONS:
        option = getattr(rs.option, name)
        if sensor.supports(option):
            out[name] = sensor.get_option(option)
    return out


class D405:
    """D405: 뎁스와 컬러(YUYV), 고르면 왼쪽 눈 영상(UYVY, 라이브러리 이름 infrared)을 같이 받아 원본은 PC로, 컬러는
    미리보기로 넘긴다. 노출과 모드는 조작 통로(request)가 바꾼다."""

    camera = "D405"

    def __init__(self, width: int, height: int, fps: int, raw: Raw | None) -> None:
        self.width, self.height, self.fps = width, height, fps
        self.infrared = False
        self.raw = raw
        self.seq = 0  # 원본을 보낸 번호 (서비스가 켜질 때 0부터. 카메라를 다시 켜도 이어 센다)
        self.gaps = {"depth": 0, "color": 0, "depth_repeats": 0}
        self.reopened = 0
        self.restarted = 0  # 영상이 오지 않아 카메라를 다시 켠 수
        self.exposure: dict[str, Any] = {"auto": True}  # 카메라를 열 때마다 걸 노출
        self.last_exposure: dict[str, Any] | None = None  # 마지막 장의 노출 (메타데이터)
        self.device: Any = None  # 열린 카메라 (다시 켤 때)
        self.disparity_shift = 0  # 카메라를 열 때 걸 시차 옮기기. 카메라를 끄면 0으로 돌린다
        self.extrinsics: dict[str, Any] | None = None
        self.streaming = False  # 카메라 스레드가 장을 받는 중 (명령을 장 사이에 처리한다)
        self._lock = threading.Lock()
        self._commands: queue.Queue[tuple[dict[str, Any], queue.Queue[dict[str, Any]]]] = (
            queue.Queue()
        )
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, sink: Sink) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, args=(sink,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(5)

    # --- 조작 통로 ---

    def request(self, command: dict[str, Any]) -> dict[str, Any]:
        """조작 통로의 명령 (Control 스레드에서 부른다). 카메라가 켜져 있으면 카메라 스레드가 장 사이에 처리한다."""
        with self._lock:
            if not self.streaming:
                return self._offline(command)
            reply: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1)
            self._commands.put((command, reply))
        try:
            return reply.get(timeout=COMMAND_WAIT_S)
        except queue.Empty:
            return {
                "ok": False,
                "error": f"카메라가 {COMMAND_WAIT_S:.0f} s 안에 명령을 처리하지 않았다",
            }

    def state(self, sensor: Any = None) -> dict[str, Any]:
        out: dict[str, Any] = {
            "camera": self.camera,
            "streaming": self.streaming,
            "mode": {
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "infrared": self.infrared,
            },
            "exposure_setting": self.exposure,
            "last_exposure": self.last_exposure,
            "disparity_shift": self.disparity_shift,
            "restarted": self.restarted,
            "extrinsics": self.extrinsics,
        }
        if sensor is not None:
            out["options"] = sensor_options(sensor)
        return out

    def _offline(self, command: dict[str, Any]) -> dict[str, Any]:
        """카메라가 꺼져 있을 때: 설정만 바꿔 다음에 열 때 건다 (self._lock 안에서 부른다)."""
        try:
            if command["cmd"] == "exposure":
                if command.get("lock"):
                    raise ValueError(
                        "카메라가 꺼져 있어 지금 노출을 모른다: 영상을 받는 쪽이 붙은 뒤에 고정한다"
                    )
                self.exposure = exposure_setting(command)
            elif command["cmd"] == "mode":
                self.width, self.height, self.fps, self.infrared = mode_setting(command)
            elif command["cmd"] == "disparity" and disparity_setting(command) != 0:
                raise ValueError(
                    "시차 옮기기는 카메라가 켜진 동안만 이어진다: 영상을 받는 쪽이 붙은 뒤에 건다"
                )
            return {"ok": True, **self.state()}
        except ValueError as error:
            return {"ok": False, "error": str(error)}

    def _mode(self) -> Mode:
        return self.width, self.height, self.fps, self.infrared, self.disparity_shift

    def _set_mode(self, mode: Mode) -> None:
        self.width, self.height, self.fps, self.infrared, self.disparity_shift = mode

    def _online(self, command: dict[str, Any], sensor: Any) -> tuple[dict[str, Any], Mode | None]:
        """카메라 스레드에서 명령 하나: (답, 모드를 바꿨으면 앞 모드). 모드를 바꾸면 답은 다시 연 뒤에 한다."""
        try:
            if command["cmd"] == "exposure":
                if command.get("lock"):
                    last = self.last_exposure or {}
                    if last.get("exposure_us") is None or last.get("gain") is None:
                        raise ValueError("장의 노출 메타데이터가 없어 고정할 값을 모른다")
                    setting = {
                        "exposure_us": float(last["exposure_us"]),
                        "gain": float(last["gain"]),
                    }
                    if last.get("white_balance") is not None:
                        setting["white_balance"] = float(last["white_balance"])
                else:
                    setting = exposure_setting(command)
                apply_exposure(sensor, setting)
                self.exposure = setting
            elif command["cmd"] in ("mode", "disparity"):
                previous = self._mode()
                if command["cmd"] == "mode":
                    wanted = (*mode_setting(command), self.disparity_shift)
                else:
                    wanted = (*previous[:4], disparity_setting(command))
                if wanted != previous:
                    self._set_mode(wanted)
                    return {}, previous
            return {"ok": True, **self.state(sensor)}, None
        except Exception as error:
            return {"ok": False, "error": str(error)}, None

    # --- 카메라 스레드 ---

    def _open(
        self, tries: int = OPEN_TRIES
    ) -> tuple[Any, Any, float, dict[str, Any], dict[str, Any]]:
        """카메라를 연다. 모드를 바꿀 때는 한 번만 열어 본다 (USB 2 대역이 모자란 모드는 장이 오지 않는다: 바로 앞
        모드로 돌아간다). 그 밖에는 RESTART_AFTER번 열어도 장이 오지 않으면 카메라를 다시 켠다."""
        import pyrealsense2 as rs

        for attempt in range(1, tries + 1):
            if self._stop.is_set():
                raise RuntimeError("카메라를 여는 중에 껐다")
            # 시차 옮기기는 켜기 전에 쓴다: 컬러와 같이 켜진 뒤에 쓰면 값만 남고 깊이에는 먹지 않는다 (0039). 0이어도
            # 쓴다: 카메라 안에 남는 값이라 앞선 프로그램이 되돌리지 못하고 끝났을 수 있다
            for device in rs.context().query_devices():
                apply_disparity(device, self.disparity_shift)
            config = rs.config()
            config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
            config.enable_stream(rs.stream.color, self.width, self.height, rs.format.yuyv, self.fps)
            if self.infrared:
                # 왼쪽 눈의 색 흐름 (인덱스 0의 UYVY): 깊이와 외부 값이 항등이다
                config.enable_stream(
                    rs.stream.infrared, 0, self.width, self.height, rs.format.uyvy, self.fps
                )
            pipe = rs.pipeline()
            profile = pipe.start(config)  # 없는 모드면 여기서 RuntimeError
            self.device = profile.get_device()
            sensor = self.device.first_depth_sensor()
            apply_exposure(sensor, self.exposure)
            ok, _ = pipe.try_wait_for_frames(FIRST_FRAME_MS)
            if ok:
                streams = {
                    "color": profile.get_stream(rs.stream.color),
                    "depth": profile.get_stream(rs.stream.depth),
                }
                if self.infrared:
                    streams["infrared"] = profile.get_stream(rs.stream.infrared)
                lens = {name: lens_values(stream) for name, stream in streams.items()}
                return pipe, sensor, sensor.get_depth_scale(), lens, stream_extrinsics(streams)
            pipe.stop()
            print(
                f"D405를 열었지만 {FIRST_FRAME_MS} ms 안에 장이 오지 않았다 ({attempt}번째)",
                flush=True,
            )
            if attempt == RESTART_AFTER < tries:
                self.restarted += 1
                back = restart_device(self.device)
                print(f"D405를 다시 켰다 ({'다시 잡힘' if back else '잡히지 않음'})", flush=True)
        raise RuntimeError(f"D405를 {tries}번 열었지만 영상이 오지 않았다")

    def _put_back(self) -> None:
        """카메라를 끈 뒤 시차 옮기기를 0으로 돌린다 (카메라 안에 남는 값이다)."""
        if self.disparity_shift != 0:
            self.disparity_shift = 0
            with contextlib.suppress(RuntimeError):  # USB에서 빠졌으면 쓰지 못한다
                apply_disparity(self.device, 0)

    def _run(self, sink: Sink) -> None:
        import pyrealsense2 as rs

        meta_key = rs.frame_metadata_value

        def exposure_of(depth: Any, color: Any) -> dict[str, Any] | None:
            out: dict[str, Any] = {}
            for key, name in EXPOSURE_META:
                value = frame_meta(depth, getattr(meta_key, key))
                out[name] = (
                    value if value is not None else frame_meta(color, getattr(meta_key, key))
                )
            if all(v is None for v in out.values()):
                return None
            if out["auto_exposure"] is not None:
                out["auto_exposure"] = bool(out["auto_exposure"])
            return out

        # 모드 바꾸기의 답: (답 큐, 시작한 때, 앞 모드). 새 모드의 첫 장에서 답한다
        pending: tuple[queue.Queue[dict[str, Any]], float, Mode] | None = None
        while not self._stop.is_set():
            try:
                pipe, sensor, scale, lens, extrinsics = self._open(1 if pending else OPEN_TRIES)
            except RuntimeError as error:
                if pending is not None:
                    reply, _, previous = pending
                    self._set_mode(previous)
                    reply.put(
                        {"ok": False, "error": f"그 모드로 열지 못해 앞 모드로 돌아갔다: {error}"}
                    )
                    pending = None
                    continue
                sink.status(False, str(error))
                self._stop.wait(RETRY_S)
                continue
            with self._lock:
                self.streaming = True
                self.extrinsics = extrinsics
            sink.status(True)
            last: tuple[int, int] | None = None
            last_frame = time.monotonic()
            reopen = False
            try:
                while not self._stop.is_set() and not reopen:
                    ok, frames = pipe.try_wait_for_frames(1000)
                    now = time.monotonic()
                    if ok:
                        received = time.time()
                        depth, color = frames.get_depth_frame(), frames.get_color_frame()
                        infrared = (
                            frames.first_or_default(rs.stream.infrared) if self.infrared else None
                        )
                        if depth and color and (infrared is None or infrared):
                            last_frame = now
                            self.last_exposure = exposure_of(depth, color)
                            self._send(sink, depth, color, infrared, received, scale, lens, last)
                            last = (depth.get_frame_number(), color.get_frame_number())
                            if pending is not None:
                                reply, started, _ = pending
                                answer = {"switch_s": round(now - started, 3), **self.state(sensor)}
                                reply.put({"ok": True, **answer})
                                pending = None
                    elif now - last_frame > STALL_S:
                        print(f"{STALL_S:.0f}초 동안 장이 오지 않아 D405를 다시 연다", flush=True)
                        sink.status(False, "장이 오지 않아 카메라를 다시 여는 중")
                        self.reopened += 1
                        break
                    while not reopen:  # 조작 통로의 명령은 장 사이에 처리한다
                        try:
                            command, reply = self._commands.get_nowait()
                        except queue.Empty:
                            break
                        answer, previous = self._online(command, sensor)
                        if previous is None:
                            reply.put(answer)
                        else:
                            pending = (reply, now, previous)
                            reopen = True
            finally:
                pipe.stop()
        self._put_back()
        with self._lock:
            self.streaming = False
            while True:
                try:
                    command, reply = self._commands.get_nowait()
                except queue.Empty:
                    break
                reply.put(self._offline(command))
        if pending is not None:
            pending[0].put({"ok": False, "error": "모드를 바꾸는 중에 카메라를 껐다"})
        sink.status(False)

    def _send(
        self,
        sink: Sink,
        depth: Any,
        color: Any,
        infrared: Any,
        received: float,
        scale: float,
        lens: dict[str, Any],
        last: tuple[int, int] | None,
    ) -> None:
        """장 하나를 원본(구독하는 쪽이 있으면)과 미리보기로 넘기고 빠진 장을 센다."""
        import pyrealsense2 as rs

        meta_key = rs.frame_metadata_value
        numbers = (depth.get_frame_number(), color.get_frame_number())
        if last is not None:
            self.gaps["depth"] += max(0, numbers[0] - last[0] - 1)
            self.gaps["color"] += max(0, numbers[1] - last[1] - 1)
            self.gaps["depth_repeats"] += numbers[0] == last[0]
        captured = exposure_middle(
            depth.get_timestamp(),
            frame_meta(depth, meta_key.frame_timestamp),
            frame_meta(depth, meta_key.sensor_timestamp),
        )
        color_bytes = bytes(color.get_data())
        if self.raw is not None and self.raw.subscribed:
            header = Header(
                seq=self.seq,
                depth_no=numbers[0],
                color_no=numbers[1],
                width=self.width,
                height=self.height,
                depth_scale=scale,
                captured=captured,
                received=received,
                sent=time.time(),
                intrinsics=lens,
                fps=self.fps,
                exposure=self.last_exposure,
                extrinsics=self.extrinsics,
                infrared_no=infrared.get_frame_number() if infrared else None,
                disparity_shift=self.disparity_shift,
            )
            ir_bytes = bytes(infrared.get_data()) if infrared else None
            self.raw.send(encode(header, bytes(depth.get_data()), color_bytes, ir_bytes))
            self.seq += 1
        sink.picture(
            Picture(
                captured_ms=(captured if captured is not None else received) * 1000,
                width=self.width,
                height=self.height,
                make_jpeg=lambda data=color_bytes, w=self.width, h=self.height: preview.yuyv_jpeg(
                    data, w, h
                ),
            )
        )

    def summary(self) -> dict[str, Any]:
        return {"sent": self.seq, "gaps": self.gaps, "reopened": self.reopened}


# --- USB 카메라 (UVC) -----------------------------------------------------------------------------------


class Uvc:
    """MJPEG를 내는 USB 카메라: 카메라가 낸 장을 다시 누르지 않고 미리보기로 넘긴다."""

    def __init__(self, device: str, width: int = 640, height: int = 480, fps: int = 30) -> None:
        self.device, self.width, self.height, self.fps = device, width, height, fps
        self.camera = (
            Path(f"/sys/class/video4linux/{Path(device).name}/name")
            .read_text(errors="replace")
            .split(":")[0]
            .strip()
            or "USB 카메라"
        )
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, sink: Sink) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, args=(sink,), daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3)

    def _run(self, sink: Sink) -> None:
        from linuxpy.video.device import BufferType, Device, PixelFormat

        while not self._stop.is_set():
            try:
                with Device(self.device) as cam:
                    cam.set_format(
                        BufferType.VIDEO_CAPTURE, self.width, self.height, PixelFormat.MJPEG
                    )
                    cam.set_fps(BufferType.VIDEO_CAPTURE, self.fps)
                    sink.status(True)
                    for frame in cam:
                        if self._stop.is_set():
                            break
                        # 장의 시각은 단조 시계다: 지금과의 차이로 유닉스 시각으로 옮긴다
                        captured_s = time.time() - (time.monotonic() - frame.timestamp)
                        data = preview.trim_jpeg(bytes(frame))
                        sink.picture(
                            Picture(
                                captured_ms=captured_s * 1000,
                                width=frame.width,
                                height=frame.height,
                                make_jpeg=lambda data=data: data,
                            )
                        )
            except OSError as error:
                sink.status(False, f"카메라를 열지 못했다: {error}")
                self._stop.wait(RETRY_S)
        sink.status(False)


def pick_camera(choice: str) -> str:
    """auto: RealSense가 있으면 d405, 없으면 uvc."""
    if choice != "auto":
        return choice
    try:
        import pyrealsense2 as rs

        if len(rs.context().query_devices()) > 0:
            return "d405"
    except Exception:  # 휠이 없거나 장치를 못 읽으면 USB 카메라로 본다
        pass
    return "uvc"


async def serve(source: preview.Source, raw: Raw | None, args: argparse.Namespace) -> None:
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    assert task is not None
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, task.cancel)

    def started(hub: Hub) -> None:
        if raw is not None:
            raw.demand = lambda delta: loop.call_soon_threadsafe(
                hub.acquire if delta > 0 else hub.release
            )
            raw.start()

    await preview.run(source, None, args.port, args.tls, started=started, report_s=REPORT_S)


def main() -> None:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument(
        "--tls", type=Path, help="열쇠와 인증서 사슬을 묶은 PEM (없으면 HTTP, 시험용)"
    )
    parser.add_argument("--port", type=int, default=443)
    parser.add_argument("--camera", choices=("auto", "d405", "uvc"), default="auto")
    parser.add_argument("--device", default="/dev/video0", help="USB 카메라 (uvc)")
    parser.add_argument(
        "--raw-port",
        type=int,
        default=5555,
        help="D405 원본 (포트 + 1은 시계 재기, + 2는 조작 통로)",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    kind = pick_camera(args.camera)
    raw: Raw | None = None
    control: Control | None = None
    if kind == "d405":
        raw = Raw(args.raw_port)
        d405 = D405(args.width, args.height, args.fps, raw)
        control = Control(args.raw_port + CONTROL_OFFSET, d405.request)
        control.start()
        source: preview.Source = d405
    else:
        source = Uvc(args.device, args.width, args.height, args.fps)
    print(f"카메라: {source.camera} ({kind}), 온도 {temperature()} °C", flush=True)
    try:
        with contextlib.suppress(asyncio.CancelledError, KeyboardInterrupt):
            asyncio.run(serve(source, raw, args))
    finally:
        if control is not None:
            control.close()
        if raw is not None and isinstance(source, D405):
            summary = source.summary()
            for _ in range(3):
                raw.send(end_message(summary))
            time.sleep(0.3)
            raw.close()
            print(f"끝: {summary}", flush=True)


if __name__ == "__main__":
    main()
