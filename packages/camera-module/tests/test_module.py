"""카메라 모듈을 버스로 (0053): 임시 라우터에 가짜 원천으로 띄우고, 응용처럼 `horibot_bus.camera`로만 말한다."""

import csv
import json
import socket
import threading
import time
from collections.abc import Iterator
from pathlib import Path

import pytest
import simplejpeg
import zenoh
from horibot_bus import bus
from horibot_bus.camera import Camera, CameraError, unpack
from horibot_bus.session import config

from horibot_camera_module.module import CameraModule
from horibot_camera_module.source import FakeSource

REPO = Path(__file__).resolve().parents[3]
FPS = 20.0
W, H = 64, 48


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def router() -> Iterator[str]:
    endpoint = f"tcp/127.0.0.1:{free_port()}"
    with zenoh.open(config(mode="router", listen=endpoint)):
        yield endpoint


@pytest.fixture
def client(router: str) -> Iterator[zenoh.Session]:
    with zenoh.open(config(connect=router)) as session:
        yield session


def start(router: str, **options: object) -> tuple[zenoh.Session, CameraModule, FakeSource]:
    session = zenoh.open(config(connect=router))
    source = FakeSource(fps=FPS, width=W, height=H)
    module = CameraModule(session, "wrist", source, **options)  # type: ignore[arg-type]
    module.start()
    time.sleep(0.4)  # 버퍼에 장이 몇 쌓인다
    return session, module, source


def stop(session: zenoh.Session, module: CameraModule) -> None:
    module.close()
    session.close()


def test_frames_come_plane_by_plane_after_the_asked_time(
    router: str, client: zenoh.Session
) -> None:
    session, module, _ = start(router, pause_when_idle=False)
    try:
        camera = Camera(client, "wrist", sender="test")
        asked = time.time() * 1000
        frames = camera.frames(3, streams=["depth", "left"], tag="hold-1")
        assert [f.index for f in frames] == [0, 1, 2]
        numbers = [f.frame for f in frames]
        assert numbers == sorted(numbers) and len(set(numbers)) == 3
        for f in frames:
            assert set(f.planes) == {"depth", "left"}
            assert f.captured_ms > asked - 1, "물은 때 뒤에 찍힌 장이다"
            depth = f.planes["depth"]
            assert (depth.head.format, depth.head.width, depth.head.height) == (
                bus.PixelFormat.z16,
                W,
                H,
            )
            assert depth.data.nbytes == W * H * 2 == depth.head.bytes
            assert depth.head.depth_scale_m == 1e-4 and depth.head.tag == "hold-1"
            assert f.planes["left"].head.format == bus.PixelFormat.uyvy
        # 버퍼보다 앞을 물으면 가장 이른 장부터, 머리에 early
        early = camera.frames(1, after_ms=asked - 60_000)
        assert early[0].planes["depth"].head.early
    finally:
        stop(session, module)


def test_exposure_conditions_and_control_wait_for_the_frame_that_shows_them(
    router: str, client: zenoh.Session
) -> None:
    session, module, source = start(router, pause_when_idle=False)
    try:
        camera = Camera(client, "wrist", sender="test")
        reply = camera.control(
            exposure=bus.ExposureFixed(kind="fixed", exposure_us=8000.0, gain=4.0)
        )
        assert reply.code == bus.ReplyCode.ok and reply.exposure is not None
        assert reply.exposure.exposure_us == 8000.0 and reply.exposure.auto_exposure is False
        fixed = camera.frames(2, exposure=bus.ExposureValue(kind="value", exposure_us=8100.0))
        assert all(f.frame >= (reply.first_frame or 0) for f in fixed)
        # 자동으로 돌리면 몇 장 동안 노출이 바뀐다: 가라앉은 장은 잇단 세 장이 맞는 장이다
        auto = camera.control(exposure=bus.ExposureAuto(kind="auto"))
        assert auto.exposure is not None and auto.exposure.auto_exposure is True
        settled = camera.frames(1, exposure=bus.ExposureSettled(kind="settled"))
        assert settled[0].frame >= (auto.first_frame or 0) + source.settle + 1
        # 맞는 장이 오지 않으면 기다림 상한에 낸 데까지 내고 failed
        started = time.monotonic()
        with pytest.raises(CameraError) as error:
            camera.frames(
                1, exposure=bus.ExposureValue(kind="value", exposure_us=1.0), timeout_ms=300
            )
        assert error.value.reply.code == bus.ReplyCode.failed and error.value.frames == []
        assert 0.25 < time.monotonic() - started < 2.0
        # 틀린 값은 바로 거절한다
        with pytest.raises(CameraError) as error:
            camera.frames(bus.CAMERA_MAX_FRAMES + 1)
        assert error.value.reply.code == bus.ReplyCode.bad_value
        with pytest.raises(CameraError) as error:
            camera.control(mode="640x480")
        assert error.value.reply.code == bus.ReplyCode.bad_value
    finally:
        stop(session, module)


def test_info_preview_and_records(router: str, client: zenoh.Session) -> None:
    records: list[bus.CameraRecord] = []

    def on_record(sample: zenoh.Sample) -> None:
        message = bus.CameraRecordMsg.model_validate_json(sample.payload.to_bytes())
        records.append(message.body)

    subscriber = client.declare_subscriber("camera/wrist/record", on_record)
    session, module, _ = start(router, pause_when_idle=False)
    try:
        camera = Camera(client, "wrist", sender="test")
        info = camera.info()
        assert (info.camera, info.source, info.model) == ("wrist", bus.CameraSource.fake, "가짜")
        assert {s.name for s in info.streams} == {"depth", "left", "color"}
        assert info.schema_hash == bus.SCHEMA_HASH and info.buffer_ms == bus.CAMERA_BUFFER_MS
        head, jpeg = camera.preview()
        assert (head.stream, head.width, head.height, head.quality) == ("left", W, H, 90)
        assert simplejpeg.decode_jpeg_header(jpeg)[:2] == (H, W)
        newer, _ = camera.preview(after=head.frame)
        assert newer.frame > head.frame
        camera.frames(2, streams=["depth"], tag="hold-2")
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and not any(r.key.endswith("/frames") for r in records):
            time.sleep(0.05)
        frames_record = next(r for r in records if r.key == "camera/wrist/frames")
        assert len(frames_record.planes or []) == 2 and frames_record.reply is None
        assert any(r.key == "camera/wrist/preview" and r.picture is not None for r in records)
    finally:
        stop(session, module)
        subscriber.undeclare()


def robot_state(phase: str, *, lock: bool = False) -> str:
    """로봇 상태 예(schema/examples/bus/43_state.json)에서 흐름과 잠금만 바꾼다."""
    message = json.loads((REPO / "schema/examples/bus/43_state.json").read_text(encoding="utf-8"))
    message["body"]["controller"]["phase"] = phase
    if not lock:
        message["body"]["controller"].pop("lock", None)
    return json.dumps(message)


def test_recording_pauses_while_the_arm_is_off_or_locked(
    router: str, client: zenoh.Session, tmp_path: Path
) -> None:
    video: list[int] = []

    def on_video(sample: zenoh.Sample) -> None:
        head, _ = unpack(sample.payload.to_bytes())
        assert isinstance(head, bus.PictureMsg)
        video.append(head.body.frame)

    subscriber = client.declare_subscriber("camera/wrist/video", on_video)
    publishing = {"state": robot_state("ready")}
    stop_states = threading.Event()

    def publish_states() -> None:
        while not stop_states.wait(0.02):
            client.put("robot/horibot/state", publishing["state"])

    folder = tmp_path / "camera" / "wrist"
    session, module, _ = start(
        router, record=folder, lossless=bus.LosslessPolicy.asked, video_fps=10.0
    )
    try:
        camera = Camera(client, "wrist", sender="test")
        assert module.pause_reason() == "로봇 상태를 모른다"
        time.sleep(0.3)
        assert video == [], "로봇 상태를 모르면 흘리지 않는다"
        threading.Thread(target=publish_states, daemon=True).start()
        time.sleep(0.6)
        assert module.pause_reason() is None
        assert len(video) >= 3, "팔이 일어나 있으면 흘린다"
        camera.frames(1, tag="ready")
        for state, reason in (
            (robot_state("off"), "팔이 꺼져 있다"),
            (robot_state("ready", lock=True), "사람 확인 잠금이 걸려 있다"),
        ):
            publishing["state"] = state
            time.sleep(0.3)
            assert module.pause_reason() == reason
            before = len(video)
            got = camera.frames(1, tag="paused")
            assert got, "멈춘 동안에도 물음에는 답한다"
            time.sleep(0.4)
            assert len(video) == before, f"{reason}: 흘리지 않는다"
        health = module.health()
        assert (
            health.record.writing is False and health.record.paused == "사람 확인 잠금이 걸려 있다"
        )
    finally:
        stop_states.set()
        stop(session, module)
        subscriber.undeclare()
    with (folder / "frames.csv").open(encoding="utf-8", newline="") as f:
        tags = [row["tag"] for row in csv.DictReader(f)]
    assert tags == ["ready"], "무손실 장은 팔이 일어나 있을 때 답한 장만 남는다"
