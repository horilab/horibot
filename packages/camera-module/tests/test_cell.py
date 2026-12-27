"""셀 카메라 모듈 (0053의 만드는 순서 2): 카메라 파이 미리보기의 가짜 서버(`horibot_camera.preview`)에 붙인다."""

import asyncio
import contextlib
import itertools
import threading
import time
from collections.abc import Iterator

import pytest
import simplejpeg
import zenoh
from horibot_bus import bus
from horibot_bus.camera import Camera, unpack
from horibot_bus.session import config

from horibot_camera import preview
from horibot_camera_module.module import VIDEO_RATE_SLACK, CameraModule
from horibot_camera_module.preview_source import PreviewSource

W, H = 96, 64


@pytest.fixture
def preview_server(port: int) -> Iterator[tuple[str, list[preview.Hub]]]:
    """가짜 미리보기 서버: 보는 쪽이 떠나고 0.5 s 뒤 카메라를 끈다."""
    hubs: list[preview.Hub] = []
    ready = threading.Event()
    loop = asyncio.new_event_loop()
    tasks: list[asyncio.Task[None]] = []

    def started(hub: preview.Hub) -> None:
        hubs.append(hub)
        ready.set()

    def run() -> None:
        asyncio.set_event_loop(loop)
        source = preview.FakeSource(W, H, 20.0)
        tasks.append(
            loop.create_task(
                preview.run(
                    source, "127.0.0.1", port, started=started, idle_off_s=0.5, max_fps=20.0
                )
            )
        )
        with contextlib.suppress(asyncio.CancelledError):
            loop.run_until_complete(tasks[0])

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    assert ready.wait(10), "미리보기 서버가 뜨지 않았다"
    yield f"ws://127.0.0.1:{port}/preview", hubs
    loop.call_soon_threadsafe(tasks[0].cancel)
    thread.join(5)


def wait_until(condition, seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return condition()


def test_the_cell_module_joins_the_preview_only_while_asked(
    router: str, client: zenoh.Session, preview_server: tuple[str, list[preview.Hub]]
) -> None:
    url, hubs = preview_server
    hub = hubs[0]
    session = zenoh.open(config(connect=router))
    source = PreviewSource(url, idle_s=0.8)
    module = CameraModule(session, "cell", source, video=False, pause_when_idle=False)
    module.start()
    try:
        time.sleep(0.3)
        assert hub.users == 0 and not source.connected, (
            "묻기 전에는 붙지 않는다 (카메라가 꺼져 있다)"
        )
        camera = Camera(client, "cell", sender="test")
        head, jpeg = camera.preview(timeout_ms=5000)
        assert (head.stream, head.width, head.height) == ("color", W, H)
        assert head.quality is None, "카메라가 낸 JPEG 그대로다"
        assert simplejpeg.decode_jpeg_header(jpeg)[:2] == (H, W)
        assert hub.users == 1
        expected = [("color", bus.PixelFormat.jpeg, W, H)]
        assert wait_until(
            lambda: (
                [(s.name, s.format, s.width, s.height) for s in camera.info().streams] == expected
            ),
            2.0,
        ), "모드가 없는 원천도 첫 장이 오면 정보에 흐름을 싣는다"
        frames = camera.frames(2, streams=["color"])
        planes = [f.planes["color"] for f in frames]
        assert [p.head.format for p in planes] == [bus.PixelFormat.jpeg] * 2
        assert all(simplejpeg.is_jpeg(bytes(p.data)) for p in planes)
        assert planes[0].head.captured_source_s is not None
        # 찍은 때는 파이 시계에 가장 작은 망 지연만큼의 차를 더한 것이다 (같은 컴퓨터라 몇 ms 안)
        assert abs(planes[0].head.captured_ms - planes[0].head.captured_source_s * 1000) < 50
        assert wait_until(lambda: hub.users == 0, 3.0), "바라지 않으면 끊는다"
        # 서버가 끊김을 먼저 알고, 원천은 닫는 주고받기가 끝난 뒤에 상태를 내린다
        assert wait_until(lambda: not source.connected, 1.0)
    finally:
        module.close()
        session.close()


def test_the_cell_module_stays_while_recording_video(
    router: str, client: zenoh.Session, preview_server: tuple[str, list[preview.Hub]]
) -> None:
    url, hubs = preview_server
    got: list[bus.PictureHead] = []

    def on_video(sample: zenoh.Sample) -> None:
        head, _ = unpack(sample.payload.to_bytes())
        assert isinstance(head, bus.PictureMsg)
        got.append(head.body)

    subscriber = client.declare_subscriber("camera/cell/video", on_video)
    session = zenoh.open(config(connect=router))
    source = PreviewSource(url, idle_s=0.8)
    module = CameraModule(
        session, "cell", source, video=True, video_fps=10.0, pause_when_idle=False
    )
    module.start()
    try:
        assert wait_until(lambda: len(got) >= 8, 5.0), f"영상이 흐른다: {len(got)}장"
        assert hubs[0].users == 1, "영상을 남기는 동안은 붙어 있다"
        # 파이가 당겨 보내는 장이라 간격이 고르지 않다: 장 수는 격자로 세고, 반 주기보다 붙지 않는다
        gaps = [b.captured_ms - a.captured_ms for a, b in itertools.pairwise(got)]
        period = 1000 / 10.0 * (1 - VIDEO_RATE_SLACK)
        assert len(gaps) <= sum(gaps) / period + 1, "정한 장 수(여유 1 %)를 넘지 않는다"
        assert min(gaps) >= period / 2
    finally:
        module.close()
        session.close()
        subscriber.undeclare()
