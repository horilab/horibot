"""카메라 파이의 미리보기 (0048의 5): 출처 검사, 장 메시지의 꼴, 그렸다는 알림만큼만 보내기, 보는 쪽이 없으면 끄기."""

from __future__ import annotations

import asyncio
import json
import socket
import struct
import threading
import time

import numpy as np
import pytest
import simplejpeg
from horibot_bus import api
from websockets.asyncio.client import connect
from websockets.exceptions import InvalidStatus
from websockets.typing import Origin

from horibot_camera import preview
from horibot_camera.preview import Hub, Picture, allowed_origin, frame_message


@pytest.mark.parametrize(
    ("origin", "host", "ok"),
    [
        (None, "hori2.home.example.com", True),  # 브라우저가 아닌 손님
        ("https://hori1.home.example.com", "hori2.home.example.com", True),  # 펜던트 화면
        ("https://hori1.home.example.com", "hori2.home.example.com:443", True),
        ("http://127.0.0.1:5700", "127.0.0.1:5801", True),  # 같은 컴퓨터 (PC 개발, 시험)
        ("http://hori1.home.example.com", "hori2.home.example.com", False),  # https가 아니다
        ("https://evil.example.org", "hori2.home.example.com", False),
        ("https://hori1.home.example.com.evil.org", "hori2.home.example.com", False),
        ("https://home.example.com", "hori2.home.example.com", False),
        ("https://hori1.local", "hori2.local", False),  # 영역이 이름 하나뿐이다
        ("null", "hori2.home.example.com", False),
        ("https://hori1.home.example.com", None, False),
    ],
)
def test_only_pages_of_the_same_home_zone_or_this_computer_may_open_the_preview(
    origin: str | None, host: str | None, ok: bool
) -> None:
    assert allowed_origin(origin, host) is ok


def test_a_frame_message_is_a_length_a_json_head_and_the_jpeg() -> None:
    jpeg = b"\xff\xd8 jpeg \xff\xd9"
    picture = Picture(1796013704071.54, 640, 480, lambda: jpeg)
    message = frame_message(41, picture, picture.jpeg())
    (size,) = struct.unpack(">I", message[:4])
    head = api.CameraFrameMsg.model_validate_json(message[4 : 4 + size])
    assert (head.seq, head.body.width, head.body.height) == (41, 640, 480)
    assert head.body.captured_ms == pytest.approx(1796013704071.5)
    assert abs(head.t - time.time() * 1000) < 5000
    assert message[4 + size :] == jpeg
    assert json.loads(message[4 : 4 + size])["type"] == "camera_frame"


def test_yuyv_is_compressed_from_its_planes_without_turning_it_into_rgb() -> None:
    width, height = 64, 48
    # 왼쪽 반은 어두운 회색, 오른쪽 반은 붉은색 (Y, U, V = 76, 85, 255)
    raw = np.zeros((height, width // 2, 4), dtype=np.uint8)
    raw[:, : width // 4] = (60, 128, 60, 128)
    raw[:, width // 4 :] = (76, 85, 76, 255)
    jpeg = preview.yuyv_jpeg(raw.tobytes(), width, height, quality=95)
    rgb = simplejpeg.decode_jpeg(jpeg)
    assert rgb.shape == (height, width, 3)
    left, right = rgb[24, 8].astype(int), rgb[24, 56].astype(int)
    assert np.all(np.abs(left - 60) < 8), left
    assert right[0] > 200 and right[1] < 40 and right[2] < 40, right


def test_padding_after_the_end_of_a_camera_jpeg_is_cut() -> None:
    assert preview.trim_jpeg(b"\xff\xd8 data \xff\xd9\x00\x00\x00") == b"\xff\xd8 data \xff\xd9"
    assert preview.trim_jpeg(b"\xff\xd8 cut") == b"\xff\xd8 cut"


def test_a_picture_is_compressed_once_however_many_viewers_take_it() -> None:
    calls = []

    def make() -> bytes:
        calls.append(1)
        return b"jpeg"

    picture = Picture(0.0, 2, 2, make)
    threads = [threading.Thread(target=picture.jpeg) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert picture.jpeg() == b"jpeg"
    assert len(calls) == 1


class Counting(preview.FakeSource):
    """켜고 끈 수를 세는 가짜 원천."""

    def __init__(self) -> None:
        super().__init__(width=64, height=48, fps=100.0)
        self.starts = 0
        self.stops = 0

    def start(self, sink: preview.Sink) -> None:
        self.starts += 1
        super().start(sink)

    def stop(self) -> None:
        self.stops += 1
        super().stop()


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


async def frames_within(ws, seconds: float) -> list[api.CameraFrameMsg]:
    """seconds 동안 온 장 머리 (상태 메시지는 건너뛴다)."""
    got: list[api.CameraFrameMsg] = []
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
        try:
            message = await asyncio.wait_for(ws.recv(), left)
        except TimeoutError:
            break
        if isinstance(message, bytes):
            (size,) = struct.unpack(">I", message[:4])
            head = api.CameraFrameMsg.model_validate_json(message[4 : 4 + size])
            assert simplejpeg.decode_jpeg_header(message[4 + size :])[:2] == (48, 64)
            got.append(head)
    return got


def drawn(frame: int) -> str:
    return api.CameraDrawnMsg(seq=0, t=0, body=api.CameraDrawn(frame=frame)).model_dump_json()


def test_the_newest_frame_goes_only_as_fast_as_the_screen_draws_and_the_camera_sleeps_when_alone() -> (
    None
):
    source = Counting()
    port = free_port()

    async def scenario() -> None:
        ready: asyncio.Future[Hub] = asyncio.get_running_loop().create_future()
        server = asyncio.create_task(
            preview.run(
                source, "127.0.0.1", port, started=ready.set_result, idle_off_s=0.3, max_fps=1000
            )
        )
        hub = await ready
        url = f"ws://127.0.0.1:{port}{preview.PATH}"
        async with connect(url, origin=Origin("http://127.0.0.1:5700")) as ws:
            status = api.CameraStatusMsg.model_validate_json(await ws.recv())
            assert status.body.camera == "가짜 카메라"
            # 그렸다는 알림 없이는 둘까지만 온다 (카메라는 초당 100장을 낸다)
            first = await frames_within(ws, 0.5)
            assert len(first) == 2, [f.seq for f in first]
            # 하나를 그리면 하나가 더 온다: 그 사이의 장은 버리고 가장 새 장이다
            await ws.send(drawn(first[0].seq))
            more = await frames_within(ws, 0.3)
            assert len(more) == 1
            assert more[0].body.captured_ms > first[1].body.captured_ms
            # 둘 다 그리면 둘이 더 온다
            await ws.send(drawn(more[0].seq))
            assert len(await frames_within(ws, 0.3)) == 2
            assert (hub.users, hub.running, source.starts) == (1, True, 1)
        # 아무도 없으면 조금 뒤에 카메라를 끈다
        await asyncio.sleep(0.6)
        assert (hub.users, hub.running, source.stops) == (0, False, 1)
        # 다시 붙으면 다시 켠다
        async with connect(url) as ws:
            assert len(await frames_within(ws, 0.5)) == 2
            assert source.starts == 2
        server.cancel()
        with pytest.raises(asyncio.CancelledError):
            await server

    asyncio.run(scenario())


def test_each_viewer_gets_at_most_ten_frames_a_second_even_when_it_draws_fast() -> None:
    port = free_port()

    async def scenario() -> None:
        ready: asyncio.Future[Hub] = asyncio.get_running_loop().create_future()
        server = asyncio.create_task(
            preview.run(Counting(), "127.0.0.1", port, started=ready.set_result)
        )
        await ready
        async with connect(f"ws://127.0.0.1:{port}{preview.PATH}") as ws:
            count = 0
            end = time.monotonic() + 1.5
            while (left := end - time.monotonic()) > 0:
                try:
                    message = await asyncio.wait_for(ws.recv(), left)
                except TimeoutError:
                    break
                if isinstance(message, bytes):
                    (size,) = struct.unpack(">I", message[:4])
                    head = api.CameraFrameMsg.model_validate_json(message[4 : 4 + size])
                    await ws.send(drawn(head.seq))
                    count += 1
            # 카메라는 초당 100장이고 바로 그렸다고 알려도 초당 10장 (1.5초에 15장 남짓)
            assert 12 <= count <= 17, count
        server.cancel()
        with pytest.raises(asyncio.CancelledError):
            await server

    asyncio.run(scenario())


def test_a_viewer_may_choose_up_to_thirty_frames_a_second_in_the_address() -> None:
    assert preview.viewer_gap("/preview?fps=30", 0.1) == pytest.approx(1 / 30)
    assert preview.viewer_gap("/preview", 0.1) == 0.1
    for wrong in ("/preview?fps=31", "/preview?fps=0", "/preview?fps=fast"):
        assert preview.viewer_gap(wrong, 0.1) == 0.1
    port = free_port()

    async def scenario() -> None:
        ready: asyncio.Future[Hub] = asyncio.get_running_loop().create_future()
        server = asyncio.create_task(
            preview.run(Counting(), "127.0.0.1", port, started=ready.set_result)
        )
        await ready
        async with connect(f"ws://127.0.0.1:{port}{preview.PATH}?fps=25") as ws:
            count = 0
            end = time.monotonic() + 1.5
            while (left := end - time.monotonic()) > 0:
                try:
                    message = await asyncio.wait_for(ws.recv(), left)
                except TimeoutError:
                    break
                if isinstance(message, bytes):
                    (size,) = struct.unpack(">I", message[:4])
                    head = api.CameraFrameMsg.model_validate_json(message[4 : 4 + size])
                    await ws.send(drawn(head.seq))
                    count += 1
            # 고른 초당 25장 (1.5초에 37장 남짓). 기본이면 15장 남짓이다
            assert 30 <= count <= 40, count
        server.cancel()
        with pytest.raises(asyncio.CancelledError):
            await server

    asyncio.run(scenario())


def test_pages_from_elsewhere_and_other_paths_are_refused() -> None:
    port = free_port()

    async def scenario() -> None:
        ready: asyncio.Future[Hub] = asyncio.get_running_loop().create_future()
        server = asyncio.create_task(
            preview.run(Counting(), "127.0.0.1", port, started=ready.set_result)
        )
        hub = await ready
        with pytest.raises(InvalidStatus) as refused:
            async with connect(
                f"ws://127.0.0.1:{port}{preview.PATH}", origin=Origin("https://evil.example.org")
            ):
                pass
        assert refused.value.response.status_code == 403
        with pytest.raises(InvalidStatus) as missing:
            async with connect(f"ws://127.0.0.1:{port}/other"):
                pass
        assert missing.value.response.status_code == 404
        # 거절한 연결은 카메라를 켜지 않는다
        assert (hub.users, hub.running) == (0, False)
        server.cancel()
        with pytest.raises(asyncio.CancelledError):
            await server

    asyncio.run(scenario())
