"""카메라 캘리브레이션 모듈을 버스로 (0054): 임시 라우터에 띄우고, 로봇 정보의 짝에 따라 묶음을 내는지, 카메라 모듈에
장을 물어 보드를 찾는지 본다. 카메라 모듈 자리는 장 묻기에 답하는 가짜다."""

import json
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path

import cv2
import numpy as np
import pytest
import zenoh
from horibot_bus import bus
from horibot_bus.camera import Plane, pack
from horibot_bus.session import config
from numpy.typing import NDArray
from pydantic import TypeAdapter

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.find import find_board, image_of
from horibot_camera_calibration.module import CalibrationModule
from horibot_camera_calibration.store import Store

REPO = Path(__file__).resolve().parents[3]
MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)
BOARD_PHOTOS = REPO / "records" / "camera" / "2026-12-03_222653_d405-view-hori2"
# 12-03 보드 사진: 모서리 24개가 다 보이는 장 둘, 10개만 보이는 장 하나
PHOTOS = ("1796305110306_color.jpg", "1796305042981_color.jpg", "1796304852409_color.jpg")


# 레포의 처음 값과 짝인 컨트롤러 값
PAIR: dict[str, str] = json.loads(
    (REPO / "data" / "wrist-camera.json").read_text(encoding="utf-8")
)["pair"]


def robot_info(calibration_hash: str = PAIR["calibration_hash"], backend: str = "real") -> str:
    message = json.loads((REPO / "schema/examples/bus/42_info.json").read_text(encoding="utf-8"))
    message["body"]["controller"].update(
        calibration_hash=calibration_hash,
        kinematics_hash=PAIR["kinematics_hash"],
        backend=backend,
    )
    return json.dumps(message)


def wait_until(condition: Callable[[], bool], seconds: float = 3.0) -> bool:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return condition()


@pytest.fixture
def module(router: str, tmp_path: Path) -> Iterator[CalibrationModule]:
    session = zenoh.open(config(connect=router))
    calibration = CalibrationModule(
        session, Store(tmp_path / "store"), record=tmp_path / "run" / "settings" / "calibration"
    )
    calibration.start()
    yield calibration
    calibration.close()
    session.close()


def ask(client: zenoh.Session, key: str, payload: str | None = None) -> list[bus.BusMessage]:
    got = []
    for reply in client.get(key, payload=payload, timeout=10.0):
        if reply.ok is not None:
            got.append(MESSAGE.validate_json(reply.ok.payload.to_bytes()))
    return got


def test_values_follow_the_controller_pair(
    module: CalibrationModule, client: zenoh.Session, tmp_path: Path
) -> None:
    [info] = ask(client, "calibration/info")
    assert isinstance(info, bus.CalibrationInfoMsg) and info.body.robot is None
    assert not any(use.usable for use in info.body.cameras), "로봇 정보를 모르면 쓰지 않는다"
    updates: list[bus.CameraValues] = []
    sub = client.declare_subscriber(
        "calibration/wrist/values",
        lambda s: updates.append(
            bus.CameraValuesMsg.model_validate_json(s.payload.to_bytes()).body
        ),
    )
    client.put("robot/horibot/info", robot_info())
    assert wait_until(lambda: bool(updates) and updates[-1].usable)
    [values] = ask(client, "calibration/wrist/values")
    assert isinstance(values, bus.CameraValuesMsg) and values.body.usable
    assert values.body.pair.calibration_hash == PAIR["calibration_hash"]
    [info] = ask(client, "calibration/info")
    assert isinstance(info, bus.CalibrationInfoMsg)
    uses = {use.camera: use for use in info.body.cameras}
    assert uses["wrist"].usable and uses["wrist"].values == values.body.fingerprint
    assert not uses["cell"].usable and uses["cell"].values is None
    # 컨트롤러의 보정이 바뀌면 그 묶음을 쓰지 않는다
    client.put("robot/horibot/info", robot_info("deadbeef"))
    assert wait_until(lambda: not updates[-1].usable)
    assert updates[-1].reason is not None and "deadbeef" in updates[-1].reason
    client.put("robot/horibot/info", robot_info())
    assert wait_until(lambda: updates[-1].usable)
    sub.undeclare()
    written = list((tmp_path / "run" / "settings" / "calibration").glob("wrist-*.json"))
    assert [p.name for p in written] == [f"wrist-{values.body.fingerprint}.json"], (
        "판 폴더에 낸 묶음을 한 번 쓴다"
    )


class FakeCamera:
    """카메라 모듈 자리: 장 묻기에 준 사진을 흐름 하나로 답한다."""

    def __init__(self, session: zenoh.Session, plane: bus.PlaneHead, data: bytes) -> None:
        self.plane = plane
        self.data = data
        self.asked: list[bus.FramesQuery] = []
        self._queryable = session.declare_queryable("camera/wrist/frames", self._on_frames)

    def _on_frames(self, query: zenoh.Query) -> None:
        assert query.payload is not None
        request = MESSAGE.validate_json(query.payload.to_bytes())
        assert isinstance(request, bus.FramesMsg)
        self.asked.append(request.body)
        head = bus.PlaneMsg(
            sender="camera-module/wrist",
            id=request.id,
            seq=0,
            t=int(time.time() * 1000),
            body=self.plane,
        )
        query.reply("camera/wrist/frames", pack(head.model_dump_json(exclude_none=True), self.data))
        query.drop()

    def close(self) -> None:
        self._queryable.undeclare()


def plane_head(fmt: bus.PixelFormat, width: int, height: int, size: int) -> bus.PlaneHead:
    return bus.PlaneHead(
        frame=7,
        index=0,
        stream="color",
        format=fmt,
        width=width,
        height=height,
        bytes=size,
        captured_ms=time.time() * 1000,
        mode="1280x720@5+ir",
    )


def find(client: zenoh.Session, body: dict, request_id: int = 3) -> bus.CalibrationReplyMsg:
    message = {
        "sender": "test",
        "id": request_id,
        "seq": 0,
        "t": 0,
        "type": "find_target",
        "body": body,
    }
    [reply] = ask(client, "calibration/request", json.dumps(message))
    assert isinstance(reply, bus.CalibrationReplyMsg) and reply.id == request_id
    return reply


def test_find_target_asks_the_camera_and_finds_the_board(
    module: CalibrationModule, client: zenoh.Session
) -> None:
    image = np.asarray(cv2.cvtColor(Board().image(), cv2.COLOR_GRAY2BGR), dtype=np.uint8)
    h, w = image.shape[:2]
    camera = FakeCamera(
        client, plane_head(bus.PixelFormat.bgr8, w, h, image.nbytes), image.tobytes()
    )
    records: list[bus.CalibrationRecord] = []
    sub = client.declare_subscriber(
        "calibration/record",
        lambda s: records.append(
            bus.CalibrationRecordMsg.model_validate_json(s.payload.to_bytes()).body
        ),
    )
    try:
        reply = find(client, {"camera": "wrist", "tag": "board-1", "exposure": {"kind": "settled"}})
        assert reply.body.code == bus.ReplyCode.ok and reply.body.target is not None
        seen = reply.body.target
        ids, pixels = find_board(image)
        assert len(ids) == 24 and seen.ids == ids and seen.pixels == pixels
        assert (seen.frame, seen.width, seen.height, seen.stream) == (7, w, h, "color")
        asked = camera.asked[-1]
        assert asked.count == 1 and asked.streams == ["color"] and asked.tag == "board-1"
        assert isinstance(asked.exposure, bus.ExposureSettled)
        assert wait_until(lambda: bool(records))
        assert records[0].key == "calibration/request" and records[0].reply.code == bus.ReplyCode.ok
        # 모르는 카메라, 깊이 흐름은 받지 않는다
        assert find(client, {"camera": "elbow"}).body.code == bus.ReplyCode.bad_value
        camera.plane = camera.plane.model_copy(
            update={"format": bus.PixelFormat.z16, "stream": "depth"}
        )
        assert (
            find(client, {"camera": "wrist", "stream": "depth"}).body.code
            == bus.ReplyCode.bad_value
        )
    finally:
        sub.undeclare()
        camera.close()


def test_find_target_without_a_camera_module_fails_in_time(
    module: CalibrationModule, client: zenoh.Session
) -> None:
    started = time.monotonic()
    reply = find(client, {"camera": "wrist", "timeout_ms": 300})
    assert reply.body.code == bus.ReplyCode.failed and reply.body.target is None
    assert time.monotonic() - started < 6.0


def yuyv_of(gray: NDArray[np.uint8]) -> bytes:
    """회색 사진을 YUYV로 (U = V = 128)."""
    packed = np.full((gray.shape[0], gray.shape[1], 2), 128, dtype=np.uint8)
    packed[:, :, 0] = gray
    return packed.tobytes()


def test_yuyv_and_uyvy_become_the_same_picture() -> None:
    gray = np.asarray(Board().image(), dtype=np.uint8)
    h, w = gray.shape
    yuyv = yuyv_of(gray)
    uyvy = np.frombuffer(yuyv, dtype=np.uint8).reshape(h, w, 2)[:, :, ::-1].tobytes()
    expected = find_board(np.asarray(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), dtype=np.uint8))
    for fmt, data in ((bus.PixelFormat.yuyv, yuyv), (bus.PixelFormat.uyvy, uyvy)):
        image = image_of(Plane(plane_head(fmt, w, h, len(data)), memoryview(data)))
        assert image.shape == (h, w, 3)
        assert np.abs(image.astype(int) - gray[:, :, None]).max() <= 2
        assert find_board(image) == expected


@pytest.mark.skipif(not BOARD_PHOTOS.is_dir(), reason="12-03 보드 사진 기록이 이 PC에 없다")
def test_find_target_gives_the_corners_of_the_current_tool(
    module: CalibrationModule, client: zenoh.Session
) -> None:
    """12-03 판의 컬러 JPEG를 셀 카메라처럼 JPEG 흐름으로 내면, 지금 도구(wrist.board_view)가 파일에서 찾는 것과 같다."""
    camera: FakeCamera | None = None
    try:
        for name in PHOTOS:
            data = (BOARD_PHOTOS / name).read_bytes()
            plane = plane_head(bus.PixelFormat.jpeg, 1280, 720, len(data))
            if camera is None:
                camera = FakeCamera(client, plane, data)
            camera.plane, camera.data = plane, data
            reply = find(client, {"camera": "wrist"})
            assert reply.body.target is not None, name
            image = cv2.imread(str(BOARD_PHOTOS / name), cv2.IMREAD_COLOR)
            ids, pixels = Board().detect(np.asarray(image, dtype=np.uint8))
            assert reply.body.target.ids == [int(i) for i in ids], name
            assert np.abs(np.asarray(reply.body.target.pixels) - pixels).max() == 0, name
    finally:
        if camera is not None:
            camera.close()


def test_requests_run_on_their_own_thread(module: CalibrationModule) -> None:
    names = {t.name for t in threading.enumerate()}
    assert "calibration-requests" in names
