"""카메라 캘리브레이션 모듈 (docs/decisions/0054-camera-calibration-in-operation.md): 카메라마다 값 묶음을 버스로
내고, 장에서 표적을 찾는다.

- 로봇 정보(`robot/<로봇>/info`)를 구독하고 뜰 때 묻는다. 그 짝(관절 각 보정 지문, 기구학 지문)으로 보관함에서
  카메라마다 묶음을 골라 `calibration/<카메라>/values`로 낸다 (바뀔 때, 물으면 답한다). 짝이 맞지 않으면 쓸 수 없다고
  낸다 (`usable` 거짓과 까닭).
- 모듈 정보(`calibration/info`): 카메라마다 내는 묶음의 지문과 쓸 수 있는지, 짝을 본 로봇 정보.
- 물음(`calibration/request`): `find_target` → 카메라 모듈에 장 하나를 묻고(`horibot_bus.camera`) 보드의 칸 모서리를
  찾아 답한다. 묻고 답한 것은 `calibration/record`로 낸다. 물음은 뒤 스레드가 하나씩 푼다: 장을 기다리는 동안 다른
  물음과 흘림을 막지 않는다.
- 판 폴더의 자리(`record`)를 받으면 낸 묶음을 거기에 쓴다 (`<카메라>-<지문>.json`, jenga 0003의 6의 `settings/`).
"""

from __future__ import annotations

import queue
import subprocess
import threading
import time
from importlib import metadata
from pathlib import Path
from typing import Any

import zenoh
from horibot_bus import bus
from horibot_bus.calibration import values_key
from horibot_bus.camera import Camera, CameraError, CameraTimeout
from pydantic import TypeAdapter, ValidationError

from horibot_camera_calibration.find import NotAnImage, find_board, image_of
from horibot_camera_calibration.store import Store

_MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)

SENDER = "calibration-module"
CAMERAS = ("wrist", "cell")
ASK_ROBOT_S = 2.0  # 뜰 때 로봇 정보를 묻는 기다림


def module_label() -> str:
    """프로그램과 커밋 (기록에 남긴다)."""
    label = f"horibot-camera-calibration {metadata.version('horibot-camera-calibration')}"
    try:
        commit = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=Path(__file__).parent,
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        commit = ""
    return f"{label} ({commit})" if commit else label


class CalibrationModule:
    """캘리브레이션 모듈 하나. `start`로 돌고 `close`로 멈춘다."""

    def __init__(
        self,
        session: zenoh.Session,
        store: Store,
        *,
        robot: str = "horibot",
        cameras: tuple[str, ...] | list[str] = CAMERAS,
        record: Path | None = None,
    ) -> None:
        self.store = store
        self.robot = robot
        self.cameras = list(cameras)
        self.record = record
        self.sender = SENDER
        self._session = session
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._seq: dict[str, int] = {}
        self._robot: bus.RobotPair | None = None
        self._values: dict[str, bus.CameraValues | None] = {}
        self._reasons: dict[str, str | None] = {}
        self._info: bus.CalibrationInfo | None = None
        self._requests: queue.Queue[zenoh.Query | None] = queue.Queue()
        self._camera_clients: dict[str, Camera] = {}
        self._written: set[str] = set()
        self._label = module_label()
        self._declared: list[Any] = []
        self._worker: threading.Thread | None = None

    # 띄우기와 멈추기

    def start(self) -> None:
        s = self._session
        info_key = bus.KEYS["info"].replace("{robot}", self.robot)
        self._declared = [
            s.declare_subscriber(info_key, self._on_robot_info),
            s.declare_queryable(bus.KEYS["calibration_info"], self._on_info_query),
            s.declare_queryable(bus.KEYS["calibration_request"], self._on_request),
        ]
        for camera in self.cameras:
            self._declared.append(
                s.declare_queryable(
                    values_key(camera), lambda query, c=camera: self._on_values_query(query, c)
                )
            )
        self._worker = threading.Thread(target=self._work, name="calibration-requests", daemon=True)
        self._worker.start()
        self._update()
        for reply in s.get(info_key, timeout=ASK_ROBOT_S):
            if reply.ok is not None:
                self._take_robot_info(reply.ok.payload.to_bytes())

    def close(self) -> None:
        self._requests.put(None)
        if self._worker is not None:
            self._worker.join(10)
        for declared in self._declared:
            declared.undeclare()
        self._declared = []

    def __enter__(self) -> CalibrationModule:
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # 로봇 정보와 묶음 고르기

    def _on_robot_info(self, sample: zenoh.Sample) -> None:
        self._take_robot_info(sample.payload.to_bytes())

    def _take_robot_info(self, raw: bytes) -> None:
        try:
            message = _MESSAGE.validate_json(raw)
        except ValidationError:
            return
        if not isinstance(message, bus.RobotInfoMsg) or message.body.controller is None:
            return
        controller = message.body.controller
        robot = bus.RobotPair(
            robot=message.body.robot,
            backend=controller.backend,
            pair=bus.ValuesPair(
                calibration_hash=controller.calibration_hash,
                kinematics_hash=controller.kinematics_hash,
            ),
        )
        with self._lock:
            if robot == self._robot:
                return
            self._robot = robot
        self._update()

    def _update(self) -> None:
        """카메라마다 묶음을 다시 고르고, 바뀐 것을 낸다."""
        with self._lock:
            robot = self._robot
        for camera in self.cameras:
            choice = self.store.choose(
                camera,
                None if robot is None else robot.pair,
                None if robot is None else robot.backend,
            )
            with self._lock:
                old = self._values.get(camera)
                self._values[camera] = choice.values
                self._reasons[camera] = choice.reason
            if choice.values is not None and choice.values != old:
                self._put(values_key(camera), "camera_values", choice.values)
                self._write(choice.values)
        info = self.info()
        with self._lock:
            if info == self._info:
                return
            self._info = info
        self._put(bus.KEYS["calibration_info"], "calibration_info", info)

    def info(self) -> bus.CalibrationInfo:
        with self._lock:
            cameras = [
                bus.CameraUse(
                    camera=camera,
                    values=None
                    if self._values.get(camera) is None
                    else self._values[camera].fingerprint,  # type: ignore[union-attr]
                    usable=self._values.get(camera) is not None
                    and self._reasons.get(camera) is None,
                    reason=self._reasons.get(camera),
                )
                for camera in self.cameras
            ]
            robot = self._robot
        return bus.CalibrationInfo(
            state=bus.CalibrationState.idle,
            cameras=cameras,
            robot=robot,
            store=str(self.store.folder),
            api_version=bus.API_VERSION,
            schema_hash=bus.SCHEMA_HASH,
            module=self._label,
        )

    def values(self, camera: str) -> bus.CameraValues | None:
        with self._lock:
            return self._values.get(camera)

    def _write(self, values: bus.CameraValues) -> None:
        """판 폴더에 그 판에 낸 묶음을 쓴다 (지문마다 한 번)."""
        if self.record is None or values.fingerprint in self._written:
            return
        self.record.mkdir(parents=True, exist_ok=True)
        path = self.record / f"{values.camera}-{values.fingerprint}.json"
        path.write_text(
            values.model_dump_json(by_alias=True, exclude_none=True, indent=1) + "\n",
            encoding="utf-8",
            newline="\n",
        )
        self._written.add(values.fingerprint)

    # 내기

    def _envelope(self, key: str, kind: str, body: Any, *, id: int | None = None) -> str:
        with self._send_lock:
            seq = self._seq.get(key, 0)
            self._seq[key] = seq + 1
        fields: dict[str, Any] = {
            "sender": self.sender,
            "seq": seq,
            "t": int(time.time() * 1000),
            "type": kind,
            "body": body,
        }
        if id is not None:
            fields["id"] = id
        return _MESSAGE.validate_python(fields).model_dump_json(by_alias=True, exclude_none=True)

    def _put(self, key: str, kind: str, body: Any) -> None:
        self._session.put(key, self._envelope(key, kind, body))

    def _on_info_query(self, query: zenoh.Query) -> None:
        with self._lock:
            info = self._info
        if info is not None:
            key = bus.KEYS["calibration_info"]
            query.reply(key, self._envelope(key, "calibration_info", info))
        query.drop()

    def _on_values_query(self, query: zenoh.Query, camera: str) -> None:
        values = self.values(camera)
        if values is not None:
            key = values_key(camera)
            query.reply(key, self._envelope(key, "camera_values", values))
        query.drop()

    # 물음

    def _on_request(self, query: zenoh.Query) -> None:
        self._requests.put(query)

    def _work(self) -> None:
        while True:
            query = self._requests.get()
            if query is None:
                return
            try:
                self._answer(query)
            finally:
                query.drop()

    def _answer(self, query: zenoh.Query) -> None:
        key = bus.KEYS["calibration_request"]
        try:
            message = _MESSAGE.validate_json(
                b"" if query.payload is None else query.payload.to_bytes()
            )
        except ValidationError as error:
            reply = bus.CalibrationReply(
                code=bus.ReplyCode.bad_value,
                detail=f"물음을 읽지 못했다: {error.errors()[0]['msg']}",
            )
            query.reply(key, self._envelope(key, "calibration_reply", reply))
            return
        if not isinstance(message, bus.FindTargetMsg):
            reply = bus.CalibrationReply(
                code=bus.ReplyCode.bad_value, detail=f"이 키에서 받지 않는 물음: {message.type}"
            )
            query.reply(key, self._envelope(key, "calibration_reply", reply, id=message.id))
            return
        reply = self.find_target(message.body)
        query.reply(key, self._envelope(key, "calibration_reply", reply, id=message.id))
        record = bus.CalibrationRecord(
            key=key, request=message, reply=reply, reply_t=int(time.time() * 1000)
        )
        self._put(bus.KEYS["calibration_record"], "calibration_record", record)

    def _camera(self, camera: str) -> Camera:
        if camera not in self._camera_clients:
            self._camera_clients[camera] = Camera(self._session, camera, sender=self.sender)
        return self._camera_clients[camera]

    def find_target(self, ask: bus.FindTarget) -> bus.CalibrationReply:
        """카메라 모듈에 장 하나를 물어 보드의 칸 모서리를 찾는다."""
        if ask.camera not in self.cameras:
            return bus.CalibrationReply(
                code=bus.ReplyCode.bad_value, detail=f"모르는 카메라: {ask.camera}"
            )
        stream = ask.stream or "color"
        try:
            frames = self._camera(ask.camera).frames(
                1,
                after_ms=ask.after_ms,
                streams=[stream],
                exposure=ask.exposure,
                timeout_ms=ask.timeout_ms,
                tag=ask.tag,
            )
        except CameraError as error:
            return bus.CalibrationReply(
                code=bus.ReplyCode.failed,
                detail=f"장을 받지 못했다: {error.reply.detail or error.reply.code}",
            )
        except CameraTimeout as error:
            return bus.CalibrationReply(
                code=bus.ReplyCode.failed, detail=f"카메라 모듈이 답하지 않았다: {error}"
            )
        if not frames or stream not in frames[0].planes:
            return bus.CalibrationReply(
                code=bus.ReplyCode.failed, detail=f"{stream} 흐름이 오지 않았다"
            )
        frame = frames[0]
        plane = frame.planes[stream]
        try:
            image = image_of(plane)
        except NotAnImage as error:
            return bus.CalibrationReply(code=bus.ReplyCode.bad_value, detail=str(error))
        ids, pixels = find_board(image)
        return bus.CalibrationReply(
            code=bus.ReplyCode.ok,
            target=bus.TargetSeen(
                target=ask.target or bus.TargetKind.board,
                camera=ask.camera,
                frame=frame.frame,
                captured_ms=frame.captured_ms,
                mode=plane.head.mode,
                stream=stream,
                width=plane.head.width,
                height=plane.head.height,
                ids=ids,
                pixels=pixels,
            ),
        )
