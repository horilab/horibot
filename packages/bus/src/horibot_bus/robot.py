"""로봇 도우미 (docs/decisions/0050-application-path.md): 응용이 버스로 로봇 모듈과 말할 때 지킬 절차를 한 곳에 둔다.

- 뜰 때 판 맞추기 (0046의 9): 로봇 정보의 API 판과 버스 정의 지문이 이 패키지와 같아야 한다. 다르면 `Mismatch`.
- 이벤트는 만들 때부터 구독해 쌓는다: 짧은 명령은 끝 이벤트가 답보다 먼저 와서, 보낸 뒤에 구독하면 놓친다 (0050의 3).
- 상태와 버스 시각은 가장 새것만 둔다.
- 기다리는 상한은 벽시계 [s]다: 멈춘 것을 알아채는 마지막 상한이다. 시뮬레이션이 실시간보다 빠르면 일찍 끝날 뿐 늦게
  끝나지 않는다. 응용의 기다림과 시간 상한은 버스 시각으로 잰다 (0046의 1의 7).
- 한 모듈(`sender`)에 `Robot` 하나를 쓴다: 명령 번호는 보내는 모듈이 매기고, 로봇 모듈이 보낸 모듈과 번호로 끝
  이벤트를 짝짓는다.
- 임대 신호는 따로 된 스레드가 `LEASE_PERIOD_MS`마다 낸다 (게임의 생각과 따로 돈다, 0050의 12). 조종권을 묻기
  전에 내기 시작하고 받지 못하면 멈춘다: 로봇 모듈은 조종권을 준 때부터 1초를 재고 쥐지 않은 모듈의 신호는 버려서,
  답을 받은 뒤에 시작하면 답의 왕복과 스레드 띄우기가 그 1초를 먹는다.
  `close`는 신호를 멈추기만 하고 조종권을 돌려주지 않는다: 죽은 응용과 같아 로봇 모듈이 1초 뒤 팔을 세운다.
  주 스레드가 끝나면 신호를 멈춘다: 구독을 연 채 예외로 죽은 응용은 Zenoh의 콜백 스레드(데몬이 아니다)를 기다리며
  프로세스가 끝나지 않고, 그동안에도 데몬인 신호 스레드는 돈다. 그래서 `Robot`과 세션은 `with`로 쓴다.
  조종권을 받기 전에 판을 맞춘다 (`check`를 부르지 않았으면 `take_control`이 부른다).
- 정지와 사람 확인은 버스가 밀려도 버리지 않고 낸다 (막힘 다루기 Block): 기본은 밀리면 버린다.
"""

import threading
import time
from collections import deque
from collections.abc import Callable
from typing import TypeVar

import zenoh
from pydantic import BaseModel, TypeAdapter, ValidationError

from horibot_bus import bus

EVENT_BUFFER = 4096
"""쌓아 두는 이벤트 수. 넘으면 오래된 것부터 버린다"""

REPLY_TIMEOUT = 30.0
"""명령의 답을 기다리는 상한 [s]: 이동은 컨트롤러가 계획하고 장면과 견준 뒤 답한다 (컨트롤러 클라이언트와 같다)"""

_MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)

_M = TypeVar("_M", bound=BaseModel)


class Mismatch(RuntimeError):
    """로봇 모듈의 판이 이 패키지와 다르다: 응용은 뜨지 않는다 (0046의 9)."""


class Timeout(TimeoutError):
    """기다리던 것이 상한 안에 오지 않았다. 명령의 답을 기다렸으면 `request_id`가 그 명령 번호다: 로봇 모듈이
    그 뒤에 받았을 수 있어(이동이면 움직인다) `wait_done`으로 끝을 볼 수 있고, 같은 명령을 다시 보내면 두 번 갈
    수 있다."""

    def __init__(self, message: str, request_id: int | None = None) -> None:
        super().__init__(message)
        self.request_id = request_id


class Refused(RuntimeError):
    """로봇 모듈이 명령을 받지 않았다 (답의 갈래와 까닭). 장면에 막힌 이동은 `reply.blocked`에 무엇과 몇 mm, 길의
    어디가 있고, 방향 조건에 막힌 이동은 `reply.tilt`에 가장 기운 각과 길의 어디가 있다."""

    def __init__(self, reply: bus.BusReply) -> None:
        super().__init__(f"{reply.code}: {reply.detail or ''}")
        self.reply = reply


class NotDone(RuntimeError):
    """명령을 끝내지 못했다(`failed`: 못 잡음, 보호 정지, 고장, 컨트롤러 끊김) 또는 시작하지 않고 버렸다(`cancelled`)."""

    def __init__(self, event: bus.RequestFailedEvent | bus.RequestCancelledEvent) -> None:
        detail = event.detail if isinstance(event, bus.RequestFailedEvent) else "버렸다"
        super().__init__(f"{event.kind}: {detail}")
        self.event = event


def parse(payload: bytes) -> bus.BusMessage:
    """버스 메시지 하나 (봉투째)."""
    return _MESSAGE.validate_json(payload)


def keys(robot: str) -> dict[str, str]:
    """로봇 이름을 넣은 키 (`horibot_bus.bus.KEYS`의 꼴)."""
    return {name: pattern.replace("{robot}", robot) for name, pattern in bus.KEYS.items()}


class Robot:
    """버스로 로봇 하나와 말한다."""

    def __init__(self, session: zenoh.Session, *, sender: str, robot: str = "horibot") -> None:
        self._session = session
        self.sender = sender
        """봉투의 `sender`: 이 모듈의 이름"""
        self.robot = robot
        self.keys = keys(robot)
        self._changed = threading.Condition()
        # (받은 차례, 이벤트): 차례는 0부터 하나씩 는다 (버린 것까지 센다)
        self._events: deque[tuple[int, bus.RobotEventMsg]] = deque(maxlen=EVENT_BUFFER)
        self._received = 0
        self._state: bus.RobotStateMsg | None = None
        self._clock_ms: int | None = None
        self._send = threading.Lock()
        self._next_id = 1
        self._seq: dict[str, int] = {}
        self._lease_stop: threading.Event | None = None
        self._checked = False
        self._subscribers = [
            session.declare_subscriber(self.keys["events"], self._on_event),
            session.declare_subscriber(self.keys["state"], self._on_state),
            session.declare_subscriber(self.keys["clock"], self._on_clock),
        ]

    def close(self) -> None:
        """임대 신호와 구독을 멈춘다 (세션은 그대로 둔다). 조종권은 돌려주지 않는다."""
        self._stop_lease()
        for subscriber in self._subscribers:
            subscriber.undeclare()
        self._subscribers.clear()

    def __enter__(self) -> "Robot":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    # 받기 (Zenoh의 스레드에서 불린다)

    def _on_event(self, sample: zenoh.Sample) -> None:
        message = _read(sample)
        if isinstance(message, bus.RobotEventMsg):
            with self._changed:
                self._events.append((self._received, message))
                self._received += 1
                self._changed.notify_all()

    def _on_state(self, sample: zenoh.Sample) -> None:
        message = _read(sample)
        if isinstance(message, bus.RobotStateMsg):
            with self._changed:
                self._state = message
                self._changed.notify_all()

    def _on_clock(self, sample: zenoh.Sample) -> None:
        message = _read(sample)
        if isinstance(message, bus.ClockMsg):
            with self._changed:
                self._clock_ms = message.t
                self._changed.notify_all()

    # 로봇 정보와 판 맞추기

    def info(self, timeout: float = 2.0) -> bus.RobotInfo:
        """로봇 정보를 묻는다. 로봇 모듈이 없으면 `Timeout`."""
        for reply in self._session.get(self.keys["info"], timeout=timeout):
            if reply.ok is None:
                continue
            message = _read(reply.ok)
            if isinstance(message, bus.RobotInfoMsg):
                return message.body
        raise Timeout(f"{self.keys['info']}: 로봇 모듈이 {timeout} s 안에 답하지 않았다")

    def check(self, timeout: float = 2.0) -> bus.RobotInfo:
        """판을 맞춘다: API 판과 버스 정의 지문이 이 패키지와 같아야 한다 (0046의 9)."""
        info = self.info(timeout)
        if info.api_version != bus.API_VERSION or info.schema_hash != bus.SCHEMA_HASH:
            raise Mismatch(
                f"로봇 모듈의 판이 다르다: API {info.api_version}, 정의 지문 {info.schema_hash} "
                f"(이 패키지는 {bus.API_VERSION}, {bus.SCHEMA_HASH}). 같은 horibot 판을 쓴다"
            )
        self._checked = True
        return info

    # 상태, 시각, 이벤트

    @property
    def state(self) -> bus.RobotState | None:
        """가장 새 로봇 상태. 아직 없으면 없다."""
        with self._changed:
            return None if self._state is None else self._state.body

    @property
    def clock_ms(self) -> int | None:
        """가장 새 버스 시각 [ms]. 아직 없으면 없다."""
        with self._changed:
            return self._clock_ms

    def events(self, since: int = 0) -> list[bus.RobotEventMsg]:
        """쌓인 이벤트 가운데 `since`번째(받은 차례, `event_count`)부터 (오래된 것부터)."""
        with self._changed:
            return [event for index, event in self._events if index >= since]

    def event_count(self) -> int:
        """지금까지 받은 이벤트 수: `wait_event`와 `events`의 `since`에 준다 (그 뒤에 온 것만 본다)."""
        with self._changed:
            return self._received

    def wait_state(self, match: Callable[[bus.RobotState], bool], timeout: float) -> bus.RobotState:
        """`match`가 참인 상태가 올 때까지 기다린다 (지금 것도 본다)."""
        deadline = time.monotonic() + timeout
        with self._changed:
            while True:
                if self._state is not None and match(self._state.body):
                    return self._state.body
                left = deadline - time.monotonic()
                if left <= 0:
                    raise Timeout(f"{timeout} s 안에 맞는 상태가 오지 않았다")
                self._changed.wait(left)

    def wait_event(
        self,
        match: Callable[[bus.RobotEventMsg], bool],
        timeout: float,
        *,
        since: int = 0,
    ) -> bus.RobotEventMsg:
        """`match`가 참인 이벤트를 기다린다. 쌓인 것 가운데 `since`번째(받은 차례, `event_count`)부터 본다."""
        deadline = time.monotonic() + timeout
        with self._changed:
            while True:
                for index, event in self._events:
                    if index >= since and match(event):
                        return event
                since = self._received
                left = deadline - time.monotonic()
                if left <= 0:
                    raise Timeout(f"{timeout} s 안에 맞는 이벤트가 오지 않았다")
                self._changed.wait(left)

    # 보내기

    def _envelope(
        self, cls: type[_M], key: str, body: object = None, *, id: int | None = None
    ) -> _M:
        """봉투를 채운 메시지. 차례 번호는 키마다 센다. 시각은 버스 시각이고, 아직 모르면 벽시계다."""
        with self._send:
            seq = self._seq.get(key, 0)
            self._seq[key] = seq + 1
        t = self.clock_ms
        fields: dict[str, object] = {
            "sender": self.sender,
            "seq": seq,
            "t": t if t is not None else int(time.time() * 1000),
        }
        if id is not None:
            fields["id"] = id
        if body is not None:
            fields["body"] = body
        return cls.model_validate(fields)

    def _put(self, name: str, cls: type[_M], body: object = None, *, block: bool = False) -> None:
        """흘림 키로 낸다. `block`이면 버스가 밀려도 버리지 않는다 (정지, 사람 확인)."""
        key = self.keys[name]
        message = self._envelope(cls, key, body)
        payload = message.model_dump_json(by_alias=True, exclude_none=True)
        if block:
            self._session.put(
                key, payload, congestion_control=zenoh.CongestionControl.BLOCK, express=True
            )
        else:
            self._session.put(key, payload)

    def request(
        self,
        cls: type[_M],
        body: object = None,
        *,
        key: str = "request",
        timeout: float = REPLY_TIMEOUT,
    ) -> tuple[int, bus.BusReply]:
        """명령을 보내고 답을 기다린다: (명령 번호, 답). 받지 않은 답도 돌려준다."""
        with self._send:
            request_id = self._next_id
            self._next_id += 1
        topic = self.keys[key]
        message = self._envelope(cls, topic, body, id=request_id)
        payload = message.model_dump_json(by_alias=True, exclude_none=True)
        for reply in self._session.get(topic, payload=payload, timeout=timeout):
            if reply.ok is None:
                continue
            answer = _read(reply.ok)
            if isinstance(answer, bus.BusReplyMsg) and answer.id == request_id:
                return request_id, answer.body
        raise Timeout(
            f"{topic}: 로봇 모듈이 {timeout} s 안에 명령 {request_id}에 답하지 않았다", request_id
        )

    def command(
        self,
        cls: type[_M],
        body: object = None,
        *,
        key: str = "request",
        timeout: float = REPLY_TIMEOUT,
    ) -> tuple[int, bus.BusReply]:
        """명령을 보내고 받았는지 본다: 받지 않았으면 `Refused`."""
        request_id, reply = self.request(cls, body, key=key, timeout=timeout)
        if reply.code != bus.ReplyCode.ok:
            raise Refused(reply)
        return request_id, reply

    # 조종권과 임대 (0050의 12)

    def take_control(self, app: str) -> None:
        """조종권을 받고 임대 신호를 낸다. `app`은 응용 자세의 이름 공간이다. 판을 아직 맞추지 않았으면 먼저 맞춘다
        (다르면 `Mismatch`: 다른 판의 메시지는 읽지 못해 끝 이벤트를 기다리다 시간을 넘긴다). 신호는 묻기 전에 내기
        시작하고, 받지 못하면 멈춘다 (맨 위 설명)."""
        if not self._checked:
            self.check()
        started = self._start_lease()
        try:
            self.command(bus.TakeControlMsg, bus.TakeControl(app=app))
        except BaseException:
            if started:
                self._stop_lease()
            raise

    def release_control(self) -> None:
        """조종권을 돌려주고 임대 신호를 멈춘다. 신호는 답을 받은 뒤에 멈춘다: 먼저 멈추면 로봇 모듈의 줄이 바쁠 때
        임대가 끊긴 것으로 보고 팔을 세운다."""
        try:
            self.command(bus.ReleaseControlMsg)
        finally:
            self._stop_lease()

    def _start_lease(self) -> bool:
        """임대 신호를 내기 시작한다. 이미 내고 있으면 거짓이다."""
        if self._lease_stop is not None:
            return False
        stop = threading.Event()
        self._lease_stop = stop
        period = bus.LEASE_PERIOD_MS / 1000
        main = threading.main_thread()

        def beat() -> None:
            while main.is_alive():  # 주 스레드가 끝나면 멈춘다 (맨 위 설명)
                try:
                    self._put("lease", bus.LeaseMsg)
                except zenoh.ZError:
                    return  # 세션이 닫혔다
                if stop.wait(period):
                    return

        threading.Thread(target=beat, name=f"lease-{self.sender}", daemon=True).start()
        return True

    def _stop_lease(self) -> None:
        if self._lease_stop is not None:
            self._lease_stop.set()
            self._lease_stop = None

    # 정지, 사람 확인, 잠금 (0050의 7)

    def stop(self, *, cell: bool = False) -> None:
        """정지 키 (누구나): 로봇 모듈이 잠금을 걸고 팔을 세운다. 조종권이 풀린다. `cell`이면 셀의 모든 로봇."""
        self._stop_lease()
        self._put("cell_stop" if cell else "stop", bus.StopMsg, block=True)

    def confirm(self, by: str, *, cell: bool = False) -> None:
        """사람 확인 키: 사람이 누른 것만 넘긴다 (라우터의 접근 규칙으로 백엔드만 낸다). 컨트롤러는 잠금이 걸린 지
        1초가 지났고 팔이 서 있을 때만 푼다."""
        self._put(
            "cell_confirm" if cell else "confirm", bus.ConfirmMsg, bus.Confirm(by=by), block=True
        )

    def lock(self, reason: str) -> None:
        """사람 확인 잠금을 건다 (조종권 없이): 사람 쪽 신호로만 풀린다."""
        self.command(bus.LockMsg, bus.Lock(reason=reason))

    # 이동, 길, 그리퍼 (0050의 4, 8, 9): 시간이 걸리는 명령은 답이 받았다는 뜻이고 끝은 `wait_done`으로 기다린다

    def move(
        self,
        motion: bus.JointMove | bus.LineMove | bus.WaypointsMove,
        *,
        touch: list[bus.TouchPair] | None = None,
        margins: list[bus.MarginOverride] | None = None,
        precise: bool = False,
        keep: bus.Keep | None = None,
    ) -> tuple[int, bus.MovePlan]:
        """이동을 보낸다: (명령 번호, 계획한 길). 장면이나 컨트롤러, 방향 조건(`keep`, 0055의 2)에 막히면
        `Refused`(갈래 `blocked`). 방향 조건이 있으면 계획의 `tilt`가 길에서 가장 기운 곳이다."""
        body = bus.Move(
            motion=motion, touch=touch or [], margins=margins or [], precise=precise, keep=keep
        )
        request_id, reply = self.command(bus.MoveMsg, body)
        result = reply.result
        assert isinstance(result, bus.MoveResult), reply
        return request_id, result.plan

    def wait_done(self, request_id: int, timeout: float) -> bus.RequestDoneEvent:
        """보낸 명령(이 모듈의 번호)의 끝을 기다린다: 마쳤으면 `done`(지킴이에 걸렸으면 `guard`, 그리퍼면 `grip`).
        끝내지 못했거나 버렸으면 `NotDone`. 이벤트는 만들 때부터 쌓아서 답보다 먼저 온 끝도 본다."""
        ends = (bus.RequestDoneEvent, bus.RequestFailedEvent, bus.RequestCancelledEvent)

        def match(message: bus.RobotEventMsg) -> bool:
            event = message.body
            return (
                isinstance(event, ends)
                and event.module == self.sender
                and event.request == request_id
            )

        event = self.wait_event(match, timeout).body
        if isinstance(event, bus.RequestDoneEvent):
            return event
        assert isinstance(event, bus.RequestFailedEvent | bus.RequestCancelledEvent), event
        raise NotDone(event)

    def path(
        self,
        to: bus.JointsGoal | bus.PoseGoal | bus.NamedGoal,
        *,
        start: bus.JointsGoal | bus.NamedGoal | None = None,
        search: bool = True,
        touch: list[bus.TouchPair] | None = None,
        margins: list[bus.MarginOverride] | None = None,
        precise: bool = False,
        fingers_mm: float | None = None,
        keep: bus.Keep | None = None,
    ) -> tuple[bus.PathAnswer, str | None]:
        """길 찾기(`search`)나 곧은 길(관절 이동) 보기: 움직이지 않고 조종권 없이 묻는다. 시작을 주지 않으면 지금
        자세(줄에 선 이동이 있으면 그 끝)다. 방향 조건(`keep`)이 있으면 찾기는 그 조건을 지키는 손목 꼴 안에서
        찾고, 답의 `tilt`가 가장 기운 곳이다. (답, 지나는 길이 없으면 그 까닭)."""
        fields: dict[str, object] = {
            "to": to,
            "search": search,
            "touch": touch or [],
            "margins": margins or [],
            "precise": precise,
        }
        if start is not None:
            fields["from"] = start
        if fingers_mm is not None:
            fields["fingers_mm"] = fingers_mm
        if keep is not None:
            fields["keep"] = keep
        _, reply = self.command(bus.PathMsg, bus.PathQuery.model_validate(fields))
        result = reply.result
        assert isinstance(result, bus.PathResult), reply
        return result.path, reply.detail

    def ik(
        self,
        pose: bus.Pose,
        *,
        near_deg: list[float] | None = None,
        every: bool = False,
    ) -> list[list[float]]:
        """IK 물음 (0055, UR의 `get_inverse_kin(x, qnear)`): 끝점 자세(셀 좌표계)의 관절 한계 안 해 [°]를 기준
        자세(없으면 지금 자세, 줄에 선 이동이 있으면 그 끝)에 가까운 차례로. 첫 해가 그 기준으로 이동이 쓰는 해다.
        `every`가 거짓이면 가장 가까운 해 하나다. 장면은 보지 않고, 움직이지 않으며 조종권 없이 묻는다. 닿지 않으면
        빈 목록이다."""
        fields: dict[str, object] = {
            "xyz_mm": pose.xyz_mm,
            "quat_xyzw": pose.quat_xyzw,
            "all": every,
        }
        if near_deg is not None:
            fields["near_deg"] = near_deg
        _, reply = self.command(bus.IkMsg, bus.IkQuery.model_validate(fields))
        result = reply.result
        assert isinstance(result, bus.IkResult), reply
        return result.ik.solutions_deg

    def fk(self, q_deg: list[float]) -> bus.Pose:
        """FK 물음 (0055, UR의 `get_forward_kin(q)`): 관절 각 [°]의 끝점 자세(셀 좌표계)를 IK와 같은 기구학으로.
        움직이지 않고 조종권 없이 묻는다."""
        _, reply = self.command(bus.FkMsg, bus.FkQuery(q_deg=list(q_deg)))
        result = reply.result
        assert isinstance(result, bus.FkResult), reply
        return result.fk.pose

    def chain(
        self,
        steps: list[
            bus.ChainMoveStep | bus.ChainFingersStep | bus.ChainAttachStep | bus.ChainDetachStep
        ],
        *,
        start: bus.JointsGoal | bus.NamedGoal | None = None,
        fingers_mm: float | None = None,
    ) -> bus.ChainAnswer:
        """사슬 물음 (0050의 4): 걸음을 차례로, 이동마다 앞 걸음의 끝에서 컨트롤러에 계획만 받고 이동과 같은 장면
        검사로 본다. 움직이지 않고 장면도 바꾸지 않으며 조종권 없이 묻는다. 시작을 주지 않으면 지금 자세(줄에 선 이동이
        있으면 그 끝)와 지금 손가락 폭이다. 첫 막힘에서 멈춘다: 답의 `passed`가 거짓이면 마지막 걸음이 막힌 것이다."""
        fields: dict[str, object] = {"steps": steps}
        if start is not None:
            fields["from"] = start
        if fingers_mm is not None:
            fields["fingers_mm"] = fingers_mm
        _, reply = self.command(bus.ChainMsg, bus.ChainQuery.model_validate(fields))
        result = reply.result
        assert isinstance(result, bus.ChainResult), reply
        return result.chain

    def gripper(
        self, command: bus.GripperOpenCmd | bus.GripperGraspCmd | bus.GripperReleaseCmd
    ) -> int:
        """그리퍼 명령을 보낸다: 명령 번호. 끝은 `wait_done`의 `grip`이고, 못 잡으면 `NotDone`이다."""
        request_id, _ = self.command(bus.GripperMsg, command)
        return request_id

    # 일어나기와 쉬러 보내기 (0050의 10): 탑이 있어도 장면을 피하는 길로 간다. 끝은 `wait_done`

    def wake(self, to: bus.JointsGoal | bus.PoseGoal | bus.NamedGoal | None = None) -> int:
        """일어나기: 쉬는 자세 위로 일어나 장면을 피하는 길로 갈 곳까지 간다 (주지 않으면 준비 자세, 없으면 홈
        자세). 이미 일어나 있으면 갈 곳까지만 간다. 쉬는 자세 위에서 갈 곳까지 길이 없으면 깨우지 않고 `Refused`
        (갈래 `blocked`)다. 명령 번호를 돌려준다."""
        request_id, _ = self.command(bus.WakeMsg, bus.Wake(to=to))
        return request_id

    def rest(self) -> int:
        """쉬러 보내기: 장면을 피하는 길로 쉬는 자세 위까지 간 뒤 앉아 토크를 끈다 (끝은 앉은 뒤). 그리퍼가 물건을
        쥐었으면 받지 않고, 이미 쉬고 있으면 바로 끝난다. 명령 번호를 돌려준다."""
        request_id, _ = self.command(bus.RestMsg)
        return request_id

    # 응용 자세 (0050의 6): 넣기·고치기·지우기는 조종권을 받을 때 댄 응용의 이름 공간(`<응용>/…`)만

    def pose_set(self, name: str, q_deg: list[float] | None = None) -> bus.NamedPose:
        """응용 자세를 넣거나 고친다: 둔 자세. 관절 각을 주지 않으면 지금 자세다."""
        _, reply = self.command(bus.PoseSetMsg, bus.PoseSet(name=name, q_deg=q_deg))
        result = reply.result
        assert isinstance(result, bus.PosesResult) and len(result.poses) == 1, reply
        return result.poses[0]

    def pose_delete(self, name: str) -> None:
        """응용 자세를 지운다."""
        self.command(bus.PoseDeleteMsg, bus.PoseName(name=name))

    def poses(self, app: str | None = None) -> list[bus.NamedPose]:
        """자세 목록 (조종권 없이): 응용을 주면 그 응용의 자세만, 없으면 공통 자세와 모든 응용 자세."""
        _, reply = self.command(bus.PoseListMsg, bus.PoseList(app=app))
        result = reply.result
        assert isinstance(result, bus.PosesResult), reply
        return result.poses

    # 장면 (0050의 5): 임대를 쥔 모듈만 바꾼다. 바꾸면 장면의 지문을 돌려준다

    def _scene(self, cls: type[_M], body: object = None) -> str:
        _, reply = self.command(cls, body, key="scene")
        result = reply.result
        assert isinstance(result, bus.SceneResult), reply
        return result.fingerprint

    def scene_add(self, objects: list[bus.SceneObject]) -> str:
        """물체를 넣는다 (같은 이름은 바꾼다)."""
        return self._scene(bus.SceneAddMsg, bus.SceneAdd(objects=objects))

    def scene_remove(self, names: list[str]) -> str:
        """물체를 뺀다: 이름이나 묶음 이름."""
        return self._scene(bus.SceneRemoveMsg, bus.SceneRemove(names=names))

    def scene_move(self, name: str, pose: bus.Pose) -> str:
        """물체를 옮긴다 (셀 좌표계)."""
        return self._scene(bus.SceneMoveMsg, bus.SceneMove(name=name, pose=pose))

    def scene_group(self, group: str, objects: list[bus.SceneObject]) -> str:
        """묶음을 통째로 바꾼다 (보기 한 번의 결과로 탑 묶음을)."""
        return self._scene(bus.SceneGroupMsg, bus.SceneGroup(group=group, objects=objects))

    def scene_attach(self, name: str, mass_g: float, center_mm: list[float] | None = None) -> str:
        """물체를 도구에 붙인다 (팔이 서 있을 때): 무게는 컨트롤러의 든 짐으로 간다."""
        body = bus.SceneAttach(name=name, robot=self.robot, mass_g=mass_g, center_mm=center_mm)
        return self._scene(bus.SceneAttachMsg, body)

    def scene_detach(self, name: str) -> str:
        """붙인 물체를 지금 자리에 둔다 (팔이 서 있을 때)."""
        return self._scene(bus.SceneDetachMsg, bus.SceneDetach(name=name))

    def scene_clear(self) -> str:
        """장면을 비운다 (붙인 물체도)."""
        return self._scene(bus.SceneClearMsg)

    def scene(self, timeout: float = 2.0) -> bus.SceneState:
        """지금 장면을 묻는다."""
        key = self.keys["scene_state"]
        for reply in self._session.get(key, timeout=timeout):
            if reply.ok is None:
                continue
            message = _read(reply.ok)
            if isinstance(message, bus.SceneMsg):
                return message.body
        raise Timeout(f"{key}: 로봇 모듈이 {timeout} s 안에 답하지 않았다")


def _read(sample: zenoh.Sample) -> bus.BusMessage | None:
    """받은 것을 읽는다. 읽지 못하면 없다 (다른 판의 메시지는 로봇 정보 견주기에서 걸러진다)."""
    try:
        return parse(sample.payload.to_bytes())
    except ValidationError:
        return None
