# 뽑은 파일이다. 고치지 않는다: 원본은 crates/api이고, `uv run tools/api_types.py`로 다시 만든다.
# 봉투는 타입 별칭이라 pydantic.TypeAdapter로 읽고 쓴다. 쓸 때는 exclude_none=True로 없는 칸을 뺀다.

from __future__ import annotations

from enum import StrEnum
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field


class TakeControlMsg(BaseModel):
    """
    조종권 받기
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["take_control"] = "take_control"


class ReleaseControlMsg(BaseModel):
    """
    조종권 돌려주기
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["release_control"] = "release_control"


class WakeMsg(BaseModel):
    """
    일어나기: 점검하고 토크를 켜서 쉬는 자세에서 홈 자세로 간다 (0044의 1). 설치 설정에 준비 자세가 있으면 준비
    자세로 간다 (0047의 7)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["wake"] = "wake"


class WakeAboveMsg(BaseModel):
    """
    쉬는 자세 위로 일어나기 (0050의 10): 일어나기처럼 점검하고 토크를 켠 뒤, 쉬는 자세 위까지만 J2를 세우고 선다.
    쉬는 자세에 앉아 있을 때만 받는다 (관절마다 앉는 폭 안). 로봇 모듈이 그 뒤 장면을 피하는 길로 데려간다: 그래서
    탑 높이에 상한을 두지 않는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["wake_above"] = "wake_above"


class RestMsg(BaseModel):
    """
    쉬러 가기: 쉬는 자세로 가는 길을 골라 앉은 뒤 토크를 끈다 (0044의 1)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["rest"] = "rest"


class ShutdownMsg(BaseModel):
    """
    파이 끄기: 쉬러 가서 토크를 끄고, 기록을 닫아 올린 뒤 컨트롤러 파이를 끈다 (0044의 1)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["shutdown"] = "shutdown"


class RecoverMsg(BaseModel):
    """
    사람 확인: 보호 정지나 고장의 까닭을 본 뒤 준비로 돌린다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["recover"] = "recover"


class PauseMsg(BaseModel):
    """
    멈춤: 감속해 서고 줄은 그대로 둔다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["pause"] = "pause"


class ResumeMsg(BaseModel):
    """
    멈춘 줄을 이어서 간다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["resume"] = "resume"


class StopMsg(BaseModel):
    """
    정지: 감속해 서고 줄을 비운다. 조종권 없이 누구나 한다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["stop"] = "stop"


class ClearQueueMsg(BaseModel):
    """
    줄 비우기: 아직 시작하지 않은 명령을 버린다 (도는 명령은 끝까지 간다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["clear_queue"] = "clear_queue"


class PingMsg(BaseModel):
    """
    핑: 번호를 주면 API 서버가 바로 답한다. 답의 봉투 `t`가 컨트롤러 시계라서, 화면이 왕복 시간과 컨트롤러 시계를
    어림한다 (0048의 8)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["ping"] = "ping"


class NotePoseMsg(BaseModel):
    """
    자세 적어 두기: 지금 관절 각과 끝점을 기록에 남기고 적어 둠 이벤트로 알린다 (0048의 4). 움직이지 않으므로
    조종권 없이 받는다. 관절 각을 다 읽지 못했으면 받지 않는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["note_pose"] = "note_pose"


class RobotModelMsg(BaseModel):
    """
    로봇 모델 받기: 답의 결과(robot_model)에 로봇 모델 파일(`horibot-controller model`이 쓰는 것)과 같은 값이
    온다 (0050의 1). 로봇 모듈이 장면 검사와 길 찾기에 쓴다. 움직이지 않으므로 조종권 없이 받는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["robot_model"] = "robot_model"


class UnlockMsg(BaseModel):
    """
    사람 확인 잠금 풀기: 사람 쪽(펜던트의 확인, 명령 줄 도구)만 한다. 잠금이 걸려 있고, 팔이 서 있고, 건 지 1초가
    지났을 때만 푼다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["unlock"] = "unlock"


class ClientKind(StrEnum):
    """
    손님 종류. 게임패드와 순서 파일은 컨트롤러 안의 손님이다 (0023의 9).
    """

    pendant = "pendant"
    """
    펜던트 화면 (폰, PC 브라우저)
    """
    gamepad = "gamepad"
    """
    게임패드 (컨트롤러 파이에 꽂는다)
    """
    robot_module = "robot_module"
    """
    로봇 모듈: 응용은 이 모듈에 버스로 붙는다 (0046)
    """
    script = "script"
    """
    순서 파일
    """
    tool = "tool"
    """
    명령 줄 도구
    """
    test = "test"
    """
    시험
    """


class Subscribe(BaseModel):
    """
    받을 상태의 주기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    state_hz: float
    """
    상태를 받는 주기 [Hz]. 0이면 받지 않는다. 실행 루프 주기보다 크면 실행 루프 주기다
    """


class Enable(BaseModel):
    """
    허용 신호.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    held: bool
    """
    누르고 있다. 뗄 때 거짓을 한 번 보낸다
    """


class Mode(StrEnum):
    """
    모드 (0023의 3).
    """

    manual = "manual"
    """
    수동: 펜던트로 누르는 동안만 움직이고 속도 상한이 있다. 켤 때와 보호 정지 뒤에는 수동이다
    """
    auto = "auto"
    """
    자동: 응용과 프로그램
    """


class JointsTarget(BaseModel):
    """
    관절 각
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["joints"] = "joints"
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°], J1 ~ J6
    """


class PoseTarget(BaseModel):
    """
    끝점 자세 (베이스 좌표계). 관절 이동은 앞 자세에 가장 가까운 IK 해로 간다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["pose"] = "pose"
    xyz_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    자리 [mm]
    """
    quat_xyzw: Annotated[list[float], Field(max_length=4, min_length=4)]
    """
    방향: 단위 사원수 (x, y, z, w)
    """


class NamedTarget(BaseModel):
    """
    이름 붙은 자세 (홈 자세 같은 것. 이름 목록은 인사의 답에 온다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["named"] = "named"
    name: str
    """
    자세 이름
    """


class Frame(StrEnum):
    """
    좌표계.
    """

    base = "base"
    """
    베이스 좌표계
    """
    tool = "tool"
    """
    도구 좌표계 (끝점)
    """


class GuardHold(BaseModel):
    """
    선 자리에서 버틴다. 처짐 보정은 멈춘다: 더 밀지 않는다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["hold"] = "hold"


class GuardRetreat(BaseModel):
    """
    들어온 길로 이만큼 물러나 선다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["retreat"] = "retreat"
    distance_mm: float
    """
    물러날 거리 [mm]
    """


class GripperOpen(BaseModel):
    """
    그리퍼 열기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    width_mm: float | None = None
    """
    열림 폭 [mm]. 없으면 다 연다
    """
    queued: bool
    """
    줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    """


class GripperGrasp(BaseModel):
    """
    그리퍼로 잡기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    width_mm: float
    """
    이 폭을 향해 간다 [mm]. 그 전에 막혀 서면 잡은 것이고, 이 폭에 닿으면 못 잡은 것이다 (줄에 세웠으면 줄을
    멈춘다)
    """
    outward: bool | None = None
    """
    벌려 잡기: 넓히는 쪽으로 간다 (블록 홈에 손가락을 넣고 벌린다). 없거나 거짓이면 닫아 잡는다. 시작할 때의
    폭에서 보아 가는 쪽이 맞지 않으면 시작하지 않는다
    """
    queued: bool
    """
    줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    """


class GripperRelease(BaseModel):
    """
    쥔 것 풀기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    width_mm: float | None = None
    """
    풀어 갈 폭 [mm]: 잡은 폭에서 반대쪽이어야 한다. 없으면 잡은 폭에서 로봇 설정의 풀기 거리(`[gripper]
    release_mm`)만큼 반대로 간다
    """
    queued: bool
    """
    줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    """


class SetSpeed(BaseModel):
    """
    속도 비율.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    percent: float
    """
    모든 이동과 조그의 빠르기에 곱한다 [%] (1 ~ 100)
    """


class JogKind(StrEnum):
    """
    조그 종류 (0043).
    """

    joint = "joint"
    """
    관절마다
    """
    cartesian = "cartesian"
    """
    끝점을 곧게 옮기고 돌린다
    """


class JogFrame(StrEnum):
    """
    직교 조그의 기준 (0043).
    """

    base = "base"
    """
    사람이 선 자리에서 본 방향 (설치 설정의 `[operator]`)
    """
    tool = "tool"
    """
    도구의 축
    """


class JogSpeed(StrEnum):
    """
    이동의 빠르기 단. 값은 로봇 설정의 `[jog] speeds`다.
    """

    slow = "slow"
    normal = "normal"
    fast = "fast"


class StepSize(StrEnum):
    """
    정밀의 걸음 단. 값은 로봇 설정의 `[jog] steps`다.
    """

    small = "small"
    medium = "medium"
    large = "large"


type QDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


class WaypointsPlan(BaseModel):
    """
    경유 자세 묶음: 관절 이동을 차례로 잇는다. `blend_mm`이 0이면 경유 자세마다 서고, 0보다 크면 모서리에서 앞뒤
    이동을 겹쳐 서지 않고 지난다 (끝 자세에서만 선다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["waypoints"] = "waypoints"
    q_deg: list[QDegItem]
    """
    경유 자세와 끝 자세 [°]
    """
    speed_percent: float | None = None
    """
    빠르기 [%] (1 ~ 100). 없으면 100
    """
    accel_percent: float | None = None
    """
    가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
    """
    blend_mm: float | None = None
    """
    모서리에서 겹치는 거리 [mm] (0 ~ 100, 0033의 블렌드): 안쪽 경유 자세마다 뒤 관절 이동을 앞 이동이 끝나기
    전에 시작해 더하고, 꺾인 길에서 팔이 벗어나는 양이 이 값 안인 가장 긴 겹침을 쓴다. 이웃한 토막 길이의 절반으로
    줄이고, 겹친 자리에서 관절 한계를 넘으면 겹침을 줄이며 맞는 겹침이 없으면 그 경유 자세에서 선다. 없으면 0
    """


class RunPlan(BaseModel):
    """
    계획 실행.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    plan: Annotated[int, Field(ge=0)]
    """
    계획만 받기의 답에 온 계획 번호
    """


class PoseSet(BaseModel):
    """
    응용 자세 넣기·고치기 (docs/decisions/0050-application-path.md의 6).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    이름: `<응용>/<자세>` (예: `jenga/대기`, `jenga/쌓기/05/+1`). 응용 이름은 `/`를 쓰지 않으므로(소문자, 숫자,
    `-`, `_`) 첫 `/` 앞이 응용이고, 자세는 `/`로 나눈 여러 마디여도 된다. 빈 마디(앞뒤의 `/`, `//`)와 앞뒤가
    빈칸인 마디는 받지 않는다. 128자까지
    """
    q_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    관절 각 [°] (관절 각 보정이 든 실제 관절 각). 없으면 지금 자세 (토크가 켜졌으면 실행 루프의 목표, 꺼졌으면
    서보가 읽은 각)
    """


class PoseName(BaseModel):
    """
    자세 이름 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    이름: 응용 자세는 `<응용>/<자세>` (첫 `/` 앞이 응용, 자세는 여러 마디여도 된다)
    """


class PoseList(BaseModel):
    """
    자세 목록 묻기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    app: str | None = None
    """
    이 응용의 자세만. 없으면 공통 자세와 모든 응용 자세
    """


class Lock(BaseModel):
    """
    사람 확인 잠금 걸기 (docs/decisions/0050-application-path.md의 7). 컨트롤러 API와 버스가 같이 쓴다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    reason: str
    """
    거는 까닭 (사람이 읽는 글: "사람 차례", "블록 채우기"). 펜던트와 화면에 보인다
    """


class Confirm(BaseModel):
    """
    사람 확인 (0050의 7): 버스의 사람 확인 키에 실리고, 로봇 모듈이 컨트롤러에 그대로 넘긴다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    by: str
    """
    사람이 누른 곳 (사람이 읽는 이름: "젠가 화면"). 기록과 잠금이 풀린 이벤트에 남는다
    """


class Payload(BaseModel):
    """
    든 짐 (0050의 8): 손가락이 쥔 물건의 무게와 무게 중심. 관절 각 보정의 버팀 토크(처짐을 메우는 몫)와 정밀하게
    서는 자세의 토크 띠에 든다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    mass_g: float
    """
    무게 [g]: 0보다 크고 팔의 설계 가반하중(100 g, 설계 코드 `studies/skeleton.py`의 `PAYLOAD`) 이하
    """
    center_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    무게 중심 [mm]: 링크 6 좌표계(J6 플랜지)에서 본 자리. 500 mm 안
    """


class ReplyCode(StrEnum):
    """
    답의 갈래 (0023의 2: 성공, 조종권 없음, 상태가 맞지 않음, 값이 틀림, 그 밖에 갈 수 없음을 더했다).
    """

    ok = "ok"
    """
    받았다. 이동과 그리퍼 명령은 줄에 세웠다는 뜻이고, 끝나면 이벤트가 온다
    """
    no_control = "no_control"
    """
    조종권이 없다
    """
    bad_state = "bad_state"
    """
    지금 상태에서는 받지 않는다 (토크 꺼짐, 보호 정지, 고장, 수동 모드, 줄이 참 등)
    """
    bad_value = "bad_value"
    """
    값이 틀렸다 (범위, 없는 이름, 번호 없는 이동)
    """
    blocked = "blocked"
    """
    갈 수 없다: 관절 한계, IK 해 없음, 부딪힘 검사(로봇 자신과 책상·벽). 어디서 막혔는지는 `detail`에 쓴다
    """
    locked = "locked"
    """
    사람 확인 잠금이 걸려 있다 (0050의 7): 응용 쪽의 움직임은 사람 쪽 신호로 풀린 뒤에 받는다 (잠금 풀림 이벤트)
    """
    failed = "failed"
    """
    그 밖
    """


type WaypointsDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


type PathDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


class RobotModel(BaseModel):
    """
    로봇 모델 받기의 답
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["robot_model"] = "robot_model"
    model: dict[str, Any]
    """
    로봇 모델 파일의 값 (`crates/collision`의 `RobotFile`: 기구학과 지문, 관절 한계, 관절마다 이동 한계,
    이름 붙은 자세, 부딪힘 검사의 기준, 관절 각 보정). 길이는 m, 각은 rad, 여유와 평면은 mm다. 모양은 그 파일이 정하고
    기구학 지문(`kinematics_hash`)으로 인사의 값과 견준다
    """


class Backend(StrEnum):
    """
    서보 자리에 붙은 것 (0033).
    """

    real = "real"
    """
    실물 서보
    """
    sim = "sim"
    """
    시뮬레이션 서버
    """


class Pose(BaseModel):
    """
    자세: 베이스 좌표계에서 본 자리와 방향.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    xyz_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    자리 [mm]
    """
    quat_xyzw: Annotated[list[float], Field(max_length=4, min_length=4)]
    """
    방향: 단위 사원수 (x, y, z, w)
    """


class SpeedLevel(BaseModel):
    """
    이동의 빠르기 단 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    linear_mm_s: float
    """
    직교 조그의 옮기기 [mm/s]
    """
    rotation_deg_s: float
    """
    직교 조그의 돌리기 [°/s]
    """
    joint_deg_s: float
    """
    관절 조그 [°/s]
    """


class StepLevel(BaseModel):
    """
    정밀의 걸음 단 하나: 한 걸음의 크기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    linear_mm: float
    """
    직교 조그의 옮기기 [mm]
    """
    rotation_deg: float
    """
    직교 조그의 돌리기 [°]
    """
    joint_deg: float
    """
    관절 조그 [°]
    """


type JointAx = Annotated[list[float], Field(max_length=3, min_length=3)]


type JogBaseAx = Annotated[list[float], Field(max_length=3, min_length=3)]


class SafetyPlane(BaseModel):
    """
    안전 평면 하나 (베이스 좌표계): 팔과 도구는 `normal · x ≥ offset_mm` 쪽에 있다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    이름 ("책상", "벽")
    """
    normal: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    팔이 있는 쪽을 보는 단위 벡터
    """
    offset_mm: float
    """
    [mm]
    """


class CameraKind(StrEnum):
    """
    카메라를 단 자리.
    """

    wrist = "wrist"
    """
    손목 (D405, 손끝을 본다)
    """
    cell = "cell"
    """
    셀 전체를 비추는 카메라 (보기만, 움직임의 조건이 아니다)
    """


class TorqueBand(BaseModel):
    """
    정밀하게 서는 자세의 버팀 토크가 든 띠 (0049의 운용 규칙): 게임은 이 자세를 피해 다른 자세를 고를 수 있다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    joint: Annotated[int, Field(ge=0, le=255)]
    """
    관절 (J3은 헌팅, J2는 위로·아래로 다르게 선다)
    """
    torque_mnm: float
    """
    그 자세의 버팀 토크 [mN·m] (설계 무게 모형과 든 짐)
    """
    band_mnm: Annotated[list[float], Field(max_length=2, min_length=2)]
    """
    띠 [mN·m]: 이 사이다
    """
    detail: str
    """
    사람이 읽는 글
    """


class NamedPose(BaseModel):
    """
    이름 붙은 자세 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    이름: 공통 자세는 `rest`처럼, 응용 자세는 `<응용>/<자세>`
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]
    """
    common: bool
    """
    공통 자세(로봇 설정과 설치 설정)라 읽기만 한다
    """
    by: str | None = None
    """
    넣거나 고친 쪽 (사람이 읽는 이름). 공통 자세는 없다
    """
    at_ms: Annotated[int | None, Field(ge=0)] = None
    """
    넣거나 고친 때 [ms] (유닉스 시각). 공통 자세는 없다
    """
    calibration_hash: str | None = None
    """
    넣을 때의 관절 각 보정 지문. 공통 자세는 없다
    """


type ServoError = Annotated[int | None, Field(ge=0, le=255)]


class Phase(StrEnum):
    """
    켜고 끄는 흐름 (0044의 1).
    """

    off = "off"
    """
    쉬는 자세에서 토크가 꺼져 있다
    """
    waking = "waking"
    """
    일어나는 중: 점검, 토크 켜기, 홈 자세로
    """
    ready = "ready"
    """
    준비: 토크를 켜고 명령을 받는다
    """
    resting = "resting"
    """
    쉬러 가는 중
    """
    shutting_down = "shutting_down"
    """
    파이를 끄는 중
    """


class Safety(StrEnum):
    """
    안전 상태.
    """

    normal = "normal"
    """
    정상
    """
    stopped = "stopped"
    """
    보호 정지: 감속해 서서 버티며 사람 확인을 기다린다
    """
    fault = "fault"
    """
    고장: 새 목표를 쓰지 않는다 (서보는 마지막 목표를 잡고 있다). 사람 확인을 기다린다
    """


class Motion(StrEnum):
    """
    움직임.
    """

    still = "still"
    """
    서 있다 (버티거나 토크가 꺼져 있다)
    """
    moving = "moving"
    """
    명령을 따라 움직인다
    """
    paused = "paused"
    """
    멈춤: 줄을 둔 채 서 있다
    """
    stopping = "stopping"
    """
    감속해 서는 중
    """
    jogging = "jogging"
    """
    조그 중
    """


class Client(BaseModel):
    """
    손님 하나: 조종권 주인이나 명령을 보낸 쪽.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: ClientKind
    name: str
    """
    사람이 읽는 이름 (인사에서 준 이름)
    """
    session: Annotated[int | None, Field(ge=0)] = None
    """
    연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
    """


class CommandRef(BaseModel):
    """
    명령 하나를 가리킨다: 보낸 연결과 그 명령의 번호 (이벤트가 어느 손님의 어느 명령인지 알린다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    session: Annotated[int, Field(ge=0)]
    """
    연결 번호 (인사의 답에 온다)
    """
    id: Annotated[int, Field(ge=0)]
    """
    명령 번호 (봉투의 `id`)
    """


class HeatState(StrEnum):
    """
    열 상태.
    """

    normal = "normal"
    """
    정상: 가장 뜨거운 서보가 알림 기준 아래다
    """
    warn = "warn"
    """
    알림: 가장 뜨거운 서보가 알림 기준 이상이다. 꺼짐에서는 일어나기를 받지 않는다
    """
    rest = "rest"
    """
    쉬기: 서보가 쉬는 기준에 닿았고 아직 알림 기준 아래로 식지 않았다. 토크가 켜져 있으면 새 움직임을 받지
    않는다 (쉬러 가기, 그리고 보호 정지 중이면 조종권을 쥔 사람 쪽의 조그와 그리퍼 열기만 받는다)
    """


class Grip(StrEnum):
    """
    그리퍼의 움직임 (0023).
    """

    idle = "idle"
    """
    명령을 기다린다
    """
    moving = "moving"
    """
    가려는 폭으로 가는 중
    """
    reached = "reached"
    """
    가려는 폭에 닿았다 (막힌 것이 없었다)
    """
    grasped = "grasped"
    """
    가려는 폭 전에 막혀 섰다: 잡았다
    """


class HeldGrip(BaseModel):
    """
    잡고 있는 것 (0050의 8): 잡은 쪽과 폭. 쥔 것 풀기는 잡은 쪽의 반대로 간다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    outward: bool
    """
    벌려 잡았다 (홈에 손가락을 넣고 벌렸다). 거짓이면 닫아 잡았다
    """
    width_mm: float
    """
    잡은 폭 [mm]
    """


type ToolAx = Annotated[list[float], Field(max_length=3, min_length=3)]


class JogMode(StrEnum):
    """
    조그 모드 (0043).
    """

    move = "move"
    """
    이동 (연속 조그): 미는 동안 빠르기 단대로 간다
    """
    step = "step"
    """
    정밀 (걸음 조그): 한 번 밀 때마다 걸음 단만큼 가서 선다
    """


type PointsMmItem = Annotated[list[float], Field(max_length=3, min_length=3)]


class Near(BaseModel):
    """
    조그 중 가장 가까운 짝 (0043의 5, 0048의 4): 화면이 "그리퍼 ↔ 책상 24 mm"처럼 보인다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    part: str
    """
    팔의 부품 이름 (부딪힘 검사의 이름: "<묶음>/<부품>")
    """
    other: str
    """
    짝: 다른 부품 이름이나 안전 평면 이름 ("책상", "벽")
    """
    distance_mm: float
    """
    거리 [mm]
    """
    scale: float
    """
    조그 빠르기에 곱하는 몫 (0 ~ 1): 다가가며 느려지면 1보다 작다
    """
    points_mm: Annotated[list[PointsMmItem] | None, Field(max_length=2, min_length=2)] = None
    """
    가장 가까운 두 점 (베이스 좌표계 [mm]): 팔의 부품 위, 짝 위 (안전 평면이면 평면 위). 3D가 둘을 잇는다.
    겹쳤으면 없다
    """


class ReasonKind(StrEnum):
    """
    까닭의 종류 (0048의 3의 표). 화면은 종류로 누를 것을 고른다. 새 종류는 더하기만 한다.
    """

    no_servo_power = "no_servo_power"
    """
    서보가 답하지 않는다 (서보 전원의 + 플러그를 뺐다). 꽂으면 빠진다
    """
    check_failed = "check_failed"
    """
    점검에 걸려 일어나지 않았다 (도구, 구운 값, 영점, 온도, 전압)
    """
    enable_released = "enable_released"
    """
    허용을 놓아 길 위에 섰다 (멈춤): 허용을 누른 채 이어서
    """
    enable_lost = "enable_lost"
    """
    허용 신호가 끊겨 섰다 (0.2초): 허용을 누른 채 이어서
    """
    blocked = "blocked"
    """
    가는 길이 막혀 가지 않았다 (부딪힘 검사, 관절 한계, IK 해 없음)
    """
    jog_stopped = "jog_stopped"
    """
    조그가 섰거나 받지 않았다 (부딪힐 것 같음, 관절 한계, 풀지 못하는 걸음)
    """
    seated = "seated"
    """
    아래팔이 선반에 앉아 있어 조그하지 않는다: 일어나기 먼저
    """
    holding_object = "holding_object"
    """
    그리퍼가 물건을 쥐고 있어 쉬러 가지 않는다: 내려놓고 편 뒤
    """
    protective_stop = "protective_stop"
    """
    보호 정지 (따라가기 오차, 조종하던 연결이 끊김, 컨트롤러가 다시 떴음): 사람 확인을 기다린다
    """
    overheat = "overheat"
    """
    서보가 뜨거워 식히는 중이다 (보호 정지): 식은 뒤에 확인을 받는다
    """
    fault = "fault"
    """
    고장 (서보 보호, 토크가 꺼짐, 통신, 실행 루프): 사람 확인을 기다린다
    """
    client_action = "client_action"
    """
    손님이 한 일 (정지를 눌렀다, 조종권을 가져갔다): 10초 뒤 빠진다
    """
    other = "other"
    """
    그 밖
    """


class UploadStatus(BaseModel):
    """
    기록 올리기 (0026의 5): 업로드 유닛이 남긴 마지막 성공과, 아직 올리지 못한 기록.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    last_ms: Annotated[int | None, Field(ge=0)] = None
    """
    마지막으로 올린 때: 성공한 올리기를 시작한 때, 유닉스 시각 [ms]. 아직 한 번도 올리지 못했으면 없다
    """
    unsent: Annotated[int, Field(ge=0)]
    """
    아직 올리지 못한 기록(`records/<종류>/<세션>/`) 수. 지금 쓰는 기록은 세지 않는다
    """
    oldest_unsent_ms: Annotated[int | None, Field(ge=0)] = None
    """
    못 올린 기록 가운데 가장 오래된 파일의 때, 유닉스 시각 [ms]. 못 올린 기록이 없으면 없다
    """


class NoticeKind(StrEnum):
    """
    살필 것의 종류 (0048의 6의 표 가운데 컨트롤러가 아는 것). 새 종류는 더하기만 한다.
    """

    unsent_records = "unsent_records"
    """
    아직 올리지 못한 기록이 있다 (올리는 중)
    """
    upload_stalled = "upload_stalled"
    """
    올리기가 끊겼다: 못 올린 기록이 30분 넘게 그대로다
    """
    low_space = "low_space"
    """
    기록 폴더의 남은 공간이 모자라다 (5 GB 아래면 기록을 열지 않는다)
    """
    clock = "clock"
    """
    시계가 시각 서버에 맞지 않았다 (기록 폴더 이름에 표시했다)
    """
    boot_config = "boot_config"
    """
    부팅 설정이 빠졌다 (코어 3 떼어 두기)
    """
    certificate = "certificate"
    """
    집 안 이름의 인증서: 갱신 때가 지나도록 남은 날이 줄었거나 만료됐다, 또는 HTTPS를 열지 못했다 (0048의 7)
    """
    poses = "poses"
    """
    응용 자세 파일 (0050의 6): 읽지 못해 옆으로 옮기고 빈 채로 시작했거나, 바뀐 자세를 쓰지 못했다
    """


class Urgency(StrEnum):
    """
    살필 것의 급한 정도.
    """

    info = "info"
    """
    알아 두기: 지금 손댈 것이 없다 (올리는 중 등)
    """
    warning = "warning"
    """
    손볼 일: 그대로 두면 기록이나 실행 루프가 조용히 틀어진다
    """
    critical = "critical"
    """
    바로 손볼 일: 기록을 남기지 못하고 있다
    """


class LockState(BaseModel):
    """
    사람 확인 잠금 (0050의 7): 걸려 있으면 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지 않는다
    (답 `locked`). 팔은 토크를 켠 채 버틴다. 사람 쪽 신호(게임패드 A 1초, 펜던트의 확인, 버스의 사람 확인 키)로만
    풀린다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    reason: str
    """
    건 까닭 (사람이 읽는 글: 사람 차례, 블록 채우기, 사람이 끼어들었다)
    """
    by: str
    """
    건 쪽 (사람이 읽는 이름: 응용 모듈, 또는 조종권을 가져간 사람 쪽 손님)
    """
    since_ms: Annotated[int, Field(ge=0)]
    """
    건 때 [ms]: 봉투의 `t`와 같은 시계
    """


class GripperDoneEvent(BaseModel):
    """
    그리퍼가 섰다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["gripper_done"] = "gripper_done"
    command: CommandRef
    grasped: bool
    """
    막혀 섰다 (잡았다)
    """
    width_mm: float
    """
    선 자리의 열림 폭 [mm]
    """


class FailedEvent(BaseModel):
    """
    명령을 끝내지 못했다 (못 잡음, 고장, 보호 정지). 줄의 남은 명령은 버렸다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["failed"] = "failed"
    command: CommandRef
    detail: str
    """
    사람이 읽는 까닭
    """


class CancelledEvent(BaseModel):
    """
    명령을 시작하지 않고 버렸다 (정지, 줄 비우기, 앞 명령의 실패)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["cancelled"] = "cancelled"
    command: CommandRef


class RefusedEvent(BaseModel):
    """
    거절: 번호 없는 입력(허용 신호, 조그, 걸음, 게임패드 버튼)을 받지 않았다. 번호가 있는 명령은 답으로 알린다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["refused"] = "refused"
    by: Client
    """
    보낸 손님
    """
    input: str
    """
    받지 않은 입력 (사람이 읽는 이름: "조그", "걸음", "허용", "일어나기" 등)
    """
    detail: str
    """
    받지 않은 까닭
    """


class NotedEvent(BaseModel):
    """
    적어 둠: 지금 자세를 기록에 남겼다 (펜던트의 "지금 자세 적어 두기", 0048의 4). 이 값을 설치 설정 파일의
    자세에 옮겨 적는다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["noted"] = "noted"
    by: Client
    """
    적어 두게 한 손님
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]: 토크가 켜졌으면 실행 루프가 따르는 목표(설치 설정의 자세와 같은 값), 꺼졌으면 서보가 읽은 각
    """
    tcp: Pose
    """
    그 관절 각의 끝점 자세 (단 도구의 끝점)
    """


class RecoveredEvent(BaseModel):
    """
    사람 확인으로 준비로 돌아왔다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["recovered"] = "recovered"
    by: Client
    """
    확인을 보낸 손님
    """


class ControlChangedEvent(BaseModel):
    """
    조종권이 바뀌었다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["control_changed"] = "control_changed"
    owner: Client | None = None
    """
    새 주인. 아무도 쥐지 않으면 없다
    """


class ModeChangedEvent(BaseModel):
    """
    모드가 바뀌었다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["mode_changed"] = "mode_changed"
    mode: Mode


class PhaseChangedEvent(BaseModel):
    """
    켜고 끄는 흐름이 바뀌었다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["phase_changed"] = "phase_changed"
    phase: Phase
    detail: str | None = None
    """
    사람이 읽는 까닭 (일어나지 못한 까닭 등)
    """


class LockedEvent(BaseModel):
    """
    사람 확인 잠금이 걸렸다 (0050의 7): 응용이 걸었거나, 사람 쪽이 응용에게서 조종권을 가져갔다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["locked"] = "locked"
    reason: str
    """
    건 까닭 (사람이 읽는 글)
    """
    by: str
    """
    건 쪽 (사람이 읽는 이름)
    """


class UnlockedEvent(BaseModel):
    """
    사람 확인 잠금이 풀렸다: 게임패드, 펜던트, 버스의 사람 확인 키 가운데 하나로
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["unlocked"] = "unlocked"
    by: Client
    """
    푼 손님 (버스의 사람 확인 키면 로봇 모듈)
    """
    via: str | None = None
    """
    사람이 누른 곳: 버스의 사람 확인 키면 그 키에 실린 이름 ("젠가 화면")
    """


class PoseChangedEvent(BaseModel):
    """
    응용 자세가 바뀌었다 (0050의 6): 넣기, 고치기, 지우기
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["pose_changed"] = "pose_changed"
    name: str
    """
    자세 이름 (`<응용>/<자세>`)
    """
    deleted: bool
    """
    지웠다
    """
    by: Client
    """
    바꾼 손님
    """


class GuardCause(StrEnum):
    """
    지킴이의 기준 종류.
    """

    load = "load"
    """
    부하가 바뀌었다
    """
    lag = "lag"
    """
    목표보다 뒤처졌다
    """


class StopCause(StrEnum):
    """
    보호 정지의 까닭.
    """

    collision = "collision"
    """
    부딪힘 지킴이 (로봇 자신과 책상·벽)
    """
    overheat = "overheat"
    """
    서보 온도가 쉬는 기준에 닿았다
    """
    disconnected = "disconnected"
    """
    조종하던 연결이 끊겼다
    """
    other = "other"
    """
    그 밖
    """


class FaultCause(StrEnum):
    """
    고장의 까닭 (0032).
    """

    servo_protection = "servo_protection"
    """
    서보 보호 비트
    """
    torque_lost = "torque_lost"
    """
    토크가 꺼졌다 (서보 전원이 꺼졌다 켜졌다)
    """
    comms = "comms"
    """
    잇단 통신 실패
    """
    loop = "loop"
    """
    실행 루프의 검사 (박자 길이, 목표가 한 박자에 너무 크게 바뀜, 한계 밖 목표)
    """
    other = "other"
    """
    그 밖
    """


class PauseCause(StrEnum):
    """
    멈춤의 까닭 (허용).
    """

    released = "released"
    """
    허용을 놓았다 (게임패드는 LT)
    """
    signal_lost = "signal_lost"
    """
    허용 신호가 0.2초 안에 오지 않았다
    """


class WarningCause(StrEnum):
    """
    알림의 까닭.
    """

    hot = "hot"
    """
    서보 온도가 알림 기준을 넘었다
    """
    low_voltage = "low_voltage"
    """
    서보 전압이 기준보다 낮다
    """


class CameraOff(StrEnum):
    """
    끄기에서 카메라 파이를 끈 결과 (0026의 7).
    """

    seen = "seen"
    """
    끄라고 한 뒤 꺼진 것을 봤다 (SSH 포트가 몇 초 동안 답하지 않았다)
    """
    not_seen = "not_seen"
    """
    꺼진 것을 상한 안에 보지 못했다 (끄라는 명령이 들어가지 않았거나 늦게 꺼진다)
    """
    unreachable = "unreachable"
    """
    처음부터 닿지 않았다 (이름을 찾지 못했거나 SSH 포트가 답하지 않았다): 이미 꺼져 있었을 수 있다
    """


class CameraFrame(BaseModel):
    """
    장 하나의 머리.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    captured_ms: float
    """
    찍은 때 [ms]: 카메라 파이 시계의 유닉스 시각. 카메라가 알려 주면 노출 가운데, 아니면 파이가 장을 받은 때다.
    화면은 컨트롤러 시계로 어림한 지금에서 빼서 늦음을 보인다 (두 파이 시계가 맞아야 한다, 0044의 5)
    """
    width: Annotated[int, Field(ge=0)]
    """
    그림 크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]


class CameraStatus(BaseModel):
    """
    카메라 상태.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    카메라 모델 ("D405", "U20CAM-720P")
    """
    streaming: bool
    """
    장을 내는 중이다 (카메라를 열었고 장이 온다)
    """
    detail: str | None = None
    """
    사람이 읽는 글 (카메라를 열지 못했다, 다시 여는 중 등)
    """


class CameraDrawn(BaseModel):
    """
    그린 장.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    frame: Annotated[int, Field(ge=0)]
    """
    그린 장의 번호 (그 장 봉투의 `seq`)
    """


class SubscribeMsg(BaseModel):
    """
    상태를 받을 주기를 고른다. 처음에는 상태를 보내지 않는다 (이벤트는 늘 보낸다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["subscribe"] = "subscribe"
    body: Subscribe


class EnableMsg(BaseModel):
    """
    허용 신호 (흐름, 0048의 2): 허용 버튼을 누르는 동안 50 ms마다 `held: true`를, 뗄 때 한 번 `held: false`를
    보낸다. 번호를 주지 않는다 (받지 않으면 거절 이벤트가 온다). 0.2초 안에 다음 것이 오지 않으면 뗀 것으로 본다.
    누르기 시작하면(앞 신호가 없거나 끊겼으면) 조종권을 가져온다. 수동 모드에서 펜던트의 움직임(일어나기, 쉬러
    가기, 이동, 그리퍼, 조그, 걸음, 쉬러 가는 끄기)은 허용이 살아 있을 때만 받고, 가는 중에 놓이거나 끊기면 그 길
    위에 선다 (멈춤 이벤트): 허용을 누른 채 이어서를 보내야 간다 (일어나기와 쉬러 가기는 같은 명령도 이어서다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["enable"] = "enable"
    body: Enable


class GripperOpenMsg(BaseModel):
    """
    그리퍼 열기
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["gripper_open"] = "gripper_open"
    body: GripperOpen


class GripperGraspMsg(BaseModel):
    """
    그리퍼로 잡기: 닫아 잡거나 벌려 잡는다 (0050의 8)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["gripper_grasp"] = "gripper_grasp"
    body: GripperGrasp


class GripperReleaseMsg(BaseModel):
    """
    쥔 것 풀기 (0050의 8): 잡은 쪽의 반대로 간다 (벌려 잡았으면 좁히고, 닫아 잡았으면 넓힌다). 잡은 것이 없으면
    받지 않는다. 과열로 보호 정지한 팔에서도 사람 쪽은 받는다 (응용은 받지 않는다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["gripper_release"] = "gripper_release"
    body: GripperRelease


class SetSpeedMsg(BaseModel):
    """
    속도 비율 바꾸기
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["set_speed"] = "set_speed"
    body: SetSpeed


class RunPlanMsg(BaseModel):
    """
    계획 실행: 계획만 받기로 받은 계획을 줄에 세운다. 끝은 이동처럼 이벤트로 온다. 계획한 뒤 출발 자세(줄의 끝,
    줄이 비었으면 지금 자세)가 바뀌었거나 다른 손님의 계획이면 받지 않는다. 한 번 세운 계획은 다시 세우지 않는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["run_plan"] = "run_plan"
    body: RunPlan


class PoseSetMsg(BaseModel):
    """
    응용 자세 넣기·고치기 (0050의 6): 응용 자세 파일(컨트롤러 파이의 설정 폴더)에 둔다. 움직이지 않지만 조종권을
    쥔 손님만 한다 (응용 쪽은 로봇 모듈이 제 이름 공간인지 본다). 공통 자세와 준비 자세는 바꾸지 않고, 소프트
    한계 밖은 받지 않는다. 답의 결과(poses)에 둔 자세 하나가 오고, 응용 자세 바뀜 이벤트가 온다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["pose_set"] = "pose_set"
    body: PoseSet


class PoseDeleteMsg(BaseModel):
    """
    응용 자세 지우기: 조종권을 쥔 손님만 한다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["pose_delete"] = "pose_delete"
    body: PoseName


class PoseListMsg(BaseModel):
    """
    자세 목록: 답의 결과(poses)에 공통 자세와 응용 자세가 이름 차례로 온다. 움직이지 않으므로 조종권 없이 받는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["pose_list"] = "pose_list"
    body: PoseList


class LockMsg(BaseModel):
    """
    사람 확인 잠금 걸기 (0050의 7): 걸린 동안 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지
    않는다 (답 `locked`). 걸 때 응용의 움직임은 서고 줄을 버린다. 팔은 토크를 켠 채 버틴다. 사람 쪽은 그대로 된다.
    움직임을 막기만 해서 누구나 조종권 없이 건다. 이미 걸려 있으면 그대로 두고 받는다. 사람 쪽 신호(게임패드 A
    1초, 잠금 풀기, 버스의 사람 확인)로만 풀린다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["lock"] = "lock"
    body: Lock


class RelayConfirmMsg(BaseModel):
    """
    사람 확인 넘기기 (0050의 7): 로봇 모듈만 보낸다. 버스의 사람 확인 키(백엔드만 쓴다)를 받았을 때 그 이름 그대로
    넘긴다. 푸는 조건은 잠금 풀기와 같다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["relay_confirm"] = "relay_confirm"
    body: Confirm


class Hello(BaseModel):
    """
    인사.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    api_version: str
    """
    손님이 쓰는 API 판
    """
    client: ClientKind
    """
    손님 종류 (게임패드와 순서 파일은 받지 않는다: 컨트롤러 안의 손님이다)
    """
    name: str
    """
    사람이 읽는 이름: 화면의 조종권 주인과 기록에 보인다
    """


class SetMode(BaseModel):
    """
    모드 바꾸기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    mode: Mode


class OffsetTarget(BaseModel):
    """
    앞 자세(줄의 앞 명령이 끝나는 자세, 줄이 비었으면 지금 자세)에서 끝점을 옮긴 곳. 방향은 그대로다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["offset"] = "offset"
    frame: Frame
    """
    옮기는 좌표계
    """
    offset_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    옮길 거리 [mm] x, y, z
    """


class Guard(BaseModel):
    """
    지킴이 (docs/decisions/0050-application-path.md의 9): 지킴이 있는 직선이 가는 동안 이 기준을 넘으면 같은 길에서
    감속해 선다. 기준은 적어도 하나 준다. 밀기, 빼기, 홈에 넣기, 놓을 때 닿을 때까지 내려가기에 쓴다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    load_change_percent: float | None = None
    """
    팔 관절 하나라도 부하가 직선을 시작할 때보다 이만큼 [%] 넘게 바뀌면(어느 쪽이든) 선다
    """
    lag_deg: float | None = None
    """
    팔 관절 하나라도 목표보다 이만큼 [°] 넘게 뒤처지면 선다
    """
    then: Annotated[GuardHold | GuardRetreat, Field(discriminator="kind")]
    """
    선 뒤에 할 일
    """


class Jog(BaseModel):
    """
    조그 (흐름). 게임패드도 같은 명령을 낸다 (0023의 9).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: JogKind
    frame: JogFrame
    """
    직교 조그의 기준 (관절 조그에서는 보지 않는다)
    """
    axes: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    축마다 -1 ~ 1. 관절 조그는 J1 ~ J6 (+는 관절의 + 쪽), 직교 조그는 오른쪽, 멀리, 위로 옮기기와 그 세 축
    둘레로 돌리기(오른손 법칙)다. 베이스 기준의 쪽은 사람이 선 자리에서 보고, 도구 기준은 도구 y가 오른쪽,
    x가 멀리, -z가 위다 (0043)
    """
    speed: JogSpeed
    """
    빠르기 단
    """


class JogStep(BaseModel):
    """
    정밀 조그의 한 걸음: 정한 만큼 가서 선다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: JogKind
    frame: JogFrame
    """
    직교 조그의 기준 (관절 조그에서는 보지 않는다)
    """
    axes: Annotated[list[int], Field(max_length=6, min_length=6)]
    """
    축마다 -1, 0, 1: 그 쪽으로 한 걸음 (축은 조그와 같다)
    """
    size: StepSize
    """
    걸음 단
    """


class JointPlan(BaseModel):
    """
    관절 이동
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["joint"] = "joint"
    to: Annotated[
        JointsTarget | PoseTarget | NamedTarget | OffsetTarget,
        Field(discriminator="kind"),
    ]
    """
    갈 곳 (`kind`로 가른다).
    """
    speed_percent: float | None = None
    """
    빠르기 [%] (1 ~ 100). 없으면 100
    """
    accel_percent: float | None = None
    """
    가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
    """


class LinePlan(BaseModel):
    """
    직선 이동
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["line"] = "line"
    to: Annotated[
        JointsTarget | PoseTarget | NamedTarget | OffsetTarget,
        Field(discriminator="kind"),
    ]
    """
    갈 곳 (`kind`로 가른다).
    """
    speed_mm_s: float | None = None
    """
    끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
    """
    guard: Guard | None = None
    """
    지킴이: 계획 실행에서 직선 이동의 지킴이처럼 건다 (0050의 9). 로봇 모듈이 버스의 지킴이 있는 직선을 장면과
    견준 뒤 실행한다
    """


class SetPayload(BaseModel):
    """
    든 짐 알리기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    payload: Payload | None = None
    """
    든 짐. 없으면 지운다 (쥔 것을 내려놓았다)
    """


class PlanResult(BaseModel):
    """
    계획만 받기의 답
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["plan"] = "plan"
    plan: Annotated[int, Field(ge=0)]
    """
    계획 번호: 계획 실행에 준다. 시작 자세를 준 계획은 들지 않아 0이다 (실행할 수 없다)
    """
    start_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    계획한 출발 자세 [°]
    """
    waypoints_deg: list[WaypointsDegItem]
    """
    서는 자세 [°]: 경유 자세와 끝 자세 (정밀하게 서기면 다가가는 자리가 든다. 직선 이동은 끝 자세만)
    """
    path_deg: list[PathDegItem]
    """
    길을 관절 공간의 곧은 토막으로 나눈 자세 [°]: 출발 자세부터 끝 자세까지. 이웃한 둘 사이를 곧게 보면 길을
    다 본다 (관절 이동은 다리 끝, 직선 이동은 관절이 2°쯤 갈 때마다). 로봇 모듈이 장면의 물체와 견준다
    """
    duration_s: float
    """
    길의 시간 [s] (속도 비율 100%에서)
    """
    nearest: str
    """
    로봇 자신·책상·벽에서 길에 가장 가까웠던 것 (사람이 읽는 글)
    """
    bands: list[TorqueBand]
    """
    정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
    """


class PosesResult(BaseModel):
    """
    자세 목록의 답, 응용 자세 넣기의 답 (둔 자세 하나)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["poses"] = "poses"
    poses: list[NamedPose]
    """
    이름 차례
    """


class JogSpeeds(BaseModel):
    """
    이동의 빠르기 단마다 값 (이름은 [`JogSpeed`]와 같다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    slow: SpeedLevel
    normal: SpeedLevel
    fast: SpeedLevel


class JogSteps(BaseModel):
    """
    정밀의 걸음 단마다 값 (이름은 [`StepSize`]와 같다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    small: StepLevel
    medium: StepLevel
    large: StepLevel


class Geometry(BaseModel):
    """
    3D에 그릴 로봇과 설치의 생김새 (0048의 5): 화면은 기구학을 계산하지 않고, 상태의 링크 자리에 이 값을 얹어
    그린다 (0044의 4).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    joint_axes: Annotated[list[JointAx], Field(max_length=6, min_length=6)]
    """
    관절 J1 ~ J6의 축: 그 관절이 돌리는 링크(J1이면 링크 1)의 좌표계에서 본 단위 벡터. 링크는 제 원점(상태의
    링크 자리)을 지나는 이 축 둘레로 돌고, 관절 각이 커지는 쪽이 오른손 법칙의 쪽이다
    """
    jog_base_axes: Annotated[list[JogBaseAx], Field(max_length=3, min_length=3)]
    """
    직교 조그의 베이스 기준 쪽: 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계). 사람이 서는 쪽(설치 설정)에서
    나온다: 사람은 멀리의 반대쪽에 서서 멀리를 본다. 조그의 축 1 ~ 3은 이 쪽으로 옮기고, 축 4 ~ 6은 이 축 둘레로
    끝점을 둔 채 돌린다. 도구 기준은 상태의 조그(`tool_axes`)에 있다
    """
    planes: list[SafetyPlane]
    """
    안전 평면 (설치 설정): 3D에 보이기만 한다
    """


class CameraInfo(BaseModel):
    """
    화면이 볼 카메라 하나 (설치 설정, 인사의 답에 실린다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    화면에 보일 이름 ("손목", "셀")
    """
    kind: CameraKind
    """
    단 자리
    """
    host: str
    """
    미리보기를 내는 카메라 파이의 이름 (`hori2`): 화면은 제 주소의 앞 이름만 바꿔 `wss://<host>.<같은 뒤>/preview`로
    붙는다
    """
    url: str | None = None
    """
    미리보기 주소를 따로 줄 때 (시험, 개발): 있으면 `host`보다 먼저 쓴다
    """


class Heat(BaseModel):
    """
    열 (0032의 온도): 서보의 판단 온도(상태의 `temp_c`)를 기준(인사의 `limits`)에 댄 것.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    state: HeatState
    hottest: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    가장 뜨거운 관절의 번호 (1 ~ 6, 그리퍼는 7). 읽은 서보가 없으면 없다
    """


class GripperState(BaseModel):
    """
    그리퍼 상태.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    width_mm: float
    """
    열림 폭 [mm]
    """
    target_mm: float
    """
    가려는 폭 [mm]
    """
    grip: Grip
    load_percent: float | None = None
    """
    서보 부하 [%]. 읽지 못했으면 없다 (온도도 같다)
    """
    temp_c: int | None = None
    """
    서보 온도 [°C]: 판단 값이다 (상태의 `temp_c`와 같다)
    """
    held: HeldGrip | None = None
    """
    잡고 있는 것: 잡았을 때만 있다 (0050의 8)
    """


class JogStatus(BaseModel):
    """
    조그 상태: 게임패드의 지금 고름과 섰거나 받지 않은 까닭 (0043, 화면과 펜던트가 그대로 보인다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: JogKind
    frame: JogFrame
    mode: JogMode
    speed: JogSpeed
    """
    이동의 빠르기 단
    """
    step: StepSize
    """
    정밀의 걸음 단
    """
    input: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    지금 조그 입력 (축마다 -1 ~ 1, 축은 조그 명령과 같다). 조그 중이 아니면 없다
    """
    note: str | None = None
    """
    섰거나 받지 않은 까닭 (사람이 읽는 글)
    """
    near: Near | None = None
    """
    가장 가까운 짝: 조그 중에 부딪힘 지킴이가 느려지기 시작하는 창 안에 든 짝이 있을 때만 있다 (0048의 4)
    """
    tool_axes: Annotated[list[ToolAx] | None, Field(max_length=3, min_length=3)] = None
    """
    직교 조그의 도구 기준 쪽: 지금 도구 자세에서 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계. 축의 뜻은 인사의
    `jog_base_axes`와 같다). 끝점을 모르면(관절을 다 읽지 못했으면) 없다
    """


class Reason(BaseModel):
    """
    까닭 하나 (0048의 3): 화면의 까닭 카드가 보인다. 상태에 실려 와서 새로 고치거나 다른 기기로 열어도 같은 카드가
    뜬다. 그 일이 풀리면 빠지고(확인, 이어서, 서보가 다시 답함, 다음 명령), 손님이 한 일은 10초 뒤 빠진다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: ReasonKind
    detail: str
    """
    사람이 읽는 글: 무슨 일인지와 할 일. 입력 장치의 이름은 쓰지 않는다 ("LT" 대신 "허용"). 거리와 온도 같은
    숫자도 여기에 든다
    """
    joint: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
    """
    by: Client | None = None
    """
    그 일을 한 손님 (정지를 누른 쪽, 조종권을 가져간 쪽, 허용을 놓은 쪽). 컨트롤러가 스스로 한 일이면 없다
    """
    at_ms: Annotated[int, Field(ge=0)]
    """
    생긴 때 [ms]: 봉투의 `t`와 같은 시계 (실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각)
    """


class RecordsStatus(BaseModel):
    """
    기록 칸 (0048의 8, 0026의 5): 서비스의 기록을 쓰고 있는지와 기록 폴더의 남은 공간, 기록 올리기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    recording: bool
    """
    기록 파일을 쓰고 있다
    """
    note: str | None = None
    """
    쓰지 않는 까닭 (시계를 기다린다, 남은 공간이 모자라다, 쓰지 못했다). 쓰고 있으면 없다
    """
    folder: str | None = None
    """
    이 서비스의 기록 폴더: 기록의 뿌리(`records/`) 아래 경로 (예: `controller/2026-12-01_093012_serve-hori1`).
    아직 열지 않았으면 없다
    """
    free_gb: float | None = None
    """
    기록 폴더가 있는 파일 시스템의 남은 공간 [GB] (10^9 바이트). 가끔 다시 잰다. 재지 못하면 없다
    """
    clock_synced: bool | None = None
    """
    시계가 시각 서버에 맞았다. 모르면 없다 (리눅스가 아니다)
    """
    upload: UploadStatus | None = None
    """
    기록 올리기. 올리기를 보지 않으면 없다 (PC 시뮬레이션)
    """


class Notice(BaseModel):
    """
    살필 것 하나 (0048의 6): 손볼 일이나 알아 둘 일. 그 일이 풀리면 목록에서 빠진다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: NoticeKind
    urgency: Urgency
    detail: str
    """
    사람이 읽는 글: 무슨 일인지와 할 일
    """
    since_ms: Annotated[int, Field(ge=0)]
    """
    생긴 때: 유닉스 시각 [ms] (컨트롤러가 도는 컴퓨터의 벽시계)
    """


class ProtectiveStopEvent(BaseModel):
    """
    보호 정지: 감속해 서서 버틴다. 조종권은 컨트롤러로 돌아가고, 사람 확인 뒤에 다시 받는다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["protective_stop"] = "protective_stop"
    cause: StopCause
    joint: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    관절 번호 (1 ~ 6). 팔 전체의 일이면 없다
    """
    detail: str
    """
    사람이 읽는 까닭
    """


class FaultEvent(BaseModel):
    """
    고장: 새 목표를 쓰지 않는다 (서보는 마지막 목표를 잡고 있다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["fault"] = "fault"
    cause: FaultCause
    joint: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
    """
    detail: str
    """
    사람이 읽는 까닭
    """


class PausedEvent(BaseModel):
    """
    멈춤: 허용을 놓거나 그 신호가 끊겨 길 위에 섰다 (줄과 흐름은 그대로다). 허용을 누른 채 이어서를 보내면 간다
    (0048의 2)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["paused"] = "paused"
    cause: PauseCause
    by: Client
    """
    허용을 놓은 손님 (조종하던 쪽)
    """
    detail: str
    """
    사람이 읽는 글
    """


class WarningEvent(BaseModel):
    """
    알림: 서보 온도나 전압이 알림 기준을 넘었다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["warning"] = "warning"
    cause: WarningCause
    joint: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
    """
    detail: str
    """
    사람이 읽는 글
    """


class GuardTrip(BaseModel):
    """
    지킴이에 걸려 선 까닭: 끝 이벤트에 싣는다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    cause: GuardCause
    joint: Annotated[int, Field(ge=0, le=255)]
    """
    기준을 넘은 관절 (1 ~ 6)
    """
    value: float
    """
    넘은 값: 부하면 [%], 뒤처짐이면 [°]
    """
    limit: float
    """
    그 기준: 단위는 값과 같다
    """
    traveled_mm: float
    """
    직선을 시작한 자리에서 지킴이에 걸린 자리까지 끝점이 간 거리 [mm]
    """


class CameraOffResult(BaseModel):
    """
    끄기에서 카메라 파이 하나를 끈 결과.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    host: str
    """
    카메라 파이 (`hori2.local`)
    """
    result: CameraOff


class CameraFrameMsg(BaseModel):
    """
    장 하나의 머리: 바이너리 메시지에서 JPEG 앞에 온다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["camera_frame"] = "camera_frame"
    body: CameraFrame


class CameraStatusMsg(BaseModel):
    """
    카메라 상태
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["camera_status"] = "camera_status"
    body: CameraStatus


class CameraDrawnMsg(BaseModel):
    """
    장을 그렸다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["camera_drawn"] = "camera_drawn"
    body: CameraDrawn


type ToCameraEnvelope = Annotated[CameraDrawnMsg, Field(discriminator="type")]
"""
봉투: 모든 메시지의 겉 (0023의 4).
"""


class HelloMsg(BaseModel):
    """
    인사: 연결하면 처음 보낸다. 답의 결과(welcome)에 연결 번호와 로봇 정보가 온다. 판이 맞지 않으면(앞자리가
    다르거나, 앞자리가 0인 동안은 뒷자리도 다르면) 까닭을 답하고 끊는다. 인사 전의 다른 명령은 받지 않는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["hello"] = "hello"
    body: Hello


class SetModeMsg(BaseModel):
    """
    모드 바꾸기 (펜던트 화면에서 길게 누른다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["set_mode"] = "set_mode"
    body: SetMode


class JogMsg(BaseModel):
    """
    조그 (흐름): 누르는 동안 계속 보낸다 (50 ms마다). 0.2초 안에 다음 것이 오지 않으면 감속해 선다. 번호를 주지
    않는다: 받지 않으면 거절 이벤트가 오고, 섰거나 받지 않은 까닭은 상태의 까닭에 보인다. 게임패드와 같은 조그
    단계를 지난다 (부딪힘 지킴이로 느려지고 선다). 허용을 누를 때 이미 밀고 있었으면 놓았다 다시 밀어야 간다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["jog"] = "jog"
    body: Jog


class JogStepMsg(BaseModel):
    """
    정밀 조그의 한 걸음: 누를 때마다 한 번 보낸다 (번호를 주지 않는다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["jog_step"] = "jog_step"
    body: JogStep


class SetPayloadMsg(BaseModel):
    """
    든 짐 알리기 (0050의 8): 쥔 물건의 무게를 관절 각 보정의 버팀 토크와 토크 띠에 넣는다. 짐이 없으면 지운다.
    조종권을 쥔 손님만 한다. 토크가 켜졌으면 팔이 서 있을 때만 받는다: 실제 관절 각은 그대로 두고 서보 목표를
    다시 셈한다 (짐에 처지는 몫을 메운다). 꺼짐에서는 두었다가 일어날 때 넣는다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["set_payload"] = "set_payload"
    body: SetPayload


class MoveJoint(BaseModel):
    """
    관절 이동.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    to: Annotated[
        JointsTarget | PoseTarget | NamedTarget | OffsetTarget,
        Field(discriminator="kind"),
    ]
    """
    갈 곳
    """
    speed_percent: float | None = None
    """
    빠르기 [%]: 관절마다 속도 한계에 곱하고, `accel_percent`가 없으면 가속·저크 한계에도 곱한다 (1 ~ 100). 없으면
    100
    """
    accel_percent: float | None = None
    """
    가속 몫 [%]: 관절마다 가속·저크 한계에 곱한다 (1 ~ 100). 없으면 빠르기와 같다. 든 채 나르는 이동이 속도는 두고
    가속만 낮춘다 (UR movej의 가속, 0032)
    """


class MoveLine(BaseModel):
    """
    직선 이동.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    to: Annotated[
        JointsTarget | PoseTarget | NamedTarget | OffsetTarget,
        Field(discriminator="kind"),
    ]
    """
    갈 곳
    """
    speed_mm_s: float | None = None
    """
    끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
    """
    guard: Guard | None = None
    """
    지킴이 (0050의 9): 가는 동안 기준을 넘으면 같은 길에서 감속해 서고, 끝 이벤트에 까닭을 싣는다. 걸리면 줄의
    다음 명령은 버린다 (그 명령들은 이 직선의 끝 자세에서 계획했다)
    """


class Plan(BaseModel):
    """
    계획만 받기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    motion: Annotated[JointPlan | LinePlan | WaypointsPlan, Field(discriminator="kind")]
    """
    계획할 이동 (`kind`로 가른다).
    """
    precise: bool
    """
    정밀하게 서기 (관절 이동과 경유 자세): 끝 자세에 J1 ~ J5를 모두 4° 아래인 자리에서 곧게 다가가는 같은 마지막
    움직임을 붙이고(그 자리에서 선다), 끝 자세의 버팀 토크가 띠에 들면 답에 싣는다 (0049의 운용 규칙). 직선
    이동에는 쓰지 않는다
    """
    from_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    시작 자세 [°], J1 ~ J6: 주면 지금 자세나 줄의 끝 대신 이 자세에서 계획하고, 계획을 들지 않는다 (답의 계획 번호
    0, 계획 실행으로 세울 수 없다). 걸음을 잇는 사슬 물음에 쓴다. 없으면 지금처럼 계획한다
    """


class Limits(BaseModel):
    """
    한계와 단의 값 (로봇 설정): 화면이 온도와 전압의 색, 조그 단 옆의 값, 그리퍼 폭 막대를 그린다 (0048의 4).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    temp_warn_c: float
    """
    서보 온도가 이 이상이면 알린다 [°C]
    """
    temp_rest_c: float
    """
    서보 온도가 이 이상이면 서서 식힌다 [°C] (보호 정지)
    """
    voltage_warn_v: float
    """
    서보 전압이 이보다 낮으면 알린다 [V]
    """
    jog_speeds: JogSpeeds
    """
    이동(연속 조그)의 빠르기 단마다 값
    """
    jog_steps: JogSteps
    """
    정밀(걸음 조그)의 걸음 단마다 값
    """
    gripper_max_width_mm: float | None = None
    """
    그리퍼를 다 벌린 열림 폭 [mm] (닫으면 0). 그리퍼가 없는 도구면 없다
    """


class State(BaseModel):
    """
    팔 상태.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    phase: Phase
    """
    켜고 끄는 흐름의 자리
    """
    safety: Safety
    """
    안전 상태
    """
    motion: Motion
    """
    움직임
    """
    mode: Mode
    control: Client | None = None
    """
    조종권을 쥔 손님. 아무도 쥐지 않았으면 없다
    """
    enable: Client | None = None
    """
    허용을 쥔 쪽: 조종권을 쥔 손님이 허용을 누르고 있으면(게임패드는 LT) 그 손님이다 (0048의 2)
    """
    speed_percent: float
    """
    속도 비율 [%]
    """
    running: CommandRef | None = None
    """
    지금 도는 명령 (이동, 그리퍼)
    """
    queued: Annotated[int, Field(ge=0)]
    """
    줄에서 기다리는 명령 수
    """
    q_deg: Annotated[list[float | None], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]: 토크가 켜진 동안은 서보가 읽은 각에 관절 각 보정(0049의 5)을 넣은 실제 관절 각이고, 꺼졌을
    때는 서보가 읽은 각 그대로다 (보정 전). 카메라 자세를 셈할 때 보정을 다시 넣지 않는다. 읽지 못한 관절은
    null이다 (서보 전원이 꺼졌을 때 등)
    """
    target_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    관절 목표 [°]: 실행 루프가 따르는 값. 토크가 꺼져 있으면 없다
    """
    load_percent: Annotated[list[float | None], Field(max_length=6, min_length=6)]
    """
    서보 부하 [%]: 부호가 있다. 읽지 못한 서보는 null이다 (아래 셋도 같다)
    """
    temp_c: Annotated[list[int | None], Field(max_length=6, min_length=6)]
    """
    서보 온도 [°C]: 컨트롤러가 판단에 쓰는 값이다 (최근에 읽은 값의 가운데 값, 0032의 온도. 서보 온도는 한두
    번씩 튀어 읽힌다). 읽은 값 그대로는 기록에 남는다
    """
    voltage_v: Annotated[list[float | None], Field(max_length=6, min_length=6)]
    """
    서보 전압 [V]
    """
    servo_errors: Annotated[list[ServoError], Field(max_length=6, min_length=6)]
    """
    서보 오류 비트 (서보의 상태 칸, 0이면 없다)
    """
    heat: Heat
    """
    열: 서보 온도로 본 팔의 상태와 가장 뜨거운 관절 (0032의 온도)
    """
    tcp: Pose | None = None
    """
    끝점 자세 (단 도구의 끝점). 여섯 관절을 다 읽었을 때만 있다 (링크와 플랜지도 같다)
    """
    links: Annotated[list[Pose] | None, Field(max_length=6, min_length=6)] = None
    """
    J1 ~ J6 링크 좌표계의 자세 (보정이 든 로봇 모델로 계산한다)
    """
    flange: Pose | None = None
    """
    플랜지 자세
    """
    gripper: GripperState | None = None
    """
    그리퍼. 없으면 없다
    """
    jog: JogStatus
    """
    조그 상태
    """
    tool: str
    """
    단 도구의 이름 (설치 설정)
    """
    reason: Reason | None = None
    """
    까닭: 팔이 섰거나, 받지 않았거나, 기다리는 까닭 (0048의 3의 까닭 카드). 없으면 없다
    """
    kinematics_hash: str
    """
    링크 자리와 끝점을 계산한 로봇 모델의 지문 (인사의 답과 같다)
    """
    records: RecordsStatus
    """
    기록: 남기는지, 남은 공간, 올리기 (0048의 8)
    """
    notices: list[Notice]
    """
    살필 것: 켰을 때 꺼짐 화면이 한 줄씩 보인다 (0048의 6). 없으면 빈 목록이다
    """
    lock: LockState | None = None
    """
    사람 확인 잠금 (0046의 8, 0050의 7): 걸려 있을 때만 있다
    """
    payload: Payload | None = None
    """
    든 짐 (0050의 8): 알린 것이 있을 때만 있다
    """


class DoneEvent(BaseModel):
    """
    이동이 끝났다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["done"] = "done"
    command: CommandRef
    """
    끝난 명령
    """
    guard: GuardTrip | None = None
    """
    지킴이에 걸려 섰다 (지킴이 있는 직선, 0050의 9). 물러나기면 물러난 뒤에 온다
    """


class PowerOffEvent(BaseModel):
    """
    꺼도 된다 (끄기의 끝, 0047의 2): 팔은 쉬는 자세에서 토크가 꺼졌고 기록을 닫았다. 컨트롤러는 이 뒤에 연결을
    닫고 컴퓨터를 끈다. 사람은 서보 전원의 + 플러그를 빼고 멀티탭을 끈다 (0026의 7). 컴퓨터를 끄지 않는
    시뮬레이션에서는 오지 않는다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["power_off"] = "power_off"
    uploaded: bool
    """
    남은 기록을 다 올렸다. 못 올린 기록은 다음에 켤 때 올린다
    """
    unsent: Annotated[int | None, Field(ge=0)] = None
    """
    아직 올리지 못한 기록 수 (다 올렸으면 0). 올리기를 보지 않으면 없다
    """
    cameras: list[CameraOffResult] | None = None
    """
    카메라 파이마다 끈 결과 (0026의 7). 끄지 않는 컨트롤러면 비었다
    """
    detail: str
    """
    사람이 읽는 글
    """


class MoveJointMsg(BaseModel):
    """
    관절 이동: 관절마다 곧게 간다 (모든 관절이 같이 출발해 같이 선다)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["move_joint"] = "move_joint"
    body: MoveJoint


class MoveLineMsg(BaseModel):
    """
    직선 이동: 끝점이 곧게 간다. 지킴이를 주면 지킴이 있는 직선이다 (0050의 9)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["move_line"] = "move_line"
    body: MoveLine


class PlanMsg(BaseModel):
    """
    계획만 받기 (0050의 4): 움직이지 않고 이동을 계획해 계획 번호와 지나는 길을 답한다 (결과 plan). 로봇 모듈이
    그 길을 장면의 물체와 견준 뒤 번호로 실행한다 (계획 실행). 줄에 선 이동이 있으면 그 끝 자세에서, 없으면 지금
    자세에서 계획한다. 움직이는 명령처럼 조종권을 쥔 손님만 한다. 시작 자세(`from_deg`)를 주면 그 자세에서
    계획만 하고 들지 않는다 (계획 번호 0, 실행할 수 없다): 조종권 없이, 팔이 쉬고 있어도 받는다 (로봇 모듈의 사슬
    물음, 0050의 4)
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["plan"] = "plan"
    body: Plan


class StateMsg(BaseModel):
    """
    상태: 고른 주기로 민다. 밀리면 묵은 것을 버리고 가장 새것만 보낸다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["state"] = "state"
    body: State


class EventMsg(BaseModel):
    """
    이벤트: 생기면 바로 민다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["event"] = "event"
    body: Annotated[
        DoneEvent
        | GripperDoneEvent
        | FailedEvent
        | CancelledEvent
        | ProtectiveStopEvent
        | FaultEvent
        | PausedEvent
        | RefusedEvent
        | NotedEvent
        | RecoveredEvent
        | ControlChangedEvent
        | ModeChangedEvent
        | PhaseChangedEvent
        | WarningEvent
        | PowerOffEvent
        | LockedEvent
        | UnlockedEvent
        | PoseChangedEvent,
        Field(discriminator="kind"),
    ]
    """
    이벤트 (`kind`로 가른다, 0023의 2).
    """


class Welcome(BaseModel):
    """
    인사의 답
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["welcome"] = "welcome"
    api_version: str
    """
    컨트롤러가 쓰는 API 판
    """
    session: Annotated[int, Field(ge=0)]
    """
    이 연결의 번호 (이벤트와 조종권 주인에 보인다)
    """
    robot: str
    """
    셀 안에서 이 로봇을 부르는 이름 (설치 설정). 버스 키에도 쓴다 (0046의 2의 셀)
    """
    tool: str
    """
    단 도구의 이름 (설치 설정)
    """
    controller: str
    """
    컨트롤러 프로그램과 커밋 (기록에 남긴다)
    """
    backend: Backend
    """
    서보 자리에 붙은 것
    """
    kinematics_hash: str
    """
    로봇 모델(설계 값, 보정 결과, 단 도구)의 지문: 관절 원점, 플랜지, 도구 끝점 [m]을 JSON 배열로 쓴 글의
    SHA-256 앞 8자리. 상태의 링크 자리와 끝점은 이 모델로 계산한다
    """
    collision_hash: str
    """
    부딪힘 검사 형상의 지문: `data/collision/`의 파일(자리와 내용, 줄바꿈은 LF)의 SHA-256 앞 8자리
    """
    installation_hash: str
    """
    설치 설정의 지문: 줄바꿈을 LF로 맞춘 글의 SHA-256 앞 8자리 (0047의 7)
    """
    calibration_hash: str
    """
    관절 각 보정의 지문 (0049의 5): 보정 결과 파일과 무게 모형의 지문. 보정을 껐으면 `none`
    """
    base: Pose
    """
    셀 좌표계에서 본 베이스 자세 (설치 설정의 `[base]`): 셀 좌표계의 자세를 이 컨트롤러의 베이스 좌표계로
    바꾼다 (0050의 3)
    """
    poses: list[str]
    """
    이름 붙은 자세: 로봇 설정의 공통 자세(`rest`, `rest_above`, `home`), 설치 설정에 준비 자세가 있으면
    `ready`. 응용 자세는 바뀌므로 자세 목록으로 묻고 응용 자세 바뀜 이벤트로 안다
    """
    limits: Limits
    """
    한계와 단의 값: 화면이 색과 조그 단의 값을 그린다 (로봇 설정, 0048의 8)
    """
    geometry: Geometry
    """
    3D에 그릴 로봇과 설치의 생김새: 관절 축, 직교 조그의 쪽, 안전 평면 (0048의 5)
    """
    cameras: list[CameraInfo]
    """
    화면이 볼 카메라 (설치 설정, 0048의 5): 카메라 파이가 미리보기를 직접 낸다 (0044의 5)
    """


class Reply(BaseModel):
    """
    명령의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    code: ReplyCode
    detail: str | None = None
    """
    안 된 까닭 (사람이 읽는 글)
    """
    result: Welcome | PlanResult | RobotModel | PosesResult | None = None
    """
    결과가 있는 명령의 결과
    """


class ReplyMsg(BaseModel):
    """
    명령의 답: 봉투의 `id`가 명령의 번호다
    """

    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    것을 버린다)
    """
    t: Annotated[int, Field(ge=0)]
    """
    보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    값을 읽은 박자의 때다
    """
    type: Literal["reply"] = "reply"
    body: Reply


type Message = Annotated[
    ToCameraEnvelope
    | HelloMsg
    | SubscribeMsg
    | TakeControlMsg
    | ReleaseControlMsg
    | EnableMsg
    | SetModeMsg
    | WakeMsg
    | WakeAboveMsg
    | RestMsg
    | ShutdownMsg
    | RecoverMsg
    | MoveJointMsg
    | MoveLineMsg
    | GripperOpenMsg
    | GripperGraspMsg
    | GripperReleaseMsg
    | PauseMsg
    | ResumeMsg
    | StopMsg
    | ClearQueueMsg
    | SetSpeedMsg
    | JogMsg
    | JogStepMsg
    | PingMsg
    | NotePoseMsg
    | RobotModelMsg
    | PlanMsg
    | RunPlanMsg
    | PoseSetMsg
    | PoseDeleteMsg
    | PoseListMsg
    | LockMsg
    | UnlockMsg
    | RelayConfirmMsg
    | SetPayloadMsg
    | ReplyMsg
    | StateMsg
    | EventMsg
    | CameraFrameMsg
    | CameraStatusMsg,
    Field(discriminator="type", title="Message"),
]
"""
어느 쪽 메시지든 (기록을 읽을 때 쓴다): 손님과 컨트롤러, 카메라 파이와 화면. 정의 파일의 뿌리다.
"""


API_VERSION = "0.26"
"""이 타입을 뽑은 API 판 (crates/api의 API_VERSION)"""
