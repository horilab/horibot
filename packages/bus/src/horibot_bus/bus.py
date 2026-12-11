# 뽑은 파일이다. 고치지 않는다: 원본은 crates/api의 bus(버스 메시지, 0050)이고, `uv run tools/api_types.py`로
# 다시 만든다. 봉투는 타입 별칭이라 pydantic.TypeAdapter로 읽고 쓴다. 쓸 때는 exclude_none=True로 없는 칸을
# 뺀다. 판, 정의 지문, 키 표, 시간 값은 맨 아래에 있다.

from __future__ import annotations

from enum import StrEnum
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field


class ReleaseControlMsg(BaseModel):
    """
    조종권 돌려주기 (request)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["release_control"] = "release_control"


class LeaseMsg(BaseModel):
    """
    임대 신호 (lease, 흘림): 쥔 모듈이 [`LEASE_PERIOD_MS`]마다 보낸다. 게임의 생각과 따로 도는 스레드가 보낸다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["lease"] = "lease"


class ClearQueueMsg(BaseModel):
    """
    줄 비우기 (request): 아직 시작하지 않은 명령을 버린다 (도는 명령은 끝까지 간다)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["clear_queue"] = "clear_queue"


class RestMsg(BaseModel):
    """
    쉬러 보내기 (request): 장면을 피하는 길로 쉬는 자세 위까지 간 뒤, 컨트롤러가 J2만 움직여 앉고 토크를 끈다.
    그리퍼가 물건을 쥐었으면 받지 않는다. 앉은 뒤에도 조종권과 자동 모드가 남는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["rest"] = "rest"


class StopMsg(BaseModel):
    """
    정지 (stop, cell/stop, 흘림): 누구나. 감속해 서고 줄을 비우며 조종권이 풀린다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["stop"] = "stop"


class SceneClearMsg(BaseModel):
    """
    장면을 비운다 (cell/scene). 붙인 물체도 뗀다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_clear"] = "scene_clear"


class TakeControl(BaseModel):
    """
    조종권 받기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    app: str
    """
    응용 이름: 응용 자세의 이름 공간이다 (`jenga` → `jenga/…`). 소문자, 숫자, `-`, `_`
    """


type QDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


class WaypointsMove(BaseModel):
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
    모서리에서 겹치는 거리의 상한 [mm] (0 ~ 100, 0033의 블렌드): 로봇 모듈이 이 값, 5, 0의 차례로 계획해 장면과
    견주고 처음 지나는 값으로 간다. 꺾인 길에서 팔이 벗어나는 양은 쓴 값 안이다. 없으면 0 (경유 자세마다 선다)
    """


class JointsGoal(BaseModel):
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


class PoseGoal(BaseModel):
    """
    끝점 자세 (셀 좌표계): `near_deg`에 가장 가까운 IK 해로 가고, 없으면 앞 자세(줄의 앞 명령이 끝나는 자세, 줄이
    비었으면 지금 자세)에 가장 가까운 해다. 로봇 모듈은 팔 꼴을 스스로 바꾸지 않는다: 그 해의 길이 막히면 까닭과
    함께 거절하고, 다른 꼴로 다시 묻는 것은 응용이 한다 (UR의 `qnear`, 0055)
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
    near_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    기준 자세 [°], J1 ~ J6: 이 관절 각에 가장 가까운 해를 쓴다. 직선 이동은 받지 않는다 (출발한 꼴을 지키며
    푼다)
    """


class NamedGoal(BaseModel):
    """
    이름 붙은 자세: 공통 자세(`rest`, `rest_above`, `home`, 설치 설정에 있으면 `ready`)나 응용 자세(`<응용>/<자세>`)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["named"] = "named"
    name: str
    """
    자세 이름
    """


class OffsetFrame(StrEnum):
    """
    끝점을 옮기는 좌표계.
    """

    cell = "cell"
    """
    셀 좌표계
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


class TouchPair(BaseModel):
    """
    닿아도 되는 짝 하나: 이 이동 동안 이 짝은 보지 않는다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    arm: str
    """
    팔 쪽: `손가락`(그리퍼의 두 손가락)이나 붙인 물체 이름
    """
    object: str
    """
    물체 쪽: 장면의 물체 이름이나 묶음 이름, 또는 `책상`. 책상과는 붙인 물체만 짝이 된다: 손가락과 책상 사이는
    컨트롤러가 늘 제 여유(로봇 설정의 margin_mm)로 막는다
    """


class MarginOverride(BaseModel):
    """
    이 이동 동안 물체의 여유를 바꾼다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    object: str
    """
    물체 이름이나 묶음 이름
    """
    margin_mm: float
    """
    이 이동 동안 쓸 여유 [mm]
    """


class Keep(BaseModel):
    """
    든 물체의 방향 조건 (0055의 2): 가는 내내 `frame`의 축 `axis`와 셀 좌표계의 방향 `toward` 사이의 각이 `max_deg`를
    넘지 않는다. 축 하나와 방향 하나의 각만 묶으므로 `toward` 둘레로 도는 것은 자유다. 로봇 모듈이 길을 따라 보정
    기구학으로 잰다 (컨트롤러는 모른다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    frame: str | None = None
    """
    붙인 물체 이름. 없으면 도구 좌표계 (끝점)
    """
    axis: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    그 좌표계의 축 (0이 아닌 벡터, 길이는 상관없다). 블록이면 윗면 법선
    """
    toward: Annotated[list[float] | None, Field(max_length=3, min_length=3)] = None
    """
    셀 좌표계의 방향 (0이 아닌 벡터, 길이는 상관없다). 없으면 위 (+z)
    """
    max_deg: float
    """
    넘지 않을 각 [°] (0 초과 180 이하)
    """


class ChainFingersStep(BaseModel):
    """
    그리퍼 열림 폭 바꾸기 [mm]: 그 뒤 이동은 이 폭의 손가락으로 본다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["fingers"] = "fingers"
    width_mm: float


class ChainAttachStep(BaseModel):
    """
    장면의 물체를 그 자세의 도구에 붙인다 (이 사슬 안에서만): 그 뒤 이동은 붙인 물체도 본다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["attach"] = "attach"
    name: str


class ChainDetachStep(BaseModel):
    """
    붙인 물체를 그 자세의 자리에 둔다 (이 사슬 안에서만)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["detach"] = "detach"
    name: str


class IkQuery(BaseModel):
    """
    IK 물음: 끝점 자세(셀 좌표계)의 관절 각 해.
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
    near_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    기준 자세 [°]. 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    """
    all: bool
    """
    관절 한계 안의 해를 모두 답한다. 거짓이면 가장 가까운 해 하나다 (UR과 같다)
    """


class FkQuery(BaseModel):
    """
    FK 물음: 관절 각의 끝점 자세.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]
    """


class GripperOpenCmd(BaseModel):
    """
    열기: 이 폭으로 연다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["open"] = "open"
    width_mm: float | None = None
    """
    열림 폭 [mm]. 없으면 다 연다
    """
    queued: bool
    """
    줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직이고, 줄에 응용 명령이 있으면 받지 않는다
    (줄의 이동은 지금 폭으로 검사했다)
    """


class GripperGraspCmd(BaseModel):
    """
    잡기: 이 폭을 향해 간다. 그 전에 막혀 서면 잡은 것이고, 이 폭에 닿으면 못 잡은 것이다 (줄에 세웠으면 줄을
    멈춘다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["grasp"] = "grasp"
    width_mm: float
    """
    향하는 폭 [mm]
    """
    outward: bool
    """
    벌려 잡기: 넓히는 쪽으로 간다 (블록 홈에 손가락을 넣고 벌린다). 거짓이면 닫아 잡는다
    """
    queued: bool
    """
    줄에 세운다 (거짓은 열기와 같다)
    """


class GripperReleaseCmd(BaseModel):
    """
    쥔 것 풀기: 잡은 쪽의 반대로 간다 (벌려 잡았으면 좁히고, 닫아 잡았으면 넓힌다). 과열로 선 팔에서도 사람 쪽은
    받는다 (0050의 8)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["release"] = "release"
    width_mm: float | None = None
    """
    풀어 갈 폭 [mm]. 없으면 잡은 폭에서 로봇 설정의 풀기 거리만큼 반대로
    """
    queued: bool
    """
    줄에 세운다 (거짓은 열기와 같다)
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


class BoxShape(BaseModel):
    """
    상자: 물체 좌표계의 원점이 가운데이고 모서리가 축을 따른다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["box"] = "box"
    size_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    x, y, z 길이 [mm]
    """


type PiecesMmItem = Annotated[list[float], Field(max_length=3, min_length=3)]


class ConvexShape(BaseModel):
    """
    볼록 조각들: 조각마다 꼭짓점의 볼록 껍질이다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["convex"] = "convex"
    pieces_mm: list[list[PiecesMmItem]]
    """
    조각마다 꼭짓점 (물체 좌표계 [mm])
    """


class SceneRemove(BaseModel):
    """
    장면에서 빼기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    names: list[str]
    """
    물체 이름이나 묶음 이름
    """


class SceneMove(BaseModel):
    """
    물체 옮기기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    pose: Pose
    """
    새 자세 (셀 좌표계)
    """


class SceneAttach(BaseModel):
    """
    물체를 도구에 붙이기: 붙인 때의 도구와 물체 사이 자세를 그대로 들고 다닌다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    robot: str
    """
    붙일 로봇 이름
    """
    mass_g: float
    """
    물체의 무게 [g]: 컨트롤러의 관절 각 보정에 든 짐으로 간다 (J5가 물러서 블록 하나에도 손끝이 밀린다, 0050의 8)
    """
    center_mm: Annotated[list[float] | None, Field(max_length=3, min_length=3)] = None
    """
    무게 중심 (물체 좌표계 [mm]). 없으면 물체 좌표계의 원점
    """


class SceneDetach(BaseModel):
    """
    붙인 물체 떼기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str


class ClockMsg(BaseModel):
    """
    버스 시각 (cell/clock): 봉투의 `t`가 그 시각이다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["clock"] = "clock"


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


class Blocked(BaseModel):
    """
    막힌 곳.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    arm: str
    """
    팔 쪽
    """
    other: str
    """
    짝
    """
    distance_mm: float
    """
    거리 [mm] (겹쳤으면 0)
    """
    margin_mm: float
    """
    그 짝의 여유 [mm]
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    막힌 자세 [°]
    """
    along: float
    """
    길의 어디: 0(시작) ~ 1(끝)
    """


class Tilt(BaseModel):
    """
    방향 조건으로 잰 길에서 가장 기운 곳.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    angle_deg: float
    """
    기운 각 [°]: `axis`와 `toward` 사이
    """
    max_deg: float
    """
    받는 각 [°] (조건의 `max_deg`)
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    그 자세 [°]
    """
    along: float
    """
    길의 어디: 0(시작) ~ 1(끝). 막힌 곳의 `along`과 같은 잣대다
    """


class SceneResult(BaseModel):
    """
    장면을 바꾼 뒤의 지문
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["scene"] = "scene"
    fingerprint: str


type WaypointsDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


class Nearness(BaseModel):
    """
    가장 빠듯한 짝.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    arm: str
    """
    팔 쪽 (부딪힘 검사의 부품 이름 `<묶음>/<부품>`이나 붙인 물체 이름)
    """
    other: str
    """
    짝 (물체 이름, 부품 이름, 안전 평면 이름 "책상"·"벽")
    """
    slack_mm: float
    """
    남는 거리 [mm]: 거리에서 그 짝의 여유를 뺀 값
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


class PathAnswer(BaseModel):
    """
    길 찾기와 길 보기의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    found: bool
    """
    지나는 길이 있다
    """
    direct: bool
    """
    곧은 길(관절 이동 하나)로 지난다
    """
    waypoints_deg: list[WaypointsDegItem]
    """
    지나는 관절 자세 [°]: 경유 자세와 끝 자세 (시작 자세는 빼고. 정밀하게 서기면 다가가는 자리가 든다). 찾지
    못했으면 빈 목록
    """
    nearest: Nearness | None = None
    """
    길에서 가장 빠듯한 짝
    """
    blocked: Blocked | None = None
    """
    막힌 곳: 찾지 못했거나(찾기) 곧은 길이 막혔을 때(보기)
    """
    bands: list[TorqueBand]
    """
    정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
    """
    tilt: Tilt | None = None
    """
    방향 조건이 있으면 가장 기운 곳: 찾았으면 그 길에서, 방향 조건에 막혔으면 막힌 길에서 (장면에 막혀 재지
    못했으면 없다)
    """


class ChainStepAnswer(BaseModel):
    """
    사슬의 걸음 하나의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    ok: bool
    """
    지난다 (이동이 아닌 걸음은 받으면 참)
    """
    end_deg: Annotated[list[float] | None, Field(max_length=6, min_length=6)] = None
    """
    이동의 끝 자세 [°]
    """
    duration_s: float | None = None
    """
    이동의 시간 [s] (속도 비율 100%에서)
    """
    nearest: Nearness | None = None
    """
    이동에서 가장 빠듯한 짝 (장면 검사)
    """
    controller_nearest: str | None = None
    """
    컨트롤러가 본 로봇 자신·책상·벽에서 가장 가까웠던 것 (사람이 읽는 글)
    """
    blocked: Blocked | None = None
    """
    장면 검사에 막힌 곳
    """
    tilt: Tilt | None = None
    """
    방향 조건이 있으면 이동에서 가장 기운 곳 (넘었으면 이 걸음이 막혔다)
    """
    refused: str | None = None
    """
    받지 않은 까닭: 컨트롤러가 계획하지 않았거나(로봇 자신·책상·벽, 관절 한계 등) 걸음이 틀렸다 (사람이 읽는 글)
    """


type SolutionsDegItem = Annotated[list[float], Field(max_length=6, min_length=6)]


class IkAnswer(BaseModel):
    """
    IK 물음의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    solutions_deg: list[SolutionsDegItem]
    """
    관절 한계 안의 해 [°]: 기준 자세에 가까운 차례 (관절마다 각 차의 제곱 합). 첫 해가 이동이 쓰는 해다. 닿지
    않으면 빈 목록
    """


class FkAnswer(BaseModel):
    """
    FK 물음의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    pose: Pose
    """
    끝점 자세 (셀 좌표계): IK 물음과 이동이 받는 끝점 자세와 같은 약속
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


class LeaseHolder(BaseModel):
    """
    조종권(임대)을 쥔 응용.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    module: str
    """
    쥔 모듈
    """
    app: str
    """
    응용 이름 (응용 자세의 이름 공간)
    """


class RequestFailedEvent(BaseModel):
    """
    명령을 끝내지 못했다 (못 잡음, 보호 정지, 고장). 줄의 남은 명령은 버렸다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["failed"] = "failed"
    module: str
    request: Annotated[int, Field(ge=0)]
    detail: str
    """
    사람이 읽는 까닭
    """


class RequestCancelledEvent(BaseModel):
    """
    명령을 시작하지 않고 버렸다 (정지, 줄 비우기, 앞 명령의 실패, 사람이 조종권을 가져감)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["cancelled"] = "cancelled"
    module: str
    request: Annotated[int, Field(ge=0)]


class LeaseLostEvent(BaseModel):
    """
    임대 신호가 끊겨 로봇 모듈이 팔을 세우고 조종권을 놓았다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["lease_lost"] = "lease_lost"
    module: str
    """
    임대를 쥐었던 모듈
    """


class ControllerLinkEvent(BaseModel):
    """
    컨트롤러 연결이 끊겼거나 다시 붙었다. 끊긴 동안은 명령을 받지 않는다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["controller_link"] = "controller_link"
    connected: bool
    detail: str | None = None
    """
    사람이 읽는 글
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


class GripEnd(BaseModel):
    """
    그리퍼가 선 결과.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    grasped: bool
    """
    막혀 섰다 (잡았다)
    """
    width_mm: float
    """
    선 자리의 열림 폭 [mm]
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


class AttachedObject(BaseModel):
    """
    붙인 물체 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    robot: str
    """
    붙인 로봇
    """
    mass_g: float
    """
    무게 [g]
    """
    center_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    무게 중심 (물체 좌표계 [mm])
    """


class ExposureAny(BaseModel):
    """
    아무 장
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["any"] = "any"


class ExposureSettled(BaseModel):
    """
    자동 노출이 가라앉은 장: 그 장까지 잇단 세 장의 노출 시간과 게인이 5 % 안
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["settled"] = "settled"


class ExposureValue(BaseModel):
    """
    준 노출의 5 % 안 (게인을 주면 게인도)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["value"] = "value"
    exposure_us: float
    gain: float | None = None


class ExposureAuto(BaseModel):
    """
    자동 노출과 자동 화이트밸런스
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["auto"] = "auto"


class ExposureLock(BaseModel):
    """
    마지막 장의 노출·게인·화이트밸런스로 고정
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["lock"] = "lock"


class ExposureFixed(BaseModel):
    """
    준 값으로 고정 (화이트밸런스는 빼도 된다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["fixed"] = "fixed"
    exposure_us: float
    gain: float
    white_balance: float | None = None


class PreviewQuery(BaseModel):
    """
    미리보기 묻기: 장 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    after: Annotated[int | None, Field(ge=0)] = None
    """
    이 장 번호 뒤의 장. 없으면 가장 새 장이다
    """
    timeout_ms: Annotated[int | None, Field(ge=0)] = None
    """
    기다림 상한 [ms]. 없으면 2000이다
    """


class CameraSource(StrEnum):
    """
    원천의 종류.
    """

    pi = "pi"
    """
    카메라 파이의 원본 (ZMQ, 0039)
    """
    preview = "preview"
    """
    카메라 파이의 미리보기 (WSS, 셀 카메라)
    """
    replay = "replay"
    """
    기록 재생 (리허설): 물음의 이름표로 그 판의 같은 이름표 장을 낸다
    """
    fake = "fake"
    """
    시험용 가짜 (번호가 든 장)
    """
    simulation = "simulation"
    """
    시뮬레이션의 카메라 그림
    """


class PixelFormat(StrEnum):
    """
    화소의 꼴 (카메라가 낸 그대로).
    """

    z16 = "z16"
    """
    깊이: 화소마다 u16 (리틀 엔디언), 한 칸이 `depth_scale_m`
    """
    uyvy = "uyvy"
    """
    화소 둘이 4바이트 (U Y V Y): D405의 왼쪽 눈 영상
    """
    yuyv = "yuyv"
    """
    화소 둘이 4바이트 (Y U Y V): D405의 컬러
    """
    bgr8 = "bgr8"
    """
    화소마다 3바이트 (B G R): 기록 재생이 낸 왼쪽 눈 영상과 컬러 (기록의 PNG를 푼 것이라 카메라 꼴이 아니다)
    """
    jpeg = "jpeg"
    """
    JPEG 파일 하나
    """


class LensValues(BaseModel):
    """
    렌즈 값 (카메라가 낸 공장 캘리브레이션).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    fx: float
    """
    초점 거리와 주점 [화소]
    """
    fy: float
    cx: float
    cy: float
    model: str
    """
    왜곡 모형 이름 (librealsense의 이름, `distortion.brown_conrady` 등)
    """
    coeffs: list[float]
    """
    왜곡 계수
    """


class StreamExtrinsic(BaseModel):
    """
    흐름 사이 외부 값: `from` 흐름의 점을 `to` 흐름의 좌표로.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    from_: Annotated[str, Field(alias="from")]
    to: str
    rotation: Annotated[list[float], Field(max_length=9, min_length=9)]
    """
    회전 아홉 값 (열 차례, librealsense)
    """
    translation_m: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    옮김 [m]
    """


class CameraExposure(BaseModel):
    """
    장의 노출 (카메라가 장에 실은 메타데이터). 모르는 값은 없다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    exposure_us: float | None = None
    gain: float | None = None
    auto_exposure: bool | None = None
    white_balance: float | None = None


class LosslessPolicy(StrEnum):
    """
    무손실 장을 쓰는 법.
    """

    off = "off"
    """
    쓰지 않는다
    """
    asked = "asked"
    """
    물음에 답한 장만 (게임의 기본)
    """
    all = "all"
    """
    받은 장을 다 (데이터 판)
    """


class RecordState(BaseModel):
    """
    기록 상태 ("기록 중"은 화면이 이것으로 보인다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    writing: bool
    """
    지금 쓴다 (기록 설정이 켜져 있고 멈춤 조건이 아니다)
    """
    paused: str | None = None
    """
    멈춘 까닭 (팔이 꺼졌다, 사람 확인 잠금, 로봇 상태를 모른다). 쓰거나 기록이 꺼져 있으면 없다
    """
    saved: Annotated[int, Field(ge=0)]
    """
    쓴 무손실 장
    """
    dropped: Annotated[int, Field(ge=0)]
    """
    쓰기가 못 따라가 버린 무손실 장
    """
    video: Annotated[int, Field(ge=0)]
    """
    흘린 영상 장
    """


class PlaneHead(BaseModel):
    """
    장 묻기의 답 하나의 머리: 흐름 하나의 바이트가 뒤에 붙는다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    frame: Annotated[int, Field(ge=0)]
    """
    카메라 모듈이 매긴 장 번호 (뜰 때 0부터)
    """
    index: Annotated[int, Field(ge=0)]
    """
    물음의 몇째 장인가 (0부터)
    """
    stream: str
    """
    흐름 이름
    """
    format: PixelFormat
    width: Annotated[int, Field(ge=0)]
    """
    크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]
    bytes: Annotated[int, Field(ge=0)]
    """
    뒤에 붙은 바이트 수
    """
    captured_ms: float
    """
    찍은 때 [ms] (버스 시각): 깊이 장의 노출 가운데. 카메라가 알려 주지 않으면 원천이 장을 받은 때다
    """
    captured_source_s: float | None = None
    """
    찍은 때 [s] (원천의 시계: 카메라 파이의 유닉스 시각). 모르면 없다
    """
    clock_bound_ms: float | None = None
    """
    원천 시계를 버스 시각으로 바꾼 오차 한도 [ms]. 모르면 없다
    """
    exposure: CameraExposure | None = None
    """
    이 장의 노출
    """
    mode: str | None = None
    """
    모드 (`1280x720@5+ir`)
    """
    depth_scale_m: float | None = None
    """
    깊이 한 칸 [m] (깊이 흐름만)
    """
    early: bool | None = None
    """
    물은 시각이 버퍼보다 앞이어서 버퍼의 가장 이른 장부터 답했다
    """
    tag: str | None = None
    """
    물음의 이름표
    """


class PictureHead(BaseModel):
    """
    JPEG 장 하나의 머리 (미리보기의 답, 영상 흘림).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    frame: Annotated[int, Field(ge=0)]
    """
    카메라 모듈이 매긴 장 번호 ([`PlaneHead::frame`]과 같은 번호)
    """
    stream: str
    """
    흐름 이름 (손목 영상은 `left`, 셀은 `color`)
    """
    captured_ms: float
    """
    찍은 때 [ms] (버스 시각)
    """
    width: Annotated[int, Field(ge=0)]
    """
    크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]
    bytes: Annotated[int, Field(ge=0)]
    """
    뒤에 붙은 JPEG 바이트 수
    """
    quality: Annotated[int | None, Field(ge=0, le=255)] = None
    """
    JPEG 품질: 카메라 모듈이 눌렀으면 그 값, 카메라가 낸 JPEG 그대로면 없다
    """


class CameraReply(BaseModel):
    """
    조작의 답, 장을 다 내지 못한 장 묻기와 미리보기의 끝.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    code: ReplyCode
    """
    받았다(`ok`), 지금 받지 않는다(`bad_state`: 장이 오지 않는다), 값이 틀렸다(`bad_value`), 그 밖(`failed`: 기다림
    상한을 넘었다, 원천이 거절했다)
    """
    detail: str | None = None
    """
    안 된 까닭 (사람이 읽는 글)
    """
    first_frame: Annotated[int | None, Field(ge=0)] = None
    """
    조작: 새 값이 실린 첫 장의 번호
    """
    exposure: CameraExposure | None = None
    """
    조작: 지금 노출 (그 첫 장의 노출)
    """
    mode: str | None = None
    """
    조작: 지금 모드
    """


class TargetKind(StrEnum):
    """
    표적 종류.
    """

    board = "board"
    """
    가진 ChArUco 보드 (7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50): 그때그때 책상에 놓는다
    """


class SeenPlane(BaseModel):
    """
    설치 설정의 평면(책상)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["plane"] = "plane"
    plane: str
    """
    평면 이름 (설치 설정, `table`)
    """
    normal: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    법선 (카메라 좌표의 단위 벡터, 평면에서 카메라 쪽)
    """
    distance_mm: float
    """
    카메라에서 평면까지의 거리 [mm]
    """
    points: Annotated[int, Field(ge=0)]
    """
    맞춘 점의 수
    """
    tilt_deg: Annotated[list[float], Field(max_length=2, min_length=2)]
    """
    이 사진에서 고친 기울기 [°] (셀 x축, y축 성분, [`Baseline::tilt_deg`]와 같은 셈)
    """
    dz_mm: float
    """
    이 사진에서 고친 높이 [mm] ([`Baseline::dz_mm`]와 같은 셈)
    """


class SeenLandmark(BaseModel):
    """
    물체 하나를 카메라 좌표에서 본 자세
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["landmark"] = "landmark"
    object: str
    """
    물체 종류 (`block`, `slot`)
    """
    number: Annotated[int, Field(ge=0)]
    """
    구간 안의 물체 번호
    """
    pose: Pose
    """
    카메라 좌표에서 본 물체 [mm]
    """
    confidence: float
    """
    믿음 (0 ~ 1)
    """


class SeenContact(BaseModel):
    """
    지킴이가 선 자리 (닿은 면)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["contact"] = "contact"
    tip_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    선 자리의 끝점 [mm] (셀 좌표, 로봇 모델)
    """
    surface: str
    """
    닿은 면 (장면 물체의 이름과 면)
    """


type Id = Annotated[int, Field(ge=0)]


type Pixel = Annotated[list[float], Field(max_length=2, min_length=2)]


class SeenTarget(BaseModel):
    """
    표적의 모서리
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["target"] = "target"
    target: TargetKind
    stream: str
    """
    흐름
    """
    ids: list[Id]
    """
    모서리 번호
    """
    pixels: list[Pixel]
    """
    화소 [x, y] (사진 그대로)
    """


type Finger = Annotated[list[float], Field(max_length=2, min_length=2)]


class SeenTool(BaseModel):
    """
    사진 속 손가락
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["tool"] = "tool"
    stream: str
    """
    흐름
    """
    fingers: list[Finger]
    """
    손가락 끝의 화소 [x, y] (사진 그대로, 왼쪽 손가락부터)
    """


class Landmark(BaseModel):
    """
    물체 하나를 카메라 좌표에서 본 자세.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    object: str
    """
    물체 종류 (`block`, `slot`)
    """
    number: Annotated[int, Field(ge=0)]
    """
    구간 안의 물체 번호
    """
    pose: Pose
    """
    카메라 좌표에서 본 물체 [mm]
    """
    confidence: float
    """
    믿음 (0 ~ 1)
    """


class CalibrationState(StrEnum):
    """
    모듈이 하는 일.
    """

    idle = "idle"
    """
    쉼: 묶음을 내고 물음에 답한다
    """


class CameraUse(BaseModel):
    """
    카메라 하나에 내는 묶음.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    셀 안의 자리 이름 (`wrist`, `cell`)
    """
    values: str | None = None
    """
    내는 묶음의 지문. 보관함에 그 카메라의 묶음이 없으면 없다
    """
    usable: bool
    """
    쓸 수 있다 ([`CameraValues::usable`])
    """
    reason: str | None = None
    """
    쓸 수 없는 까닭
    """


class ValuesPair(BaseModel):
    """
    짝: 컨트롤러 값의 지문 둘 (로봇 정보의 `calibration_hash`, `kinematics_hash`).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    calibration_hash: str
    """
    관절 각 보정의 지문 (보정을 껐으면 `none`)
    """
    kinematics_hash: str
    """
    기구학 지문
    """


class ModeLens(BaseModel):
    """
    한 모드, 한 흐름의 렌즈 값.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    mode: str
    """
    모드 (`1280x720@5+ir`)
    """
    stream: str
    """
    흐름 (`color`, `depth`, `left`)
    """
    width: Annotated[int, Field(ge=0)]
    """
    크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]
    lens: LensValues
    factory: bool
    """
    카메라의 공장 값이다 (거짓이면 다시 푼 값)
    """


class Residual(BaseModel):
    """
    남은 어긋남 표의 줄: 한 보기 자세.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    pose: str
    """
    보기 자세 이름
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]: 관절마다 [`SAME_POSE_DEG`] 안이면 같은 자세다
    """
    shift_mm: Annotated[list[float], Field(max_length=2, min_length=2)]
    """
    책상 위 옮김 [mm] (셀 x, y)
    """
    turn_deg: float
    """
    셀 원점 둘레의 돌림 [°] (셀 z축). 돌린 뒤 옮긴다
    """


class Baseline(BaseModel):
    """
    바탕 값의 줄: 한 보기 자세에서 책상 평면으로 고친 양의 가운데 값.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    pose: str
    """
    보기 자세 이름
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    관절 각 [°]
    """
    tilt_deg: Annotated[list[float], Field(max_length=2, min_length=2)]
    """
    고친 기울기 [°]: 책상 법선을 셀 +z로 보내는 가장 작은 돌림의 돌림 벡터 (셀 x축, y축 성분)
    """
    dz_mm: float
    """
    고친 높이 [mm]: 책상 평면에서 잰 카메라 높이 − 팔이 셈한 카메라 높이
    """
    count: Annotated[int, Field(ge=0)]
    """
    가운데 값을 낸 사진 수
    """


class ValuesSource(BaseModel):
    """
    묶음의 출처.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    note: str
    """
    사람이 읽는 글: 어떻게 냈나, 풀이의 남은 오차, 확인 결과
    """
    records: list[str] | None = None
    """
    낸 기록 (판 폴더 이름)
    """
    date: str
    """
    낸 날 (`2026-12-04`)
    """


class TargetSeen(BaseModel):
    """
    장 하나에서 찾은 표적.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    target: TargetKind
    camera: str
    """
    카메라
    """
    frame: Annotated[int, Field(ge=0)]
    """
    본 장 (카메라 모듈의 장 번호)
    """
    captured_ms: float
    """
    찍은 때 [ms] (버스 시각)
    """
    mode: str | None = None
    """
    모드 (`1280x720@5+ir`). 모르면 없다
    """
    stream: str
    """
    흐름
    """
    width: Annotated[int, Field(ge=0)]
    """
    크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]
    ids: list[Id]
    """
    찾은 모서리 번호 (보드의 칸 모서리 번호, 0부터)
    """
    pixels: list[Pixel]
    """
    모서리의 화소 [x, y]: 사진 그대로다 (왜곡을 펴지 않았다)
    """


class TakeControlMsg(BaseModel):
    """
    조종권 받기 (request): 임대를 연다. 받으면 임대 신호를 보낸다. 사람 쪽이 쥐었거나 다른 모듈이 임대 중이면 받지
    않는다. 응용의 움직이는 명령은 컨트롤러가 자동 모드일 때만 받는다 (0047의 3)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["take_control"] = "take_control"
    body: TakeControl


class IkMsg(BaseModel):
    """
    IK 물음 (request): 끝점 자세의 해를 기준 자세에 가까운 차례로 답한다. 관절 한계만 보고 장면은 보지 않는다.
    움직이지 않고 조종권 없이 묻는다 (UR의 `get_inverse_kin`, 0055)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["ik"] = "ik"
    body: IkQuery


class FkMsg(BaseModel):
    """
    FK 물음 (request): 관절 각의 끝점 자세(셀 좌표계)를 IK와 같은 기구학(보정한 축 기울기, 도구)으로 답한다.
    움직이지 않고 조종권 없이 묻는다 (UR의 `get_forward_kin`, 0055). 응용이 셈한 자세의 끝점을 알아 탑을 따라
    옮길 때 쓴다 (jenga 2026-12-12)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["fk"] = "fk"
    body: FkQuery


class GripperMsg(BaseModel):
    """
    그리퍼 (request)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["gripper"] = "gripper"
    body: Annotated[
        GripperOpenCmd | GripperGraspCmd | GripperReleaseCmd,
        Field(discriminator="kind"),
    ]
    """
    그리퍼 명령 (`kind`로 가른다).
    """


class SetSpeedMsg(BaseModel):
    """
    속도 비율 (request)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["set_speed"] = "set_speed"
    body: SetSpeed


class PoseSetMsg(BaseModel):
    """
    응용 자세 넣기·고치기 (request): 자기 응용의 이름 공간만 (이름의 응용이 조종권을 받을 때 댄 응용 이름이어야
    한다)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["pose_set"] = "pose_set"
    body: PoseSet


class PoseDeleteMsg(BaseModel):
    """
    응용 자세 지우기 (request): 자기 응용의 이름 공간만
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["pose_delete"] = "pose_delete"
    body: PoseName


class PoseListMsg(BaseModel):
    """
    자세 목록 (request): 조종권 없이 묻는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["pose_list"] = "pose_list"
    body: PoseList


class LockMsg(BaseModel):
    """
    사람 확인 잠금 걸기 (request): 사람 쪽 신호로만 풀린다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["lock"] = "lock"
    body: Lock


class ConfirmMsg(BaseModel):
    """
    사람 확인 (confirm, cell/confirm, 흘림): 백엔드만. 사람 확인 잠금을 푼다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["confirm"] = "confirm"
    body: Confirm


class SceneRemoveMsg(BaseModel):
    """
    장면에서 물체를 뺀다 (cell/scene)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_remove"] = "scene_remove"
    body: SceneRemove


class SceneMoveMsg(BaseModel):
    """
    물체를 옮긴다 (cell/scene)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_move"] = "scene_move"
    body: SceneMove


class SceneAttachMsg(BaseModel):
    """
    물체를 로봇의 도구에 붙인다 (cell/scene): 닿은 채로 붙여도 된다. 무게는 컨트롤러의 보정에 든 짐으로 간다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_attach"] = "scene_attach"
    body: SceneAttach


class SceneDetachMsg(BaseModel):
    """
    붙인 물체를 지금 자리에 둔다 (cell/scene): 닿은 채로 떼어도 된다. 든 짐이 지워진다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_detach"] = "scene_detach"
    body: SceneDetach


class OffsetGoal(BaseModel):
    """
    앞 자세(줄의 앞 명령이 끝나는 자세, 줄이 비었으면 지금 자세)에서 끝점을 옮긴 곳. 방향은 그대로다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["offset"] = "offset"
    frame: OffsetFrame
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


class PathQuery(BaseModel):
    """
    길 찾기와 길 보기: 움직이지 않고 장면의 물체, 로봇 자신, 책상·벽을 본다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    from_: Annotated[JointsGoal | PoseGoal | NamedGoal | OffsetGoal | None, Field(alias="from")] = (
        None
    )
    """
    시작 자세. 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    """
    to: Annotated[JointsGoal | PoseGoal | NamedGoal | OffsetGoal, Field(discriminator="kind")]
    """
    끝 자세 (`offset`은 받지 않는다)
    """
    search: bool
    """
    길을 찾는다 (곧은 길이 막히면 피해 가는 경유 자세). 거짓이면 곧은 길(관절 이동)만 본다
    """
    touch: list[TouchPair]
    """
    닿아도 되는 짝
    """
    margins: list[MarginOverride]
    """
    바꿀 여유
    """
    precise: bool
    """
    정밀하게 서기 ([`Move::precise`]와 같다)
    """
    fingers_mm: float | None = None
    """
    그 길 동안의 그리퍼 열림 폭 [mm]. 없으면 지금 폭이고, 시작이 지금 자세가 아니면 닫음부터 다 엶까지 쓸고 간
    모양이다
    """
    keep: Keep | None = None
    """
    든 물체의 방향 조건 ([`Move::keep`]와 같다). 찾기는 표본을 조건을 지키는 손목 꼴 안에서만 뽑는다
    """


class Wake(BaseModel):
    """
    일어나기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    to: JointsGoal | PoseGoal | NamedGoal | OffsetGoal | None = None
    """
    쉬는 자세 위에서 갈 곳. 없으면 설치 설정의 준비 자세(`ready`), 그것도 없으면 홈 자세
    """


class SceneObject(BaseModel):
    """
    장면의 물체 하나: 이름 붙은 볼록 모양.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    장면에서 하나뿐인 이름
    """
    group: str | None = None
    """
    묶음 이름 (탑 등): 묶음째 바꾸고 빼고, 짝과 여유에 묶음 이름을 쓸 수 있다
    """
    margin_mm: float
    """
    팔과 둘 여유 [mm]
    """
    pose: Pose
    """
    물체 좌표계의 자세 (셀 좌표계)
    """
    shape: Annotated[BoxShape | ConvexShape, Field(discriminator="kind")]
    """
    물체의 모양 (`kind`로 가른다).
    """


class SceneGroup(BaseModel):
    """
    묶음 통째로 바꾸기: 그 묶음의 물체를 모두 빼고 이것을 넣는다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    group: str
    objects: list[SceneObject]
    """
    넣을 물체 (`group`은 비우거나 같은 묶음 이름이어야 한다)
    """


class PathResult(BaseModel):
    """
    길 찾기와 길 보기
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["path"] = "path"
    path: PathAnswer


class IkResult(BaseModel):
    """
    IK 물음
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["ik"] = "ik"
    ik: IkAnswer


class FkResult(BaseModel):
    """
    FK 물음
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["fk"] = "fk"
    fk: FkAnswer


class PosesResult(BaseModel):
    """
    자세 목록
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["poses"] = "poses"
    poses: list[NamedPose]


class MovePlan(BaseModel):
    """
    이동의 계획.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    duration_s: float
    """
    컨트롤러가 계획한 길의 시간 [s] (속도 비율 100%에서)
    """
    waypoints_deg: list[WaypointsDegItem]
    """
    지나는 관절 자세 [°]: 경유 자세와 끝 자세 (정밀하게 서기면 다가가는 자리가 든다. 직선 이동은 끝 자세만)
    """
    nearest: Nearness | None = None
    """
    길에서 가장 빠듯한 짝 (장면의 물체, 로봇 자신, 책상·벽)
    """
    bands: list[TorqueBand]
    """
    정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
    """
    tilt: Tilt | None = None
    """
    방향 조건이 있으면 길에서 가장 기운 곳
    """


class ChainAnswer(BaseModel):
    """
    사슬 물음의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    passed: bool
    """
    모든 걸음이 지난다
    """
    steps: list[ChainStepAnswer]
    """
    걸음마다의 답: 첫 막힘까지 (막힌 걸음이 마지막이다)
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


class ControllerInfo(BaseModel):
    """
    로봇 정보의 컨트롤러 쪽 (컨트롤러 인사의 답에서 온다).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    controller: str
    """
    컨트롤러 프로그램과 커밋
    """
    backend: Backend
    """
    실물인지 시뮬레이션인지
    """
    base: Pose
    """
    셀 좌표계에서 본 베이스 자세 (설치 설정)
    """
    kinematics_hash: str
    """
    로봇 모델의 지문 (설계 값, 보정 결과, 단 도구)
    """
    collision_hash: str
    """
    부딪힘 검사 형상의 지문
    """
    installation_hash: str
    """
    설치 설정의 지문
    """
    calibration_hash: str
    """
    관절 각 보정의 지문 (보정을 껐으면 `none`)
    """
    tool: str
    """
    단 도구의 이름
    """
    poses: list[str]
    """
    공통 자세의 이름 (`rest`, `rest_above`, `home`, 설치 설정에 있으면 `ready`)
    """
    temp_warn_c: float
    """
    서보 온도가 이 이상이면 알린다 [°C]: 응용의 열 거르기 기준이다
    """
    temp_rest_c: float
    """
    서보 온도가 이 이상이면 서서 식힌다 [°C] (보호 정지)
    """
    gripper_max_width_mm: float | None = None
    """
    그리퍼를 다 벌린 열림 폭 [mm]. 그리퍼가 없는 도구면 없다
    """


class SceneState(BaseModel):
    """
    장면 전체.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    objects: list[SceneObject]
    """
    물체 (붙인 물체는 지금 자리)
    """
    attached: list[AttachedObject]
    """
    붙인 물체
    """
    fingerprint: str
    """
    장면의 지문: 물체와 붙임이 바뀌면 바뀐다
    """


class PreviewMsg(BaseModel):
    """
    미리보기 (preview, 묻고 답): 이 장 번호 뒤의 장 하나 (JPEG)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["preview"] = "preview"
    body: PreviewQuery


class FramesQuery(BaseModel):
    """
    장 묻기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    after_ms: float | None = None
    """
    이 버스 시각 [ms] 뒤에 찍힌 장. 없으면 묻는 때다. 버퍼([`CAMERA_BUFFER_MS`])보다 앞이면 버퍼의 가장 이른 장부터
    답하고 머리에 `early`를 단다
    """
    count: Annotated[int, Field(ge=0)]
    """
    장 수 (1 ~ [`CAMERA_MAX_FRAMES`])
    """
    streams: list[str] | None = None
    """
    받을 흐름의 이름 (`depth`, `left`, `color`). 비면 모두
    """
    exposure: ExposureAny | ExposureSettled | ExposureValue | None = None
    """
    노출 조건. 없으면 아무 장이다
    """
    timeout_ms: Annotated[int | None, Field(ge=0)] = None
    """
    기다림 상한 [ms]. 없으면 2000 + 장 수 × 그 모드의 장 간격이다. 넘으면 낸 데까지 내고 `failed`로 끝낸다
    """
    tag: str | None = None
    """
    버티기 이름: 기록에 남고, 기록 재생 원천이 이것으로 그 판의 같은 이름표 장을 낸다
    """


class CameraControl(BaseModel):
    """
    조작: 준 것만 바꾼다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    exposure: ExposureAuto | ExposureLock | ExposureFixed | None = None
    mode: str | None = None
    """
    모드 (`1280x720@5+ir`): 카메라를 그 모드로 다시 연다
    """


class PlaneMsg(BaseModel):
    """
    장 묻기의 답 하나의 머리 (frames): 흐름 바이트가 뒤에 붙는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["plane"] = "plane"
    body: PlaneHead


class PictureMsg(BaseModel):
    """
    JPEG 장의 머리 (preview의 답, video 흘림): JPEG가 뒤에 붙는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["picture"] = "picture"
    body: PictureHead


class CameraReplyMsg(BaseModel):
    """
    조작의 답, 장을 다 내지 못한 장 묻기와 미리보기의 끝 (control, frames, preview): 봉투의 `id`가 물음의 번호다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_reply"] = "camera_reply"
    body: CameraReply


class StreamInfo(BaseModel):
    """
    흐름 하나.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    name: str
    """
    이름 (`depth`, `left`, `color`)
    """
    format: PixelFormat
    width: Annotated[int, Field(ge=0)]
    """
    크기 [화소]
    """
    height: Annotated[int, Field(ge=0)]
    lens: LensValues | None = None
    """
    렌즈 값 (카메라가 낸 공장 값, 이 모드의 것). 모르면 없다
    """


class RecordSetting(BaseModel):
    """
    기록 설정.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    lossless: LosslessPolicy
    """
    무손실 장을 쓰는 법
    """
    video: bool
    """
    영상 흘림(video)을 낸다
    """
    folder: str | None = None
    """
    무손실 장을 쓰는 폴더 (판 폴더의 `camera/<카메라>/`). 쓰지 않으면 없다
    """
    pause_when_idle: bool
    """
    팔이 꺼졌거나 사람 확인 잠금이 걸린 동안 기록을 멈춘다 (시험과 재기에서는 끈다)
    """


class CameraHealth(BaseModel):
    """
    건강.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    receiving: bool
    """
    최근 [`CAMERA_BUFFER_MS`] 안에 장이 왔다
    """
    received: Annotated[int, Field(ge=0)]
    """
    받은 장 수
    """
    missed: Annotated[int, Field(ge=0)]
    """
    빠진 장 (원천 → 카메라 모듈, 카메라 → 원천)
    """
    latency_ms: float | None = None
    """
    마지막 장의 찍힘 → 카메라 모듈 늦음 [ms]
    """
    clock_bound_ms: float | None = None
    """
    원천 시계를 버스 시각으로 바꾼 오차 한도 [ms]
    """
    buffered: Annotated[int, Field(ge=0)]
    """
    버퍼의 장 수
    """
    record: RecordState
    """
    기록 상태
    """


class FindTarget(BaseModel):
    """
    표적 찾기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    카메라 (`wrist`)
    """
    target: TargetKind | None = None
    """
    표적 종류. 없으면 `board`다
    """
    stream: str | None = None
    """
    볼 흐름. 없으면 `color` (손-눈의 좌표)
    """
    after_ms: float | None = None
    """
    이 버스 시각 [ms] 뒤에 찍힌 장. 없으면 묻는 때다
    """
    exposure: ExposureAny | ExposureSettled | ExposureValue | None = None
    """
    노출 조건. 없으면 아무 장이다
    """
    tag: str | None = None
    """
    버티기 이름 (장 묻기에 그대로 싣는다)
    """
    timeout_ms: Annotated[int | None, Field(ge=0)] = None
    """
    기다림 상한 [ms]. 없으면 장 묻기의 기본이다
    """


class SeenMotion(BaseModel):
    """
    앞뒤 사진의 같은 물체와 그 사이에 보낸 이동
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["motion"] = "motion"
    before: Landmark
    after: Landmark
    before_q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    앞 사진의 관절 각 [°] (뒤 사진의 각은 [`Observation::q_deg`])
    """
    sent_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    그 사이에 보낸 끝점의 옮김 [mm] (셀 좌표)
    """


class RobotPair(BaseModel):
    """
    짝을 본 로봇 정보.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    robot: str
    """
    로봇 이름
    """
    backend: Backend
    """
    실물인지 시뮬레이션인지
    """
    pair: ValuesPair
    """
    그 컨트롤러의 지문
    """


class CameraValues(BaseModel):
    """
    값 묶음: 카메라 하나의 캘리브레이션 값.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    셀 안의 자리 이름 (`wrist`, `cell`)
    """
    fingerprint: str
    """
    묶음의 지문: 이 칸과 `usable`, `reason`을 뺀 내용의 JSON(키 차례, 빈칸 없이, UTF-8)의 SHA-256 앞 8자리
    """
    usable: bool
    """
    쓸 수 있다: 짝이 지금 로봇 정보와 같다
    """
    reason: str | None = None
    """
    쓸 수 없는 까닭 (로봇 정보를 모른다, 짝이 다르다)
    """
    mount: str
    """
    카메라가 붙은 틀: `robot/<로봇>/link5`나 `cell`
    """
    hand_eye: Pose
    """
    손-눈: 붙은 틀에서 본 카메라 (컬러 흐름의 좌표, OpenCV 축: x 오른쪽, y 아래, z 앞) [mm]
    """
    hand_eye_std_mm: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    손-눈 자리의 불확실성 (표준 편차, 축마다) [mm]
    """
    hand_eye_std_deg: Annotated[list[float], Field(max_length=3, min_length=3)]
    """
    손-눈 방향의 불확실성 (표준 편차, 축마다) [°]
    """
    lenses: list[ModeLens]
    """
    렌즈 값 (모드와 흐름마다). 받는 쪽은 이 값을 쓴다
    """
    residuals: list[Residual] | None = None
    """
    남은 어긋남 표: 보기 자세마다, 책상 평면으로 고친 뒤 더할 책상 위 옮김과 돌림
    """
    baseline: list[Baseline] | None = None
    """
    바탕 값: 이 묶음으로 사진마다 책상 평면으로 고친 양의 평소 값 (판마다 확인이 견준다)
    """
    pair: ValuesPair
    """
    짝: 이 묶음을 푼 때 컨트롤러 값의 지문
    """
    source: ValuesSource
    """
    출처
    """


class CalibrationReply(BaseModel):
    """
    물음의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    code: ReplyCode
    """
    했다(`ok`), 값이 틀렸다(`bad_value`: 모르는 카메라, 흐름), 그 밖(`failed`: 장을 받지 못했다)
    """
    detail: str | None = None
    """
    안 된 까닭 (사람이 읽는 글)
    """
    target: TargetSeen | None = None
    """
    표적 찾기: 본 장과 찾은 모서리 (장을 받았으면 모서리가 없어도 있다)
    """


class PathMsg(BaseModel):
    """
    길 찾기와 길 보기 (request): 움직이지 않는다. 조종권 없이 묻는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["path"] = "path"
    body: PathQuery


class WakeMsg(BaseModel):
    """
    일어나기 (request): 컨트롤러가 일어나 쉬는 자세 위에서 선 뒤, 장면을 피하는 길로 갈 곳까지 간다. 온도가 알림
    기준 아래여야 받는다 (0047의 2)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["wake"] = "wake"
    body: Wake


class SceneGroupMsg(BaseModel):
    """
    묶음을 통째로 바꾼다 (cell/scene): 반쯤 바뀐 장면으로 검사하지 않는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_group"] = "scene_group"
    body: SceneGroup


class JointMove(BaseModel):
    """
    관절 이동: 관절마다 곧게 간다 (모든 관절이 같이 출발해 같이 선다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["joint"] = "joint"
    to: Annotated[JointsGoal | PoseGoal | NamedGoal | OffsetGoal, Field(discriminator="kind")]
    """
    갈 곳 (`kind`로 가른다).
    """
    speed_percent: float | None = None
    """
    빠르기 [%] (1 ~ 100): 관절마다 속도 한계에 곱하고, `accel_percent`가 없으면 가속·저크 한계에도 곱한다. 없으면
    100
    """
    accel_percent: float | None = None
    """
    가속 몫 [%] (1 ~ 100): 관절마다 가속·저크 한계에 곱한다. 없으면 빠르기와 같다. 든 채 나르는 이동이 속도는
    두고 가속만 낮춘다 (UR movej의 가속, 0032)
    """


class LineMove(BaseModel):
    """
    직선 이동: 끝점이 곧게 간다. 지킴이를 주면 지킴이 있는 직선이다
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["line"] = "line"
    to: Annotated[JointsGoal | PoseGoal | NamedGoal | OffsetGoal, Field(discriminator="kind")]
    """
    갈 곳 (`kind`로 가른다).
    """
    speed_mm_s: float | None = None
    """
    끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
    """
    guard: Guard | None = None
    """
    지킴이: 기준을 넘으면 같은 길에서 감속해 선다
    """


class ChainMoveStep(BaseModel):
    """
    이동: 버스의 이동과 같다 (`offset`은 앞 걸음의 끝 자세에서 옮긴다)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["move"] = "move"
    motion: Annotated[JointMove | LineMove | WaypointsMove, Field(discriminator="kind")]
    """
    이동의 종류 (`kind`로 가른다).
    """
    touch: list[TouchPair]
    """
    이 이동 동안 닿아도 되는 짝
    """
    margins: list[MarginOverride]
    """
    이 이동 동안 바꿀 여유
    """
    precise: bool
    """
    정밀하게 서기 ([`Move::precise`]와 같다)
    """
    keep: Keep | None = None
    """
    든 물체의 방향 조건 ([`Move::keep`]와 같다)
    """


class SceneAdd(BaseModel):
    """
    장면에 넣기.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    objects: list[SceneObject]


class SceneMsg(BaseModel):
    """
    장면 (cell/scene/state)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene"] = "scene"
    body: SceneState


class MoveResult(BaseModel):
    """
    이동: 계획한 길
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["move"] = "move"
    plan: MovePlan


class ChainResult(BaseModel):
    """
    사슬 물음
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["chain"] = "chain"
    chain: ChainAnswer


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


class RequestDoneEvent(BaseModel):
    """
    명령이 끝났다 (이동, 그리퍼, 쉬러 보내기, 일어나기)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["done"] = "done"
    module: str
    """
    명령을 보낸 모듈
    """
    request: Annotated[int, Field(ge=0)]
    """
    명령의 번호 (그 봉투의 `id`)
    """
    guard: GuardTrip | None = None
    """
    지킴이에 걸려 섰다 (지킴이 있는 직선)
    """
    grip: GripEnd | None = None
    """
    그리퍼가 선 결과 (그리퍼 명령)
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


class RobotInfo(BaseModel):
    """
    로봇 정보: 응용 모듈은 뜰 때 견주고 판 정보에 남긴다 (0046의 9).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    robot: str
    """
    셀 안에서 이 로봇을 부르는 이름 (버스 키에 든다)
    """
    api_version: str
    """
    API 판 (컨트롤러 API와 버스가 같이 쓴다)
    """
    schema_hash: str
    """
    버스 정의 파일(`schema/horibot-bus.json`)의 지문: 글의 SHA-256 앞 8자리 (`horibot_bus.bus.SCHEMA_HASH`와
    견준다)
    """
    module: str
    """
    로봇 모듈 프로그램과 커밋 (horibot 태그가 있으면 태그)
    """
    connected: bool
    """
    컨트롤러에 붙어 있다
    """
    controller: ControllerInfo | None = None
    """
    컨트롤러 쪽 정보: 한 번이라도 붙었으면 있다
    """


class FramesMsg(BaseModel):
    """
    장 묻기 (frames, 묻고 답): 이 버스 시각 뒤에 찍힌 장. 답은 흐름마다 하나씩 오는 대로 온다. 묻는 쪽은 답
    합치기를 끄고 묻는다 (Zenoh의 기본은 답을 물음이 끝난 뒤에 모으고 같은 키의 답은 마지막 하나만 남긴다)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["frames"] = "frames"
    body: FramesQuery


class CameraControlMsg(BaseModel):
    """
    조작 (control, 묻고 답): 노출과 모드. 답은 새 값이 실린 첫 장을 본 뒤에 온다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_control"] = "camera_control"
    body: CameraControl


class CameraHealthMsg(BaseModel):
    """
    건강 (health, [`CAMERA_HEALTH_PERIOD_MS`]마다)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_health"] = "camera_health"
    body: CameraHealth


class CameraModuleInfo(BaseModel):
    """
    카메라 모듈 정보.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    셀 안의 자리 이름 (`wrist`, `cell`): 키의 `{camera}`
    """
    model: str
    """
    카메라 모델 ("D405")
    """
    source: CameraSource
    """
    원천
    """
    source_detail: str
    """
    원천의 자세한 것 (파이 주소, 기록 폴더)
    """
    mode: str | None = None
    """
    모드 (`1280x720@5+ir`). 아직 장을 받지 않았으면 없다
    """
    streams: list[StreamInfo]
    """
    흐름 (받은 장에서). 아직 장을 받지 않았으면 비었다
    """
    extrinsics: list[StreamExtrinsic] | None = None
    """
    흐름 사이 외부 값 (카메라의 공장 값)
    """
    depth_scale_m: float | None = None
    """
    깊이 한 칸 [m]. 깊이 흐름이 없으면 없다
    """
    exposure: CameraExposure | None = None
    """
    마지막 장의 노출
    """
    buffer_ms: Annotated[int, Field(ge=0)]
    """
    든 장의 길이 [ms] ([`CAMERA_BUFFER_MS`])
    """
    record: RecordSetting
    """
    기록 설정
    """
    api_version: str
    """
    API 판
    """
    schema_hash: str
    """
    버스 정의 파일의 지문 ([`super::RobotInfo::schema_hash`]와 같다)
    """
    module: str
    """
    카메라 모듈 프로그램과 커밋
    """


class CameraRecord(BaseModel):
    """
    묻고 답한 것 (기록): 물음과 낸 답의 머리.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    key: str
    """
    물은 키
    """
    request: Annotated[FramesMsg | CameraControlMsg | PreviewMsg, Field(discriminator="type")]
    """
    물은 것
    """
    planes: list[PlaneHead] | None = None
    """
    낸 장의 머리 (장 묻기, 미리보기)
    """
    picture: PictureHead | None = None
    """
    낸 JPEG의 머리 (미리보기)
    """
    reply: CameraReply | None = None
    """
    끝의 답 (조작, 다 내지 못한 물음)
    """
    reply_t: Annotated[int, Field(ge=0)]
    """
    답을 마친 때 [ms] (버스 시각)
    """


class FindTargetMsg(BaseModel):
    """
    표적 찾기 (request, 묻고 답): 모듈이 카메라 모듈에 장 하나를 물어 표적의 모서리를 찾는다. 답은
    `calibration_reply`의 `target`이다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["find_target"] = "find_target"
    body: FindTarget


class Observation(BaseModel):
    """
    관측: 카메라 좌표에서 잰 것과 그때의 팔.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    camera: str
    """
    카메라
    """
    frame: Annotated[int | None, Field(ge=0)] = None
    """
    본 장의 번호 (카메라 모듈의 장 번호). 장 여럿을 합쳤으면 첫 장이다
    """
    captured_ms: float
    """
    찍은 때 [ms] (버스 시각)
    """
    q_deg: Annotated[list[float], Field(max_length=6, min_length=6)]
    """
    그때의 관절 각 [°] (로봇 상태의 실제 각). 팔 꼴은 J3과 J5의 부호다
    """
    gripper_mm: float | None = None
    """
    그리퍼 열림 폭 [mm]. 그리퍼가 없으면 없다
    """
    values: str
    """
    쓴 값 묶음의 지문
    """
    tag: str | None = None
    """
    버티기 이름
    """
    span: Annotated[int | None, Field(ge=0)] = None
    """
    장면이 그대로인 구간의 번호: 같은 구간의 같은 물체는 같은 번호다
    """
    seen: Annotated[
        SeenPlane | SeenLandmark | SeenMotion | SeenContact | SeenTarget | SeenTool,
        Field(discriminator="kind"),
    ]
    """
    잰 것
    """


class CameraValuesMsg(BaseModel):
    """
    값 묶음 (`calibration/{camera}/values`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_values"] = "camera_values"
    body: CameraValues


class CalibrationReplyMsg(BaseModel):
    """
    물음의 답 (request): 봉투의 `id`가 물음의 번호다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["calibration_reply"] = "calibration_reply"
    body: CalibrationReply


class CalibrationInfo(BaseModel):
    """
    모듈 정보.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    state: CalibrationState
    """
    모듈이 하는 일
    """
    cameras: list[CameraUse]
    """
    카메라마다 내는 묶음
    """
    robot: RobotPair | None = None
    """
    짝을 본 로봇 정보. 아직 받지 못했으면 없다
    """
    store: str
    """
    보관함 (PC의 폴더)
    """
    api_version: str
    """
    API 판
    """
    schema_hash: str
    """
    버스 정의 파일의 지문 ([`super::RobotInfo::schema_hash`]와 같다)
    """
    module: str
    """
    캘리브레이션 모듈 프로그램과 커밋
    """


class SceneAddMsg(BaseModel):
    """
    장면에 물체를 넣는다 (cell/scene). 같은 이름이 있으면 바꾼다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["scene_add"] = "scene_add"
    body: SceneAdd


class Move(BaseModel):
    """
    이동.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    motion: Annotated[JointMove | LineMove | WaypointsMove, Field(discriminator="kind")]
    """
    이동의 종류 (`kind`로 가른다).
    """
    touch: list[TouchPair]
    """
    이 이동 동안 닿아도 되는 짝: 그 짝은 보지 않는다
    """
    margins: list[MarginOverride]
    """
    이 이동 동안 물체의 여유를 바꾼다
    """
    precise: bool
    """
    정밀하게 서기 (관절 이동과 경유 자세): 끝 자세에 J1 ~ J5를 모두 4° 아래에서 곧게 다가가는 같은 마지막
    움직임을 붙이고, 끝 자세의 버팀 토크가 띠에 들면 답에 알린다 (0050의 4). 직선 이동에는 쓰지 않는다
    """
    keep: Keep | None = None
    """
    든 물체의 방향 조건. 없으면 보지 않는다
    """


class ChainQuery(BaseModel):
    """
    사슬 물음: 이동 여럿과 그 사이의 손가락 폭 바꾸기·붙이기·떼기를 차례로 본다. 이동마다 컨트롤러가 앞 걸음의 끝
    자세에서 계획하고(로봇 자신·책상·벽과 쉬는 자세 선반은 컨트롤러가 본다), 로봇 모듈이 이동과 같은 장면 검사를 한다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    from_: Annotated[JointsGoal | PoseGoal | NamedGoal | OffsetGoal | None, Field(alias="from")] = (
        None
    )
    """
    시작 자세 (`offset`은 받지 않는다). 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    """
    fingers_mm: float | None = None
    """
    시작의 그리퍼 열림 폭 [mm]. 없으면 지금 폭 (줄에 선 그리퍼 명령이 있으면 그 폭)
    """
    steps: list[
        Annotated[
            ChainMoveStep | ChainFingersStep | ChainAttachStep | ChainDetachStep,
            Field(discriminator="kind"),
        ]
    ]
    """
    걸음 (차례대로)
    """


class RobotInfoMsg(BaseModel):
    """
    로봇 정보 (info)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["info"] = "info"
    body: RobotInfo


class BusReply(BaseModel):
    """
    명령의 답.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    code: ReplyCode
    """
    받았다(`ok`), 막혔다(`blocked`), 받지 않았다(그 밖)
    """
    detail: str | None = None
    """
    안 된 까닭 (사람이 읽는 글)
    """
    blocked: Blocked | None = None
    """
    막힌 곳: 장면 검사에 막혔을 때 (컨트롤러의 검사에 막혔으면 `detail`의 글만 있다)
    """
    tilt: Tilt | None = None
    """
    방향 조건에 막혔을 때 길에서 가장 기운 곳
    """
    result: (
        MoveResult
        | PathResult
        | ChainResult
        | IkResult
        | FkResult
        | PosesResult
        | SceneResult
        | None
    ) = None
    """
    결과가 있는 명령의 결과
    """


class RobotState(BaseModel):
    """
    로봇 상태.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    connected: bool
    """
    컨트롤러에 붙어 있다
    """
    controller: State | None = None
    """
    컨트롤러 상태 그대로 (끝점, 링크, 플랜지의 자세는 셀 좌표계로 바꿨다). 아직 받지 못했으면 없다. 끊긴 동안은
    마지막으로 받은 것이다
    """
    lease: LeaseHolder | None = None
    """
    조종권(임대)을 쥔 응용. 응용이 쥐지 않았으면 없다
    """
    scene: str
    """
    장면의 지문
    """


class ControllerEvent(BaseModel):
    """
    컨트롤러 이벤트 그대로 (보호 정지, 고장, 조종권·모드·흐름 바뀜, 알림, 잠금 등)
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    kind: Literal["controller"] = "controller"
    event: Annotated[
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


class CameraModuleInfoMsg(BaseModel):
    """
    카메라 모듈 정보 (info): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_module_info"] = "camera_module_info"
    body: CameraModuleInfo


class CameraRecordMsg(BaseModel):
    """
    묻고 답한 것 (record): 기록기가 구독한다. 화소는 없다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["camera_record"] = "camera_record"
    body: CameraRecord


class ObservationMsg(BaseModel):
    """
    관측 (`calibration/{camera}/observe`, 흘림): 응용이 도우미로 낸다. 기록기와 캘리브레이션 모듈이 받는다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["observation"] = "observation"
    body: Observation


class CalibrationInfoMsg(BaseModel):
    """
    모듈 정보 (info): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["calibration_info"] = "calibration_info"
    body: CalibrationInfo


class CalibrationRecord(BaseModel):
    """
    묻고 답한 것 (기록).
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    key: str
    """
    물은 키
    """
    request: Annotated[FindTargetMsg | ObservationMsg, Field(discriminator="type")]
    """
    물은 것
    """
    reply: CalibrationReply
    """
    답
    """
    reply_t: Annotated[int, Field(ge=0)]
    """
    답한 때 [ms] (버스 시각)
    """


class MoveMsg(BaseModel):
    """
    이동 (request): 장면을 본 뒤 컨트롤러 줄에 세운다. 답의 결과는 계획한 길이고, 끝은 이벤트다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["move"] = "move"
    body: Move


class ChainMsg(BaseModel):
    """
    사슬 물음 (request): 걸음을 차례로, 앞 걸음의 끝 자세에서 컨트롤러에 계획만 받고(시작 자세를 준 계획) 이동과
    같은 장면 검사로 본다. 움직이지 않고 장면도 바꾸지 않는다. 조종권 없이 묻는다. 첫 막힘에서 멈춘다 (0050의 4)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["chain"] = "chain"
    body: ChainQuery


class BusReplyMsg(BaseModel):
    """
    명령의 답 (request, cell/scene의 묻고 답): 봉투의 `id`가 명령의 번호다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["reply"] = "reply"
    body: BusReply


class RobotStateMsg(BaseModel):
    """
    상태 (state)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["state"] = "state"
    body: RobotState


class RobotEventMsg(BaseModel):
    """
    이벤트 (events)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["event"] = "event"
    body: Annotated[
        RequestDoneEvent
        | RequestFailedEvent
        | RequestCancelledEvent
        | LeaseLostEvent
        | ControllerLinkEvent
        | ControllerEvent,
        Field(discriminator="kind"),
    ]
    """
    이벤트 (`kind`로 가른다). 응용 명령의 끝은 `done`, `failed`, `cancelled`로 바꿔 내고, 그 밖의 컨트롤러 이벤트는
    `controller`로 그대로 낸다.
    """


class Record(BaseModel):
    """
    묻고 답한 것 하나: 기록기가 판 기록에 남긴다.
    """

    model_config = ConfigDict(
        extra="forbid",
    )
    key: str
    """
    물은 키
    """
    request: Annotated[
        TakeControlMsg
        | ReleaseControlMsg
        | LeaseMsg
        | MoveMsg
        | PathMsg
        | ChainMsg
        | IkMsg
        | FkMsg
        | GripperMsg
        | SetSpeedMsg
        | ClearQueueMsg
        | PoseSetMsg
        | PoseDeleteMsg
        | PoseListMsg
        | LockMsg
        | RestMsg
        | WakeMsg
        | StopMsg
        | ConfirmMsg
        | SceneAddMsg
        | SceneRemoveMsg
        | SceneMoveMsg
        | SceneGroupMsg
        | SceneAttachMsg
        | SceneDetachMsg
        | SceneClearMsg,
        Field(discriminator="type"),
    ]
    """
    물은 것
    """
    reply: BusReply
    """
    답
    """
    reply_t: Annotated[int, Field(ge=0)]
    """
    답한 때 [ms] (버스 시각)
    """


class CalibrationRecordMsg(BaseModel):
    """
    묻고 답한 것 (record): 기록기가 구독한다
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["calibration_record"] = "calibration_record"
    body: CalibrationRecord


class RecordMsg(BaseModel):
    """
    묻고 답한 것 (record)
    """

    sender: str
    """
    보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    """
    id: Annotated[int | None, Field(ge=0)] = None
    """
    명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    보내기, 일어나기)은 번호가 있어야 받는다
    """
    seq: Annotated[int, Field(ge=0)]
    """
    보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    """
    t: Annotated[int, Field(ge=0)]
    """
    버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    """
    type: Literal["record"] = "record"
    body: Record


type BusMessage = Annotated[
    TakeControlMsg
    | ReleaseControlMsg
    | LeaseMsg
    | MoveMsg
    | PathMsg
    | ChainMsg
    | IkMsg
    | FkMsg
    | GripperMsg
    | SetSpeedMsg
    | ClearQueueMsg
    | PoseSetMsg
    | PoseDeleteMsg
    | PoseListMsg
    | LockMsg
    | RestMsg
    | WakeMsg
    | StopMsg
    | ConfirmMsg
    | SceneAddMsg
    | SceneRemoveMsg
    | SceneMoveMsg
    | SceneGroupMsg
    | SceneAttachMsg
    | SceneDetachMsg
    | SceneClearMsg
    | BusReplyMsg
    | RobotStateMsg
    | RobotEventMsg
    | RobotInfoMsg
    | SceneMsg
    | ClockMsg
    | RecordMsg
    | FramesMsg
    | CameraControlMsg
    | PreviewMsg
    | CameraModuleInfoMsg
    | CameraHealthMsg
    | PlaneMsg
    | PictureMsg
    | CameraReplyMsg
    | CameraRecordMsg
    | FindTargetMsg
    | ObservationMsg
    | CalibrationInfoMsg
    | CameraValuesMsg
    | CalibrationReplyMsg
    | CalibrationRecordMsg,
    Field(discriminator="type", title="BusMessage"),
]
"""
어느 쪽 버스 메시지든 (기록을 읽을 때 쓴다). 버스 정의 파일의 뿌리다.
"""


API_VERSION = "0.27"
"""이 타입을 뽑은 API 판 (crates/api의 API_VERSION)"""
SCHEMA_HASH = "fb9217f2"
"""버스 정의 파일의 지문: 로봇 정보의 schema_hash와 견준다"""
KEYS: dict[str, str] = {
    "info": "robot/{robot}/info",
    "state": "robot/{robot}/state",
    "events": "robot/{robot}/events",
    "request": "robot/{robot}/request",
    "lease": "robot/{robot}/lease",
    "stop": "robot/{robot}/stop",
    "confirm": "robot/{robot}/confirm",
    "record": "robot/{robot}/record",
    "scene": "cell/scene",
    "scene_state": "cell/scene/state",
    "cell_stop": "cell/stop",
    "cell_confirm": "cell/confirm",
    "clock": "cell/clock",
    "camera_info": "camera/{camera}/info",
    "camera_health": "camera/{camera}/health",
    "camera_frames": "camera/{camera}/frames",
    "camera_control": "camera/{camera}/control",
    "camera_preview": "camera/{camera}/preview",
    "camera_video": "camera/{camera}/video",
    "camera_record": "camera/{camera}/record",
    "calibration_info": "calibration/info",
    "calibration_values": "calibration/{camera}/values",
    "calibration_observe": "calibration/{camera}/observe",
    "calibration_request": "calibration/request",
    "calibration_record": "calibration/record",
}
"""버스 키의 꼴: {robot}에 로봇 이름, {camera}에 카메라 이름을 넣는다 (crates/api의 bus::keys)"""
LEASE_PERIOD_MS = 200
"""임대 신호의 간격 [ms]"""
LEASE_TIMEOUT_MS = 1000
"""이만큼 [ms] 임대 신호가 오지 않으면 로봇 모듈이 팔을 세우고 조종권을 놓는다"""
CLOCK_PERIOD_MS = 10
"""셀 시계를 내는 간격 [ms]"""
CAMERA_HEALTH_PERIOD_MS = 1000
"""카메라 건강을 내는 간격 [ms]"""
CAMERA_BUFFER_MS = 2000
"""카메라 모듈이 들고 있는 최근 장의 길이 [ms]"""
CAMERA_MAX_FRAMES = 10
"""한 번에 묻는 장 수의 상한"""
SAME_POSE_DEG = 1.0
"""같은 보기 자세: 관절마다 이 각 [°] 안 (남은 어긋남 표와 바탕 값을 고를 때)"""
TABLE_FIX_MAX_TILT_DEG = 3.5
"""사진마다 책상 평면으로 고친 기울기의 한계 [°]"""
TABLE_FIX_MAX_DZ_MM = 12.0
"""사진마다 책상 평면으로 고친 높이의 한계 [mm]"""
