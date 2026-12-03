"""D405 받침 바꾸기 (2026-12-03): 옛 받침을 떼고 새 받침(d405_mount.stl, 흰색)을 단 뒤, 카메라를 다시 달고 D405 선을
받침의 홈에 눌러 넣어 찍찍이로 감는다. J4·J5 고리를 새 잡는 자리에서 다시 맞추고, 손으로 돌려 선을 본다 (0029의
D405 받침, 0031의 D405 선, build/d405_mount/fable/design.md).

정한 것 (2026-12-03):
- 자세는 D405 선 묶기와 같다: J2와 J3 영점 핀으로 팔을 곧게 세운다 (전원 없이). 손목 끝은 손으로 돌려 둔다.
- 차례: 옛 받침의 발 나사 둘을 풀어 옛 받침과 카메라를 같이 떼고, 손에 든 채 카메라 나사 둘을 풀어 카메라만 남긴다
  (선은 카메라에 꽂힌 채) → 새 받침을 돋움 둘에 대고 M3 × 12 둘 → 카메라를 판에 대고 떼어 둔 카메라 나사 둘 → 선을
  홈에 눌러 넣고 찍찍이로 감는다. 새 받침은 플러그가 1.0 mm만 움직이게 둘러싸서, 카메라는 플러그가 꽂힌 채 단다.
  돋움 옆 홈의 너트는 그대로 쓴다.
- 고리: 홈의 J5 쪽 끝에서 아래팔 위 타이(①)까지, 설계 값(studies/wiring.py의 d405_wrist_loop, 잡는 자리
  camera_mount.HOLD_R·HOLD_H)을 5 mm 단위로 올린 길이. 남거나 모자라는 선은 ①과 아래팔 아래 타이(②)를 풀어
  팔꿈치 뒤의 J3 고리로 보내거나 거기서 가져온다: 손목 가까이 늘어진 선은 젠가 탑과 카메라 화면 쪽에 있고, 팔꿈치
  뒤는 둘에서 멀다.
- 옛 받침과 옛 선 묶기의 테이프는 그리지 않는다 (옛 받침 형상은 git 기록에 있다). 고리 모양은 그림을 위한 어림이다.

장면 좌표는 J1의 서보 좌표다 (arm_common). 둘째 관절은 쓰지 않는다.
"""

from __future__ import annotations

import functools
import math
from dataclasses import replace

from build123d import Compound

from horibot_design.guide.guides import arm_common as ac
from horibot_design.guide.guides import d405_tie as dt
from horibot_design.guide.guides import upper_arm as ua
from horibot_design.guide.guides import wrist_join as wj
from horibot_design.guide.model import Guide, Item, Label, Move, ScenePart, Step, Use, View
from horibot_design.parts import camera_mount as cmt
from horibot_design.parts import links as lp
from horibot_design.parts import wrist as wp
from horibot_design.parts.shapes import box, solid
from horibot_design.studies import wiring as w

HAVE = ua.HAVE
W = wj.W
REST_PREFIX = wj.REST_PREFIX
N = "새 D405/"  # 이 안내에서 다는 것
NO_AXIS2 = 99  # 둘째 관절을 쓰지 않는다
BAND_CM = 6  # 홈을 감는 찍찍이: 홈과 선의 둘레(2.2 cm쯤)에 겹침 3.5 cm쯤


@functools.cache
def loop_mm() -> int:
    """홈의 J5 쪽 끝에서 아래팔 위 타이까지 선 길이 [mm]: 설계 값을 5 mm 단위로 올린 것."""
    length = w.d405_wrist_loop(cmt.HOLD_R, cmt.HOLD_H).length
    return int(math.ceil(length / 5.0 - 1e-9) * 5)


L45 = loop_mm()

MOUNT_ITEM = Item(
    "d405_mount",
    "D405 받침",
    "printed",
    "흰색 (묶음 d405-mount-3)",
    file="d405_mount.stl",
    color="white",
)
CAMERA_ITEM = Item("d405_camera", "D405 카메라", "bought", "지금 손목에 달린 것. 선은 꽂힌 채 둔다")
M3X6 = Item(
    "m3x6",
    "M3 × 6",
    "hardware",
    "옛 받침에서 푼 카메라 나사 (다시 쓴다)",
    draw={"t": "screw", "L": 6},
)
OTHER: dict[str, Item] = {
    it.key: it
    for it in (
        dt.DONE,
        MOUNT_ITEM,
        CAMERA_ITEM,
        M3X6,
        dt.CABLE,
        dt.TIE,
        Item("tape_measure", "줄자", "tool", "30 cm 자도 된다", icon="ruler"),
        Item("scissors", "가위", "tool", "찍찍이를 자른다", icon="knife"),
        Item("longnose", "롱노즈", "tool", "핀을 곧게 당겨 뺀다", icon="tweezers"),
        Item("phone", "휴대폰", "tool", "사진을 찍어 대화창에 보낸다", icon="phone"),
    )
}

# ------------------------------------------------------------------------------------------------
# 장면 부품

MOUNT, CAM, CAM_PLUG = f"{N}D405 받침", f"{N}D405", f"{N}D405 플러그"
CAM_SCREW, FOOT_SCREW = f"{N}카메라 나사", f"{N}받침 나사"
GROOVE_RUN, BAND, LOOP45 = f"{N}홈에 누른 선", f"{N}홈 찍찍이", f"{N}J4·J5 고리"
LINKS = "D405 묶어 둔 선/"  # 위팔과 아래팔에 묶어 둔 D405 선과 타이 (D405 선 묶기에서 했다)
FORE_HOUSE = f"{LINKS}아래팔 타이 (끝 집 쪽)"
FORE_FOOT = f"{LINKS}아래팔 타이 (발 쪽)"
D405_OLD = f"{W}D405/"  # 손목 장면의 D405 (돋움의 너트만 남긴다)


def _arm_pieces() -> list[ac.Piece]:
    """곧게 선 팔 (D405 선 묶기와 같다)에서 D405 받침, 카메라, 나사, 플러그를 뺀 것. 돋움 옆 홈의 너트는 남는다."""
    out = []
    for p in dt._arm_pieces():
        if p.name.startswith(D405_OLD) and "너트" not in p.name:
            continue
        if p.name == dt.CAM_PLUG:
            continue
        out.append(p)
    return out


def _band() -> Compound:
    """홈 밑의 창에 꿰어 홈 덩어리와 선을 같이 한 바퀴 감은 찍찍이 (손목 2의 서보 좌표, 한 겹 두께)."""
    lv = cmt.rest_levels()
    x0, x1 = cmt.rest_span()
    yw, _zw = cmt._wire_yz()
    bed = -wp.MOUNT_Z
    half = cmt.GROOVE_D / 2 + cmt.REST_SIDE
    t = lp.TIE_T
    xa, xb = (
        x0 + cmt.REST_POST + 1.0,
        x1 - cmt.REST_POST - 1.0,
    )  # 창의 위 모서리를 메운 45° 턱을 비킨다
    top = max(lv["위"], lv["선"] + cmt.WIRE_D / 2)  # 홈 위로 조금 나온 선의 윗면
    outer = box(xa, xb, yw - half - t, yw + half + t, bed - top - t, bed - lv["밑"] + t)
    inner = box(xa - 1.0, xb + 1.0, yw - half, yw + half, bed - top, bed - lv["밑"])
    return solid(outer - inner)


def _loop() -> Compound:
    """아래팔 위 타이에서 홈의 J5 쪽 끝까지의 J4·J5 고리 (곧게 선 자세, 그림을 위한 어림)."""
    fh, fh_d, f_out = dt._link_end("forearm", "house", ac.POSE)
    end = ac.pt("j6", cmt.hold_point())
    into = ac.vec(
        "j6", (1.0, 0.0, 0.0)
    )  # 선은 홈 끝에서 J5 쪽(-x)으로 나온다: 고리 끝은 +x로 들어간다
    pts = dt.loop_points(
        fh, dt._tilted(fh_d, f_out), end, into, L45 - lp.TIE_W / 2, dt.BEND_UP["J4·J5"]
    )
    return dt._cable(pts)


def _new_pieces() -> list[ac.Piece]:
    """이 안내에서 다는 것 (손목 2의 서보 좌표 = 장면 틀 j6)."""
    out: list[ac.Piece] = []
    for p in cmt.assembly():
        shape = ac.put(p.shape, "j6")
        if p.name == "D405 받침":
            out.append(ac.Piece(MOUNT, shape, MOUNT_ITEM.key, "cap", "j6"))
        elif p.name == "D405":
            out.append(ac.Piece(CAM, shape, CAMERA_ITEM.key, "servo", "j6"))
        elif p.name == "D405 플러그":
            out.append(ac.Piece(CAM_PLUG, shape, dt.CABLE.key, "plug", "j6", False))
        elif p.name.startswith("카메라 나사"):
            k = p.name.rsplit(" ", 1)[1]
            out.append(ac.Piece(f"{CAM_SCREW} {k}", shape, M3X6.key, "metal", "j6"))
        elif p.name.startswith("받침 나사"):
            k = p.name.rsplit(" ", 1)[1]
            out.append(ac.Piece(f"{FOOT_SCREW} {k}", shape, "m3x12", "metal", "j6"))
    out.append(
        ac.Piece(GROOVE_RUN, ac.put(cmt.wire_stub(), "j6"), dt.CABLE.key, "wire", "j6", False)
    )
    out.append(ac.Piece(BAND, ac.put(_band(), "j6"), dt.TIE.key, "frame", "j6"))
    out.append(ac.Piece(LOOP45, _loop(), dt.CABLE.key, "wire", "j4", False))
    # 위팔과 아래팔에 묶어 둔 D405 선과 타이 (D405 선 묶기에서 했다. 개수에 넣지 않는다)
    for p in ac.group_pieces("d405_run", dt.DONE.key, ac.POSE):
        rest = p.name.split("/", 1)[1]
        color = "frame" if "타이" in rest else "wire"
        out.append(replace(p, name=f"{LINKS}{rest}", color=color, count=False))
    return out


def _rest_pieces() -> list[ac.Piece]:
    """쉬는 자세의 팔 (손목 잇기와 같은 것)과 D405 플러그."""
    out = [replace(p, key=dt.DONE.key, count=False) for p in wj.rest_pieces()]
    plug = ac.put(cmt.plug(), "j6", ac.REST)
    out.append(ac.Piece(f"{REST_PREFIX}D405 플러그", plug, dt.DONE.key, "plug", "j6", False))
    return out


def scene() -> list[ScenePart]:
    have = [replace(p, key=dt.DONE.key, moving2=False, count=False) for p in ua._have()]
    pieces = _arm_pieces() + _new_pieces() + _rest_pieces()
    return have + ac.scene_of(pieces, NO_AXIS2)


# ------------------------------------------------------------------------------------------------
# 단계

PIN2, PIN3 = wj.PIN2, wj.PIN3
UPRIGHT = (*(s for s in dt.UPRIGHT if s != dt.D), N, LINKS)
_AT = ac.pt("j6", cmt.to_servo((0.0, 0.0, -cmt.CAM_D)))  # 카메라 뒷면 가운데
_HOLD = ac.pt("j6", cmt.hold_point())
# 받침과 발 나사는 돋움에서 멀어지는 쪽(손목 2의 서보 좌표 -z, 발 나사 머리 쪽)에서 온다
_MOUNT_BY = ac.vec("j6", (0.0, 0.0, -18.0))
_FOOT_BY = ac.vec("j6", (0.0, 0.0, -14.0))
_AXIS = cmt.AXIS
_CAM_FRONT = ac.vec(
    "j6", (0.0, 25.0 * _AXIS[1], 25.0 * _AXIS[2])
)  # 카메라가 앞(렌즈 쪽)에서 판으로 온다
_SCREW_BACK = ac.vec(
    "j6", (0.0, -12.0 * _AXIS[1], -12.0 * _AXIS[2])
)  # 카메라 나사는 판 뒤에서 들어간다
CAM_VIEW = View((0, 1, 0), (-0.7, 0, -0.7), 55, 0)
WRIST_VIEW = View((0, 1, 0), (-1.0, 0, -0.4), 30, 0)
BACK_LEFT = dt.BACK_LEFT
_FORE_AT = dt._FORE_AT

PREP = Step(
    "prep",
    "준비물",
    "준비물 꺼내 놓기",
    kind="prep",
    do=(
        "서보 전원이 꺼져 있는지 봅니다 (빨강 플러그가 빠져 있다). 팔은 쉬는 자세로 선반에 얹혀 있습니다. D405 선은 "
        "카메라와 카메라 파이에 꽂힌 채 둡니다.",
        "새 받침(d405_mount.stl, 흰색)을 프린터 판에서 떼어 둡니다. 실이 남은 곳이 있으면 걷어 냅니다.",
        f"찍찍이 롤에서 {BAND_CM} cm 한 도막을 잘라 둡니다.",
        "M3 × 12 둘, 육각렌치, 줄자(30 cm 자도 됩니다), 영점 핀 둘(J2, J3).",
    ),
    check=("빨강 플러그가 빠져 있다.", f"새 받침, M3 × 12 둘, 찍찍이 {BAND_CM} cm, 줄자, 핀 둘"),
    stuck="새 받침에 갈라지거나 덜 뽑힌 곳이 있으면 사진으로 보내 주세요.",
    uses=(Use("scissors"),),
)

STEPS_WORK: tuple[Step, ...] = (
    Step(
        "upright",
        "팔 세우기",
        "팔을 J2·J3 핀으로 곧게 세우기 (전원 없이)",
        do=(
            "팔을 선반에서 들어 곧게 세우고, J2 핀(위팔 발의 귀)과 J3 핀(아래팔 발의 귀)을 꽂아 팔을 곧게 잡아 둡니다. "
            "D405 선을 묶을 때와 같은 자세입니다.",
            "손목 끝은 손으로 돌려 그림처럼 둡니다: 받침이 붙는 돋움 둘이 잘 보이게 합니다.",
        ),
        warn=("핀을 꽂기 전에는 팔을 놓지 않습니다.",),
        check=("핀 둘이 꽂혀 팔이 혼자 서 있다.",),
        stuck=ac.PHOTO,
        adds=(HAVE, W, PIN2, PIN3, LINKS),
        still=(HAVE, W, LINKS),
        moves=(Move((PIN2,), (0.0, 0.0, -24.0)), Move((PIN3,), (0.0, 0.0, 24.0), 0.8)),
        view=BACK_LEFT,
        labels=(Label(PIN2, "J2 핀"), Label(PIN3, "J3 핀")),
    ),
    Step(
        "old-off",
        "옛 받침 떼기",
        "옛 받침과 카메라를 떼고, 카메라만 남기기",
        do=(
            "옛 받침의 발 나사 둘(M3 × 8)을 풉니다. 옛 받침과 카메라가 같이 떨어지니 한 손으로 받칩니다. 카메라가 렌치를 "
            "막으면 카메라 나사 둘을 먼저 풉니다.",
            "손에 든 채 카메라 뒤 판의 카메라 나사 둘(M3 × 6)을 풀어 카메라를 옛 받침에서 뗍니다. 선은 카메라에 꽂힌 채 "
            "둡니다. 카메라 나사는 다시 씁니다.",
            "돋움 둘(그림)의 옆 홈에 너트가 그대로 있는지 봅니다.",
            "카메라가 선에 매달려 흔들리지 않게, 다음 단계 동안 손목 옆에 받쳐 둡니다.",
        ),
        warn=("플러그를 당기거나 비틀지 않습니다.",),
        check=("옛 받침이 떨어졌다.", "돋움 둘의 너트가 그대로 있다.", "카메라 나사 둘을 챙겼다."),
        stuck="너트가 빠졌으면 그 자리를 사진으로 보내 주세요.",
        uses=(Use("hexkey"),),
        view=WRIST_VIEW,
        zoom=7.0,
        center=_AT,
        labels=(
            Label(f"{D405_OLD}너트 (돋움) 1", "돋움의 너트"),
            Label(f"{D405_OLD}너트 (돋움) 2", "돋움의 너트"),
        ),
    ),
    Step(
        "mount",
        "새 받침",
        "새 받침을 돋움 둘에 M3 × 12 둘로 달기",
        do=(
            "새 받침의 두 발을 손목 2의 돋움 둘에 그림처럼 댑니다: 카메라 판이 그리퍼 쪽으로, 얇은 벽(선 받이)이 J5 쪽으로 "
            "갑니다.",
            "받침 나사 M3 × 12 둘을 발 구멍으로 넣어 돋움 속 너트에 조입니다. 닿은 뒤 살짝만 더 돌립니다 (출력 부품이 "
            "눌려 갈라지지 않게).",
        ),
        check=("받침이 흔들리지 않는다.", "발 바닥이 돋움에 붙어 있다."),
        stuck=ac.PHOTO,
        adds=(MOUNT, FOOT_SCREW),
        uses=(Use("hexkey"),),
        moves=(Move((MOUNT,), _MOUNT_BY), Move((FOOT_SCREW,), _FOOT_BY, 0.6)),
        view=WRIST_VIEW,
        zoom=7.0,
        center=_AT,
        labels=(Label(MOUNT, "새 받침"), Label(f"{FOOT_SCREW} 1", "M3 × 12")),
    ),
    Step(
        "camera",
        "카메라",
        "카메라를 판에 대고 카메라 나사 둘로 달기",
        do=(
            "카메라를 그림처럼 판 앞면에 댑니다: 렌즈가 그리퍼 쪽 앞을 보고, 선이 꽂힌 옆면이 그리퍼(J6 축) 쪽을 봅니다. "
            "플러그의 고무 끝이 선 받이의 홈 바로 위에 옵니다.",
            "판 뒤에서 떼어 둔 카메라 나사 둘(M3 × 6)을 넣어 조입니다. 닿은 뒤 살짝만 더 돌립니다.",
        ),
        warn=("플러그를 당기거나 비틀지 않습니다.",),
        check=("카메라 뒷면이 판에 붙어 있다.", "플러그가 끝까지 꽂혀 있다."),
        stuck=ac.PHOTO,
        adds=(f"{CAM}$", f"{CAM_PLUG}$", CAM_SCREW),
        uses=(Use("hexkey"),),
        moves=(
            Move((f"{CAM}$", f"{CAM_PLUG}$"), _CAM_FRONT),
            Move((CAM_SCREW,), _SCREW_BACK, 0.8),
        ),
        view=CAM_VIEW,
        zoom=7.0,
        center=_AT,
        labels=(Label(f"{CAM_PLUG}$", "플러그 (꽂힌 채)"), Label(f"{CAM_SCREW} 1", "M3 × 6")),
    ),
    Step(
        "groove",
        "선 홈",
        f"선을 홈에 눌러 넣고 찍찍이 {BAND_CM} cm로 감기",
        do=(
            "플러그의 고무 끝에서 나온 선을 J5 쪽으로 곧게 펴서, 바로 밑의 홈에 엄지로 눌러 넣습니다. 입구가 조금 좁아 "
            "눌러야 들어가고, 들어가면 저절로 빠지지 않습니다.",
            f"찍찍이 {BAND_CM} cm를 홈 밑의 창(그림)에 꿰어, 홈과 선을 같이 한 바퀴 감아 붙입니다. 선이 눌릴 만큼 세게 "
            "조이지 않습니다.",
        ),
        warn=("고무 끝 바로 옆에서 선을 꺾지 않습니다.",),
        check=("선이 홈 끝까지 들어가 있다.", "찍찍이가 홈과 선을 감고 있다."),
        stuck=ac.PHOTO,
        adds=(GROOVE_RUN, BAND),
        uses=(Use(dt.TIE.key, note=f"{BAND_CM} cm"),),
        view=CAM_VIEW,
        zoom=10.0,
        center=_HOLD,
        labels=(Label(BAND, "찍찍이 (창에 꿰어)"), Label(GROOVE_RUN, "홈에 누른 선")),
    ),
    Step(
        "loop",
        "고리",
        f"J4·J5 고리 {L45} mm로 맞추기",
        do=(
            f"홈의 J5 쪽 끝에서 선을 따라 줄자로 {L45} mm 되는 곳이 아래팔 위 타이(①)에 오게 맞춥니다.",
            "①을 풀어 선을 밀거나 당겨 맞춥니다. 선이 남으면 ①과 아래팔 아래 타이(②) 사이로 넘기고, ②도 풀어 팔꿈치 뒤의 "
            "J3 고리로 보냅니다. 모자라면 반대로 J3 고리에서 가져옵니다.",
            "①과 ②를 다시 감습니다. 두 타이 사이의 선은 관에 붙여 곧게 둡니다.",
        ),
        check=(f"홈 끝에서 ①까지 선이 {L45} mm쯤이다.", "①과 ② 사이 선이 곧다."),
        stuck=ac.PHOTO,
        adds=(LOOP45,),
        uses=(Use("tape_measure"),),
        view=BACK_LEFT,
        zoom=3.0,
        center=_FORE_AT,
        labels=(
            Label(FORE_HOUSE, "① 아래팔 위 타이"),
            Label(FORE_FOOT, "② 아래팔 아래 타이"),
            Label(LOOP45, f"J4·J5 고리 {L45} mm"),
        ),
    ),
    Step(
        "turn",
        "돌려 보기",
        "J6, J5, J4를 손으로 끝까지 돌려 선 보기",
        do=(
            "J6: 그리퍼를 손으로 양 끝까지 돌리며, 그리퍼 선 고리가 새 받침의 얇은 벽(선 받이)에 걸리지 않는지 봅니다.",
            "J5: 손목 끝을 양 끝까지 천천히 돌립니다. 선 받이가 손목 1 겉의 J5 서보 선 옆을 지날 때 닿지 않는지, D405 선이 "
            "손목 1과 손목 2 사이 틈으로 끌려 들어가지 않는지 봅니다.",
            "J4: 손목째 몇 각으로 돌려 두고 J5를 다시 돌려 봅니다. D405 고리가 팽팽해지거나 걸리지 않는지 봅니다.",
            "다 보면 손목을 그림 자리로 되돌립니다.",
        ),
        warn=(
            "걸리거나 팽팽하면 더 돌리지 말고 그 자세를 사진으로 보내 주세요.",
            "끝에서 멈춤 기둥이 닿으면 더 밀지 않습니다.",
        ),
        check=(
            "J6, J5, J4 양 끝에서 선이 걸리거나 팽팽하지 않았다.",
            "선이 홈에서 빠지지 않았다.",
        ),
        stuck="걸린 자세를 사진으로 보내 주세요.",
        uses=(Use("phone", note="걸리면 사진", count=False),),
        view=BACK_LEFT,
        labels=(
            Label(f"{W}손목 1/손목 몸통", "② J5: 손목 끝을 양 끝까지"),
            Label(f"{W}손목 2/손목 몸통", "① J6: 그리퍼를 양 끝까지"),
        ),
    ),
)


def _rest(sid: str, kind: str) -> Step:
    work = kind == "work"
    return Step(
        sid,
        "쉬는 자세",
        "핀 빼고 쉬는 자세로 두기",
        kind=kind,
        do=(
            "팔을 두 손으로 받친 채 J3 핀, J2 핀을 차례로 곧게 당겨 뺍니다.",
            "J1 몸통을 위에서 볼 때 시계 방향으로 55°쯤 돌리고, 위팔을 숙이며 아래팔을 접어 아래팔 끝 집을 선반에 얹습니다. "
            "손목은 아래로 늘어지게 둡니다.",
            "접을 때 D405 고리가 팔꿈치 사이나 선반에 끼지 않는지 봅니다.",
            "다 된 모습을 사진으로 보내 주세요.",
        )
        if work
        else (
            "D405 받침을 바꿨습니다: 새 받침, 카메라, 홈과 찍찍이, J4·J5 고리.",
            "다음은 ±5° 판입니다. Claude가 hori1에서 돌리고, 사람은 시작과 끝에만 누릅니다.",
            "헷갈렸던 단계가 있으면 그 단계의 메모에 적어 주세요.",
        ),
        warn=("핀을 빼면 팔이 넘어갑니다. 두 손으로 받칩니다.",) if work else (),
        check=("아래팔 끝이 선반에 얹혀 팔이 혼자 서 있다.", "D405 선이 끼거나 팽팽한 곳이 없다.")
        if work
        else (),
        adds=(REST_PREFIX,) if work else (),
        still=(REST_PREFIX,) if work else (),
        uses=(Use("longnose"), Use("phone", note="다 된 모습", count=False)) if work else (),
        hide=UPRIGHT,
        joint=ac.REST_J1,
        view=wj.REST_VIEW,
    )


STEPS: tuple[Step, ...] = (PREP, *STEPS_WORK, _rest("rest", "work"), _rest("done", "end"))

GUIDE = Guide(
    id="d405-mount",
    kind="assembly",
    title="D405 받침 바꾸기",
    sub=f"새 받침 (M3 × 12 둘) · 카메라 다시 달기 · 선 홈과 찍찍이 · J4·J5 고리 {L45} mm · 손으로 돌려 보기",
    scene=scene,
    steps=STEPS,
    items=OTHER,
)
