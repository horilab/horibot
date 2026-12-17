"""젠가 휘는 손끝 조립 (jenga 갈래 007, 2026-12-17): 머리에 M3 너트를 넣고, 힘 재는 부분(판 44)을 머리 밑 홈에 밀어
끼운 뒤 M3 × 8로 조이고, 표식 홈 여섯에 펜을 칠한다 (parts/jenga_tools.py).

정한 것 (2026-12-17):
- 차례는 너트 → 끼우기 → 볼트다. 너트 홈은 머리 밑면으로 트여 있어, 힘 재는 부분을 끼우면 그 판이 덮어 너트가 빠지지
  않는다. 그래서 너트와 끼우기는 머리를 뒤집은 채 하고, 볼트는 끼운 뒤에 넣는다 (볼트를 먼저 깊이 넣으면 끝이 홈에
  나와 제비꼬리가 걸린다).
- 따로 하는 손 시험(12-15에 Claude가 낸 흔들기, 밀었다 놓기, 블록 매달기)은 뺐다 (2026-12-17 사용자 "무슨말인지
  모르겠네 그럼 내가 손시험을 해서 너한테 뭘 알려줘야 하는거야?"). 블록 하나의 휨(셈 0.4 mm)을 눈으로 보라는 것은 사람에게
  보기를 맡기는 것이고, 같은 것을 로봇 책상 시험이 카메라로 잰다. 부러짐과 덜컹거림, 밀었다 놓으면 돌아오는지만 볼트
  단계의 확인에 둔다. 사람이 알려 줄 것은 이상할 때의 사진뿐이다.
- 로봇 책상 시험(jenga rnd/007-tools의 flex_check.py)은 단계로 넣지 않고 끝 단계에 사람이 할 일만 적는다: 시험은
  Claude가 시작 말 뒤에 띄우고, 잠금마다 할 일이 로봇 쪽 글로도 나온다.

장면 좌표는 도구 좌표를 x축 둘레로 -90° 돌린 것이다 (안내 틀은 y가 위): 장면 (x, y, z) = 도구 (x, z, -y). 도구가
손가락에 매달린 모습(머리가 위, 끝이 아래)이다.
"""

from __future__ import annotations

from build123d import Compound, Location, Plane, RegularPolygon, Rot, extrude

from horibot_design.guide.catalog import printed_items
from horibot_design.guide.model import Guide, Item, Label, Move, ScenePart, Spot, Step, Use, View
from horibot_design.parts import jenga_tools as jt
from horibot_design.parts.shapes import cyl_x, solid

Vec = tuple[float, float, float]
TO_SCENE = Rot(-90, 0, 0)  # 도구 좌표 → 장면 좌표


def v(x: float, y: float, z: float) -> Vec:
    """도구 좌표의 점이나 방향을 장면 좌표로."""
    return (x, z, -y)


def _s(shape: Compound) -> Compound:
    return solid(TO_SCENE * shape)


# ------------------------------------------------------------------------------------------------
# 부품 목록

HEAD_KEY = "jenga_tool_head"
CART_KEY = f"jenga_tool_force_{jt.LEAF:.0f}"
_UPV = (0.0, 1.0, 0.0)
_THUMBS = {
    HEAD_KEY: View(_UPV, (1.0, 0.0, 0.6), 35, 0),
    CART_KEY: View(_UPV, (0.2, 0.0, 1.0), 15, 0),
}
PRINTED: dict[str, Item] = {
    k: Item(it.key, it.name, it.kind, it.meta, file=it.file, color=it.color, thumb=_THUMBS[k])
    for k, it in printed_items(
        {k: jt.LABELS[k] for k in (HEAD_KEY, CART_KEY)},
        {k: (None, None, "white") for k in (HEAD_KEY, CART_KEY)},
    ).items()
}
OTHER: dict[str, Item] = {
    it.key: it
    for it in (
        Item(
            "m3x8",
            "M3 × 8",
            "hardware",
            "유두 렌치볼트 (가진 것)",
            draw={"t": "cap", "L": 8},
        ),
        Item("hexkey", "육각렌치", "tool", "2.5 mm (유두 M3)", icon="hex"),
        Item("pen", "네임펜", "tool", "검은색. 표식 홈을 칠한다", icon="pen"),
    )
}

# ------------------------------------------------------------------------------------------------
# 장면 부품

HEAD, CART, NUT, BOLT, INK = "머리", "힘 재는 부분", "너트", "조임 볼트", "펜 줄"
NUT_Z = jt.SEAT_Z + jt.BOLT_UP  # 너트와 볼트의 축 높이 (도구 z)


def _nut() -> Compound:
    """머리의 너트 홈에 든 M3 너트 (맞변 5.5, 두께 2.4). 홈(jt.head의 nut_trap)과 같은 평면이라 맞변이 홈 옆벽을 본다."""
    hexagon = extrude(RegularPolygon(5.5 / 2, 6, major_radius=False), amount=1.2, both=True)
    plane = Plane(origin=(jt.NUT_X, 0.0, NUT_Z), x_dir=(0.0, 0.0, -1.0), z_dir=(1.0, 0.0, 0.0))
    nut = solid(hexagon.moved(Location(plane)))
    return solid(nut - cyl_x(1.6, jt.NUT_X - 2.0, jt.NUT_X + 2.0, 0.0, NUT_Z))


def scene() -> list[ScenePart]:
    return [
        ScenePart(HEAD, _s(jt.head()), HEAD_KEY, "body"),
        ScenePart(NUT, _s(_nut()), "nut_m3", "metal"),
        ScenePart(CART, _s(jt.cartridge(jt.LEAF)), CART_KEY, "body"),
        ScenePart(BOLT, _s(jt.clamp_bolt()), "m3x8", "metal"),
        ScenePart(INK, _s(jt.ink(jt.LEAF)), "pen", "cap", count=False),
    ]


# ------------------------------------------------------------------------------------------------
# 단계

PHOTO = "막히면 그 자리를 사진으로 보내 주세요."
UP = (0.0, 1.0, 0.0)
FLIP = (0.0, -1.0, 0.0)  # 머리를 뒤집어 든 모습 (밑면이 위)
FRONT = View(UP, (0.3, 0.0, 1.0), 15, 0)  # 얇은 판이 보이는 옆에서
_MARKS = jt.mark_points()  # +x 끝의 표식 셋: 틀 낮은 줄, 틀 높은 줄, 덩이 줄

PREP = Step(
    "prep",
    "준비물",
    "준비물 꺼내 놓기",
    kind="prep",
    do=(
        "흰 판(jenga-tool-white-1)에서 두 조각을 떼어 둡니다: 머리(위에 손가락 홈이 난 네모난 덩이)와 힘 재는 부분(얇은 "
        "판 두 장이 든 납작한 몸). 실이 남은 곳은 걷어 냅니다.",
        "M3 × 8 하나, M3 너트 하나, 2.5 mm 육각렌치, 검은 네임펜을 꺼내 둡니다.",
    ),
    check=(
        "두 조각에 갈라지거나 덜 뽑힌 곳이 없다.",
        "힘 재는 부분의 얇은 판 두 장(두께 0.8 mm)이 끊기거나 휘지 않았다.",
    ),
    stuck="갈라지거나 덜 뽑힌 곳이 있으면 사진으로 보내 주세요.",
    uses=(Use("hexkey"), Use("pen")),
)

STEPS_WORK: tuple[Step, ...] = (
    Step(
        "nut",
        "너트",
        "머리 밑면의 육각 홈에 M3 너트 넣기",
        do=(
            "머리를 뒤집어 밑면이 위로 오게 듭니다. 밑면 가운데에 길게 판 홈(제비꼬리 홈)이 있고, 그 옆 한쪽 끝 가까이에 "
            "육각 홈이 있습니다.",
            "너트를 육각 홈에 넣어 바닥까지 밀어 넣습니다 (렌치 끝이나 핀셋으로 누릅니다).",
        ),
        warn=("다음 단계(끼우기)가 끝날 때까지 머리를 뒤집은 채 둡니다: 너트가 빠질 수 있습니다.",),
        check=(
            "너트가 홈 안으로 다 들어가 밑면 위로 튀어나오지 않는다.",
            "머리 끝면(너트 쪽)의 작은 구멍으로 들여다보면 너트 구멍이 가운데에 보인다.",
        ),
        stuck=PHOTO,
        adds=(HEAD, NUT),
        still=(HEAD,),
        moves=(Move((NUT,), (0.0, -10.0, 0.0)),),
        view=View(FLIP, (1.0, 0.0, -0.5), 50, 0),
        zoom=1.6,
        center=v(jt.NUT_X / 2, 0.0, jt.SEAT_Z),
        labels=(
            Label(NUT, "M3 너트 (육각 홈)"),
            Label(HEAD, "제비꼬리 홈", v(0.0, 8.0, jt.SEAT_Z)),
        ),
    ),
    Step(
        "slide",
        "끼우기",
        "힘 재는 부분을 머리 밑 홈에 밀어 끼우기",
        do=(
            "머리를 뒤집어 든 그대로, 힘 재는 부분도 거꾸로 들어 판 위의 제비꼬리(사다리꼴로 솟은 혀)를 머리 홈의 트인 옆에 "
            "맞춥니다.",
            "막힌 끝에 닿을 때까지 밀어 넣습니다. 너트 홈은 이제 판에 덮여 너트가 빠지지 않습니다.",
        ),
        check=(
            "막힌 끝에 닿아 더 들어가지 않고, 힘 재는 부분이 머리 폭의 가운데에 있다.",
            "힘을 크게 주지 않아도 밀려 들어간다 (홈의 틈은 재지 않은 값이다. 빡빡하거나 많이 헐거우면 알려 주세요).",
        ),
        stuck="끼지 않으면 억지로 밀지 말고 사진으로 보내 주세요.",
        adds=(CART,),
        moves=(Move((CART,), v(0.0, 40.0, 0.0)),),
        view=View(FLIP, (1.0, 0.0, -0.5), 30, 0),  # 너트 쪽 끝면에서: 밀어 넣는 길이 옆으로 보인다
        labels=(Label(HEAD, "홈의 트인 옆", v(0.0, jt.HEAD[1] / 2, jt.SEAT_Z + 3.0)),),
    ),
    Step(
        "bolt",
        "볼트",
        "머리 끝면의 구멍에 M3 × 8을 넣어 조이기",
        do=(
            "도구를 바로 세웁니다 (머리가 위). 너트가 든 쪽 머리 끝면의 작은 구멍에 M3 × 8을 넣습니다.",
            "2.5 mm 육각렌치로 돌려 너트에 물립니다. 볼트 끝이 제비꼬리에 닿아 빡빡해지면 살짝만 더 돌립니다.",
            "맨 아래 가는 끝을 손가락으로 머리 쪽으로 살짝 밀었다 놓아 봅니다.",
        ),
        warn=("세게 조이지 않습니다: 출력한 머리가 갈라질 수 있습니다.",),
        check=(
            "머리를 쥐고 힘 재는 부분을 흔들어도 덜컹거리지 않는다.",
            "가는 끝을 밀었다 놓으면 제자리로 돌아온다.",
        ),
        stuck="부러진 데가 있거나, 덜컹거리거나, 밀었다 놓아도 안 돌아오면 사진으로 보내 주세요.",
        adds=(BOLT,),
        uses=(Use("hexkey"),),
        moves=(Move((BOLT,), (12.0, 0.0, 0.0)),),
        view=View(UP, (1.0, 0.0, 0.6), 25, 0),
        zoom=1.6,
        center=v(jt.HEAD[0] / 2, 0.0, NUT_Z),
        labels=(Label(BOLT, "M3 × 8"),),
    ),
    Step(
        "ink",
        "펜",
        "표식 홈 여섯에 검은 펜 칠하기",
        do=(
            "힘 재는 부분의 양 끝(머리 밖)에 계단처럼 턱이 셋씩 있고, 턱마다 짧은 홈이 하나씩 있습니다: ① 틀의 낮은 턱, "
            "② 틀의 높은 턱, ③ 덩이의 턱. 한 끝에 셋, 모두 여섯이고 홈은 머리 쪽(위)을 봅니다.",
            "검은 네임펜으로 홈 안을 채우듯 칠합니다.",
            "홈 밖으로 묻은 잉크는 마르기 전에 휴지로 닦아 냅니다. 마를 때까지 만지지 않습니다.",
        ),
        check=(
            "여섯 줄이 다 검고 끊긴 데가 없다.",
            "줄 둘레의 흰 면에 번진 잉크가 없다 (카메라는 흰 면 위의 검은 줄을 읽는다).",
        ),
        stuck="홈이 덜 뽑혀 줄이 끊겨 보이면 사진으로 보내 주세요.",
        adds=(INK,),
        uses=(Use("pen"),),
        view=View(UP, (0.0, 0.0, 1.0), 45, 0),
        zoom=1.3,
        center=v(0.0, 0.0, _MARKS[1][1]),
        spots=tuple(
            Spot(INK, num, tuple(v(s * x, 0.0, z) for s in (1, -1)))
            for (x, z, _part), num in zip(_MARKS, ("①", "②", "③"), strict=True)
        ),
    ),
)

DONE = Step(
    "done",
    "끝",
    "휘는 손끝 조립 끝",
    kind="end",
    do=(
        '휘는 손끝을 조립했습니다. 대화창에 알려 주실 것은 없습니다: 준비되면 "시작"이라고만 해 주세요. 이상한 곳이 '
        "있었으면 그때만 사진을 보내 주세요.",
        '로봇 책상 시험은 곁에 계실 때 시작 말("시작")을 하시면 Claude가 띄웁니다. 처음 쌓기 때 블록을 놓던 집는 자리 '
        "둘레 10 cm를 비워 둡니다.",
        "건네기: 로봇이 그 자리 위에서 손가락을 모으고 멈춥니다 (잠금). 머리 윗면의 홈을 모은 손끝에 끝까지 밀어 "
        "끼우고(머리 윗면이 손가락 어깨에 닿게) 잡은 채로, 게임패드 A를 1초 눌러 잠금을 풉니다. 로봇이 홈 안에서 손가락을 "
        "벌려 쥡니다. 볼트는 어느 쪽에 와도 됩니다 (양 끝의 줄이 같은 꼴입니다).",
        "그다음은 로봇이 혼자 합니다: 카메라로 줄을 보고, 끝을 책상에 세 번 눌렀다 뗍니다 (마지막은 60초 버팁니다).",
        "돌려받기: 로봇이 건네받은 자리로 돌아와 다시 멈춥니다. 도구를 잡고 A 1초 → 손가락이 모이면 도구를 빼고 다시 "
        "A 1초 → 로봇이 쉬는 자세로 갑니다.",
    ),
    view=FRONT,
)

STEPS: tuple[Step, ...] = (PREP, *STEPS_WORK, DONE)

GUIDE = Guide(
    id="jenga-tool",
    kind="assembly",
    title="젠가 휘는 손끝 조립",
    sub="머리에 너트 · 힘 재는 부분 끼우기 · M3 × 8 조이기 · 표식 홈 여섯에 펜 · 로봇 시험에서 할 일",
    scene=scene,
    steps=STEPS,
    items={**PRINTED, **OTHER},
    bundle="jenga-tool-white-1",
)
