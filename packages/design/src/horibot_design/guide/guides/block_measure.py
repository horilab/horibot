"""젠가 블록 재기 (jenga 0007의 5, R1 전에): 가진 디지털 저울(Coms TB727, 0.01 g 단위, 500 g까지, docs/bom.md)로
처음 뽑은 15개를 한꺼번에 한 번 달고, 디지털 캘리퍼스(0.01 mm, 0012)로 아무 셋의 두께를 잰다.

무게는 15로 나눠 시뮬레이션의 블록 무게(jenga params의 mass_g, 지금은 슬라이서 어림 12.6 g)로 쓴다. 시뮬레이션은 블록
무게를 하나만 쓰므로 하나씩 달지 않는다. 두께는 설계 18 mm와 실제 출력의 차를 본다. 사진은 보통 블록을 18 mm보다 조금
두껍게 본다 (jenga 0006의 배경: 두 층 위아래에 +0.4 mm). 출력이 두꺼운지 사진이 틀렸는지는 셋이면 가린다. 셋 가운데
0.2 mm쯤 얇은 것이 있으면 일부러 한 층 얇게 뽑은 둘 가운데 하나다. 블록마다의 흩어짐은 R1 기록으로 맞춘다 (jenga
status.md의 시뮬레이션 과제 값).

두께는 끝면에서 15 mm 안쪽을 잰다: 윗면 가운데의 홈(반길이 9 mm, 입구 밑에서 3.2 mm 넓어진다)과 모서리 깎음(0.8 mm)을
피한 평평한 자리다. 장면 좌표는 mm이고 z가 위다. 저울은 모양을 모르니 어림 상자로 그린다.
"""

from __future__ import annotations

import functools

from build123d import Location

from horibot_design.guide.caliper import Caliper, caliper_shape
from horibot_design.guide.model import Guide, Item, Label, ScenePart, Step, Use, View
from horibot_design.parts import jenga
from horibot_design.parts.shapes import box, solid

BLOCKS = 15
THICK_COUNT = 3  # 두께를 잴 블록 수
SPOT_MM = 15.0  # 두께를 재는 자리: 끝면에서 안쪽으로
HALF_L, HALF_W = jenga.LENGTH / 2, jenga.WIDTH / 2
SCALE_TOP = 28.0  # 저울 판 윗면 높이 (어림)
APART = 230.0  # 저울과 잴 블록 사이 (그림)

# 가진 것 (horibot docs/bom.md, docs/decisions/0012의 가진 측정 도구)
SCALE_ITEM = Item(
    "digital_scale", "디지털 저울", "tool", "Coms TB727 · 0.01 g 단위 · 500 g까지", icon="scale"
)
CALIPER_ITEM = Item("caliper", "디지털 캘리퍼스", "tool", "0.01 mm 단위", icon="caliper")
BLOCK_ITEM = Item(
    "jenga_block", "젠가 블록", "printed", "처음 뽑은 15개 (윗면에 점을 찍은 것)", color="body"
)
ITEMS = {it.key: it for it in (SCALE_ITEM, CALIPER_ITEM, BLOCK_ITEM)}

PILE, SCALE, ONE, CAL = "저울 위 블록", "저울", "잴 블록", "캘리퍼스"


def _caliper() -> Caliper:
    """잴 블록의 두께를 끝면에서 SPOT_MM 안쪽에서 문 캘리퍼스. 자는 블록 옆(+y) 밖에 놓인다."""
    x = APART + HALF_L - SPOT_MM
    y = -HALF_W + 4.5
    return Caliper(a=(x, y, 0.0), b=(x, y, jenga.THICK), side=(0.0, 1.0, 0.0))


@functools.cache
def scene() -> list[ScenePart]:
    body = solid(
        box(-75.0, 75.0, -75.0, 75.0, 0.0, SCALE_TOP - 3.0)
        + box(-62.0, 62.0, -62.0, 62.0, 0.0, SCALE_TOP)
    )
    parts = [ScenePart(SCALE, body, SCALE_ITEM.key, "metal")]
    one = jenga.block()
    for n in range(BLOCKS):
        layer, k = divmod(n, 5)
        shape = one.moved(_at(0.0, (k - 2) * jenga.WIDTH, SCALE_TOP + layer * jenga.THICK))
        parts.append(ScenePart(f"{PILE} {n + 1}", solid(shape), BLOCK_ITEM.key, "body"))
    parts.append(
        ScenePart(ONE, solid(one.moved(_at(APART, 0.0, 0.0))), BLOCK_ITEM.key, "body", count=False)
    )
    parts.append(ScenePart(CAL, caliper_shape(_caliper()), CALIPER_ITEM.key, "frame"))
    return parts


def _at(x: float, y: float, z: float) -> Location:
    return Location((x, y, z))


TOP_VIEW = View((0.0, 0.0, 1.0), (0.0, -1.0, 0.0), 40, 20)
BLOCK_VIEW = View((0.0, 0.0, 1.0), (0.0, -1.0, 0.0), 20, 25)

PREP = Step(
    "prep",
    "준비물",
    "준비물 꺼내 놓기",
    kind="prep",
    do=(
        "처음 뽑은 블록 15개(윗면에 점을 찍은 것), 저울, 캘리퍼스를 평평한 책상에 꺼내 놓습니다.",
        "로봇은 쓰지 않습니다. 5분이면 됩니다.",
    ),
    check=("블록 15개, 저울, 캘리퍼스",),
    # 블록 개수는 무게 단계의 장면 부품(저울 위 15개)에서 한 번만 센다
    uses=(Use(SCALE_ITEM.key), Use(CALIPER_ITEM.key), Use(BLOCK_ITEM.key, qty=BLOCKS, count=False)),
)

WEIGH = Step(
    "weigh",
    "무게",
    "무게: 15개를 한꺼번에 한 번",
    do=(
        "빈 저울을 켜고 0을 맞춥니다.",
        "15개를 한꺼번에 올립니다 (190 g쯤이라 500 g 안입니다). 쌓는 모양은 상관없고, 떨어지지만 않게 둡니다.",
        "값이 멈추면 0.01 g까지 적습니다.",
    ),
    check=("15개를 합친 무게",),
    adds=(SCALE, PILE),
    hide=(ONE, CAL),
    view=TOP_VIEW,
    labels=(
        Label(SCALE, "디지털 저울 (먼저 0 맞추기)"),
        Label(f"{PILE} 13", "15개 한꺼번에"),
    ),
)

THICKNESS = Step(
    "thickness",
    "두께",
    "두께: 아무 셋, 끝면에서 1.5 cm 안쪽",
    do=(
        "캘리퍼스 턱을 끝까지 닫고 0을 맞춥니다.",
        f"아무 블록 셋을 골라, 하나씩 눕혀 들고 끝면에서 {SPOT_MM / 10:g} cm 안쪽(그림의 자리)을 바깥 턱으로 "
        "윗면과 밑면 사이에 뭅니다. 윗면 가운데의 홈과 모서리 깎인 곳을 피해 평평한 면에 턱이 닿게 합니다.",
        "턱이 닿을 만큼만 가볍게 닫고 0.01 mm까지 읽어 적습니다.",
    ),
    warn=("세게 조이면 출력물이 눌려 얇게 나옵니다.",),
    check=("셋의 두께",),
    uses=(Use(BLOCK_ITEM.key, qty=THICK_COUNT, count=False),),
    adds=(ONE, CAL),
    still=(ONE,),
    mount=(ONE, CAL),
    focus=(ONE, CAL),
    view=BLOCK_VIEW,
    labels=(
        Label(CAL, f"끝면에서 {SPOT_MM / 10:g} cm 안쪽"),
        Label(ONE, "윗면 홈은 피한다", at=(APART, 0.0, jenga.THICK)),
    ),
)

DONE = Step(
    "done",
    "끝",
    "잰 값 보내기",
    kind="end",
    do=(
        "잰 값을 대화창에 적어 주세요. 예: 무게 189.21 / 두께 18.05 18.07 18.04",
        "Claude가 시뮬레이션의 블록 무게와 탑 높이 셈에 넣습니다. 잘 안 읽히는 값이 있으면 그것만 다시 부탁드립니다.",
    ),
    hide=(CAL,),
    focus=(ONE,),
    view=BLOCK_VIEW,
)

GUIDE = Guide(
    id="block-measure",
    kind="measure",
    title="젠가 블록 재기",
    sub="R1 전에 · 15개 무게 한 번과 셋의 두께 · 디지털 저울(0.01 g)과 디지털 캘리퍼스 · 5분쯤",
    scene=scene,
    steps=(PREP, WEIGH, THICKNESS, DONE),
    items=ITEMS,
)
