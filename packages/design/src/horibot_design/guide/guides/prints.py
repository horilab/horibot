"""출력 안내 정의 (0036의 옮기는 계획 2). 판마다의 할 일은 출력 준비 도구의 판 계획(data/prints/<묶음>/)에서 만든다.

다시 뽑을 판은 모자란 부품만 모아 새 묶음으로 내고(`slicing plan --name <묶음>-r1 ...`), 그 출력 안내의 bundles에
뽑는 차례대로 더한다. 조립 안내는 자기 묶음(Guide.bundle)을 담은 출력 안내에서 출력 부품의 판을 찾는다.
"""

from __future__ import annotations

from horibot_design.guide.model import PrintGuide

JENGA_FIT = PrintGuide(
    id="jenga-fit-print",
    title="젠가 도구·돌림판 맞춤 시험편 출력",
    sub=(
        "흰 판 하나(돌림판 시험편 일곱: 보드 상자, 서보 자리, 혼에 무는 통, 굴림대 축, 굴림대 통 셋. 휘는 손끝 머리 하나와 "
        "판 44 힘 재는 부분 하나)와 검정 판 하나(쟁반 시험 테 둘). 흰 판 2시간 25분, 검정 판 1시간 23분이라 밤 10시 전에 "
        "둘 다 끝나게 늦어도 저녁 6시에 흰 판을 건다. 큰 부품(받침, 판, 상판, 나머지 힘 재는 부분 셋)은 이것으로 맞춰 본 뒤에 뽑는다"
    ),
    bundles=("jenga-fit-white-1", "jenga-fit-black-1"),
)

TURNTABLE = PrintGuide(
    id="turntable-print",
    title="돌림판 출력",
    sub=(
        "검정 판 하나(젠가 상판, 12-13에 뽑음)와 흰 판 하나(받침대, 받침, 테, 통, 작은 것들). 흰 판은 3시간 남짓이라 "
        "밤 10시 전에 끝나게 저녁 7시 전에 건다"
    ),
    bundles=("turntable-black-1", "turntable-white-1"),
)

ARM = PrintGuide(
    id="arm-print",
    title="팔 출력",
    sub=(
        "흰 판 둘(J1 몸통과 위팔, 아래팔과 쉬는 자세 선반)을 다 뽑고 검정으로 바꾼다. 검정 판 1, 2는 베이스, 어깨, "
        "J3·J4 속 부품, 덮개, 누르개, 글자 핀 시험편. 판 1의 어깨 허브 판은 퍼지 선 위에 뽑혀 그것만 다시 뽑는다. "
        "검정 판 3은 책상에 무는 판, 어댑터 덮개, 어깨 베어링(6808)을 미는 도구, 서보 받침 하나(J1, J3, J4에 셋이 든다). "
        "검정 판 4는 파이 판 둘과 글자 여덟(핀은 위팔 2.3, 아래팔 2.4 mm). 철망 판은 파이 덮개 철망 둘(봉지째인 "
        "팬의 M2.5 나사에 맞췄다). 판마다 밤 10시 전에 끝나게 건다"
    ),
    # 뽑는 차례로 둔다: 어깨 허브 판(arm-black-1-r1)은 검정 판 2 다음, 판 3 전에 뽑는다 (2026-11-23). 남은 검정은
    # 프리셋이 같아 판 둘로 모았다: J1 조립에 쓰는 판(arm-black-4)이 먼저, 글자를 살살 떼도록 글자 판(arm-black-5)이
    # 마지막이다 (2026-11-24, 사용자). 파이 덮개 철망(pi-grille)은 팬 나사를 잰 밤에 내서 그날 밤 뽑았다
    bundles=(
        "arm-white-1",
        "arm-white-2",
        "arm-black-1",
        "arm-black-1-r1",
        "arm-black-4",
        "arm-black-5",
        "pi-grille",
    ),
)
