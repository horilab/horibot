"""안내 정의. 안내 하나가 모듈 하나(출력 안내는 prints.py에 모은다)이고, 여기 ALL에 차례대로 둔다 (처음 화면의
목록 차례).

처음 화면에는 지금 쓸 안내만 둔다 (아티팩트 한 판에 파일이 511개까지다). 끝난 안내는 목록에서 빼고, 다른 안내가
쓰지 않으면 모듈도 지운다 (git 기록에 있다, 2026-11-30). 첫 관절(first_joint), 어깨(j2_shoulder), 위팔(upper_arm)은
목록에서 뺐지만 뒤의 안내가 그 장면과 부품을 이어 쓴다. 조립 안내가 쓰지 않는 단순한 출력(젠가 블록 등)은 사이트에
출력 안내를 두지 않는다.
"""

from __future__ import annotations

from horibot_design.guide.guides import (
    base_pi,
    d405_tie,
    forearm,
    j1_base,
    prints,
    wrist_join,
)
from horibot_design.guide.model import Guide, PrintGuide

ALL: tuple[Guide | PrintGuide, ...] = (
    d405_tie.GUIDE,
    base_pi.GUIDE,
    forearm.GUIDE,
    wrist_join.GUIDE,
    prints.ARM,
    j1_base.GUIDE,
)

# 끝낸 안내에 남은, 알고 있는 검사 결과: (안내 id, 단계 id) → 까닭. guide check가 알리기만 하고 막지 않는다. 안내를 실제로
# 한 대로 고치면 지운다 (status.md의 조립).
KNOWN: dict[tuple[str, str], str] = {
    ("j1-base", "servo-in"): (
        "실제로는 누름 틀을 끼운 서보에 허브를 다시 달아 한 덩어리로 넣었다 (2026-11-24)"
    ),
    ("j1-base", "shelf"): "렌치를 넣는 방향을 그리지 않았다. 조립은 끝났다 (2026-11-24)",
    ("base-pi", "trays-on"): (
        "실제로는 hori2는 판 나사를 먼저 조이고 젠더를 꽂았고, hori1은 이 나사를 빼고 셋만 조였다 (2026-11-25)"
    ),
}
