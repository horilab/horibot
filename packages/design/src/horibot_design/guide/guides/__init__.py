"""안내 정의. 안내 하나가 모듈 하나(출력 안내는 prints.py에 모은다)이고, 여기 ALL에 차례대로 둔다 (처음 화면의
목록 차례).

처음 화면에는 지금 쓸 안내만 둔다. 끝난 안내는 목록에서 빼고, 다른 안내나 시험이 쓰지 않으면 모듈도 지운다 (git
기록에 있다). 팔 조립이 끝나 남은 안내를 모두 뺐다 (2026-12-03). 첫 관절부터 손목 잇기, D405 선 묶기, 팔 출력까지의
모듈은 남긴다: 다음 안내(D405 받침 달기 등)가 손목 장면과 부품을 이어 쓰고, 사이트 시험(tests/test_guide.py)이 이
안내들로 사이트 만들기를 본다. 조립 안내가 쓰지 않는 단순한 출력(젠가 블록 등)은 사이트에 출력 안내를 두지 않는다.
"""

from __future__ import annotations

from horibot_design.guide.guides import d405_mount
from horibot_design.guide.model import Guide, PrintGuide

ALL: tuple[Guide | PrintGuide, ...] = (d405_mount.GUIDE,)

# 목록에 있는 안내에 남은, 알고 있는 검사 결과: (안내 id, 단계 id) → 까닭. guide check가 알리기만 하고 막지 않는다.
# 안내를 실제로 한 대로 고치거나 목록에서 빼면 지운다.
KNOWN: dict[tuple[str, str], str] = {}
