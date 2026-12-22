"""안내 정의. 안내 하나가 모듈 하나(출력 안내는 prints.py에 모은다)이고, 여기 ALL에 차례대로 둔다 (처음 화면의
목록 차례).

처음 화면에는 지금 쓸 안내만 둔다. 끝난 안내는 목록에서 빼고, 다른 안내나 시험이 쓰지 않으면 모듈도 지운다 (git
기록에 있다). 팔 조립이 끝나 남은 안내를 모두 뺐다 (2026-12-03). 첫 관절부터 손목 잇기, D405 선 묶기, 팔 출력까지의
모듈은 남긴다: 다음 안내(D405 받침 달기 등)가 손목 장면과 부품을 이어 쓰고, 사이트 시험(tests/test_guide.py)이 이
안내들로 사이트 만들기를 본다. 조립 안내가 쓰지 않는 단순한 출력(젠가 블록 등)은 사이트에 출력 안내를 두지 않는다.
D405 받침 바꾸기도 끝나 뺐다 (2026-12-03에 달았다). 안내마다 같은 부품도 형상 파일이 따로 생겨(꼭짓점 반올림이 조금 달라
해시가 다르다) 둘을 같이 두면 한 판의 파일 수 한도(511개)를 넘었다. 세운 보드 자리도 끝나(2026-12-04 밤에 찍었다) 목록과
모듈에서 뺐다 (2026-12-06). 젠가 블록 재기도 끝나(2026-12-06에 쟀다) 같은 날 뺐다. 젠가 돌림판의 출력과 조립 안내를
더했다 (2026-12-13, jenga 갈래 006). 돌림판을 길 1(parts/turntable_wide.py)로 다시 그려 옛 돌림판의 출력·조립 안내를
목록에서 빼고, 젠가 도구·돌림판 맞춤 시험편의 출력 안내를 더했다 (2026-12-15, jenga 갈래 006·007). 옛 안내 모듈
(guides/turntable.py, prints.TURNTABLE)은 길 1을 horibot 갈래 006으로 옮길 때 지운다. 도구의 출력과 조립은 끝나
(2026-12-17) 목록에서 뺐다: 손끝을 다시 뽑게 되면 너트 홈을 고친 뒤 되돌린다 (prints.JENGA_TOOL, guides/jenga_tool.py).
"""

from __future__ import annotations

from horibot_design.guide.guides import prints, turntable_wide
from horibot_design.guide.model import Guide, PrintGuide

# 젠가 돌림판 길 1 (jenga 갈래 006): 조립 안내(2026-12-22)와 진짜 부품의 출력 안내. 맞춤 시험편(prints.JENGA_FIT)은 쓰지 않는다:
# 시험편 없이 진짜 부품을 바로 뽑았다 (2026-12-17 사용자)
ALL: tuple[Guide | PrintGuide, ...] = (turntable_wide.GUIDE, prints.JENGA_TURNTABLE)

# 목록에 있는 안내에 남은, 알고 있는 검사 결과: (안내 id, 단계 id) → 까닭. guide check가 알리기만 하고 막지 않는다.
# 안내를 실제로 한 대로 고치거나 목록에서 빼면 지운다.
KNOWN: dict[tuple[str, str], str] = {}
