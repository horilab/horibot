"""관절 각 보정의 무게 모형 (docs/decisions/0049의 5): 링크마다 질량과 무게 중심을 `data/masses.json`에 쓴다.

컨트롤러는 이 모형으로 자세마다 관절이 버티는 토크를 셈하고, 토크 → 각 표로 서보가 읽은 각을 실제 각으로 바꾼다
(관절 층). 로봇 모델 파일에 같이 실려 카메라 캘리브레이션 모듈과 로봇 모듈도 같은 값을 쓴다.

- 값: 팔 전체 모델의 점 질량(`studies.rest_pose.arm_masses`, 그리퍼 포함, 든 짐 없음)을 링크마다 하나로 합친다.
  버팀 토크는 질량과 자리에 곧게 비례해서, 점 여럿과 합친 무게 중심 하나의 토크가 같다.
- 링크 6(J6 뒤: 그리퍼와 플랜지)은 무게 중심을 J6 축 위로 옮긴다: 축 밖에 둔 몫을 넣어 맞춰도 캘리브레이션
  사진을 더 맞히지 못했다 (2026-12-04, 셋째·넷째 판). 그래서 보정은 J6 각에 기대지 않는다. 표를 맞춘 모형과 같아야
  표가 맞는다.

    uv run python -m horibot_design.masses build   # data/masses.json을 다시 쓴다
    uv run python -m horibot_design.masses check   # 지금 설계와 같은지 본다 (pytest도 본다)
"""

from __future__ import annotations

import argparse
import json
from typing import Any

from horibot_design.statics import GRAVITY
from horibot_design.values import REPO_ROOT

OUT = REPO_ROOT / "data" / "masses.json"
LINKS = 6
ON_AXIS_LINK = 6  # 무게 중심을 축 위로 옮기는 링크 (J6 축은 링크 좌표계의 y)
NOTE = (
    "관절 각 보정의 무게 모형 (0049의 5): 링크 k(관절 k가 움직이는 몸)의 질량과, 링크 k 좌표계에서 본 무게 중심. "
    "설계의 점 질량을 합쳤다 (그리퍼 포함, 든 짐 없음). 링크 6은 무게 중심을 J6 축 위에 둔다. "
    "horibot_design.masses가 쓴다. 손으로 고치지 않는다"
)


def content() -> dict[str, Any]:
    """설계에서 낸 파일 내용."""
    from horibot_design.studies import rest_pose

    _robot, points = rest_pose.arm_masses(True)
    links: list[dict[str, Any]] = []
    for link in range(1, LINKS + 1):
        on = [p for p in points if p.link == link]
        mass = sum(p.mass for p in on)
        if mass <= 0.0:
            raise ValueError(f"링크 {link}에 질량이 없다")
        center = [sum(p.mass * p.position[k] for p in on) / mass for k in range(3)]
        if link == ON_AXIS_LINK:
            center = [0.0, center[1], 0.0]
        links.append({"link": link, "mass_kg": mass, "center_m": center})
    unknown = sorted({p.link for p in points} - set(range(LINKS + 1)))
    if unknown:
        raise ValueError(f"모르는 링크 번호: {unknown}")
    return {"note": NOTE, "gravity_m_s2": GRAVITY, "links": links}


def text_of(data: dict[str, Any]) -> str:
    return json.dumps(data, ensure_ascii=False, indent=1) + "\n"


def build() -> int:
    data = content()
    OUT.write_text(text_of(data), encoding="utf-8", newline="\n")
    total = sum(link["mass_kg"] for link in data["links"])
    print(
        f"{OUT.relative_to(REPO_ROOT)}: 링크 {len(data['links'])}개, 움직이는 질량 {total * 1e3:.1f} g"
    )
    return 0


def check() -> list[str]:
    """data/masses.json이 지금 설계와 같은지 본다. 문제를 모아 낸다."""
    if not OUT.exists():
        return [f"{OUT.relative_to(REPO_ROOT)}이 없다 (build로 만든다)"]
    if OUT.read_text(encoding="utf-8") != text_of(content()):
        return ["설계가 바뀌었다: uv run python -m horibot_design.masses build로 다시 쓴다"]
    return []


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m horibot_design.masses", description="관절 각 보정의 무게 모형 (0049의 5)"
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("build", help="설계에서 data/masses.json을 다시 쓴다")
    sub.add_parser("check", help="data/masses.json이 지금 설계와 같은지 본다")
    ns = parser.parse_args(argv)
    if ns.command == "build":
        return build()
    problems = check()
    print("\n".join(problems) if problems else "무게 모형이 지금 설계와 같다")
    return 1 if problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
