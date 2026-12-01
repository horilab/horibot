"""장면 파일 (crates/collision의 `Scene`, docs/decisions/0046-software-foundation.md의 5): 책상 위의 물체를 볼록
조각으로 나눠 베이스 좌표계 [mm]의 JSON으로 쓴다.

로봇 모듈의 길 찾기와 검사(`cargo run --release -p horibot-robot-module -- path|check --scene <파일> …`)가 읽는다.
컨트롤러는 장면을 모른다 (0023의 1). 나누기는 부딪힘 검사의 형상과 같은 방법이다 (collision.decompose, 0041):
거의 볼록하면 볼록 껍질 하나, 아니면 CoACD로 나누고, 조각이 겉을 0.05 mm 안에서 감싸는지 본다. 같은 형상은
다시 나누지 않게 build/scene-cache/에 둔다 (열쇠는 형상의 B-rep 성질과 나누기 설정).

파일: `{"name": …, "objects": [{"name": …, "margin_mm": …, "pieces": [[[x, y, z], …], …]}]}`.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from horibot_design import collision as cl
from horibot_design.values import REPO_ROOT

if TYPE_CHECKING:
    from build123d import Compound

CACHE = REPO_ROOT / "build" / "scene-cache"
SCENES = REPO_ROOT / "build" / "scenes"


@dataclass(frozen=True)
class SceneObject:
    """장면의 물체 하나: 베이스 좌표계에 놓인 형상, 팔 사이에 둘 여유, 형상을 옮겨 놓을 거리 [mm]. 옮김은 나눈 조각에
    더한다: 놓은 자리를 실측으로 바꿔도 다시 나누지 않는다."""

    name: str
    shape: Compound
    margin_mm: float
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)


def _key(shape: Compound) -> str:
    text = json.dumps(
        {
            "mesh": [cl.MESH_TOLERANCE_MM, cl.MESH_ANGLE_RAD],
            "coacd": cl.COACD_THRESHOLD,
            "convex": cl.CONVEX_ENOUGH,
            "shape": cl.signature(shape),
        },
        ensure_ascii=False,
    )
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def pieces_of(shape: Compound) -> list[np.ndarray]:
    """형상(베이스 좌표계)의 볼록 조각: 조각마다 꼭짓점 [mm]. 나눈 적이 있으면 캐시에서 읽는다."""
    path = CACHE / f"{_key(shape)}.json"
    if path.exists():
        data = json.loads(path.read_text(encoding="utf-8"))
        return [np.asarray(p, dtype=np.float64) for p in data["pieces"]]
    V, F = cl.mesh_of(shape)
    raw, how = cl.decompose(V, F, hardware=False, force_hull=False)
    pieces, how, cover = cl.finish(V, F, raw, how, comps_hull=how.startswith("hull"))
    CACHE.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(
            {"how": how, "coverage_mm": round(cover, 4), "pieces": [p.tolist() for p in pieces]}
        ),
        encoding="utf-8",
    )
    return pieces


def write(path: Path, name: str, objects: list[SceneObject]) -> Path:
    """장면 파일을 쓴다."""
    body = {
        "name": name,
        "objects": [
            {
                "name": o.name,
                "margin_mm": o.margin_mm,
                "pieces": [
                    np.round(p + np.asarray(o.offset), 3).tolist() for p in pieces_of(o.shape)
                ],
            }
            for o in objects
        ],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(body, ensure_ascii=False) + "\n", encoding="utf-8")
    return path
