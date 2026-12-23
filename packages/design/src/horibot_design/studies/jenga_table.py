"""돌림판 위 탑의 자세 표 (jenga 갈래 006·007, 2026-12-24).

탑을 돌림판에 얹으면 로봇은 늘 한쪽(벽 쪽)에서 일한다: 밀 때는 벽 쪽에서 사람 쪽으로 밀고, 나온 끝을 벽 쪽으로 돌려 물고, 그 자리에서 위에
놓는다. 팔꿈치(J3)에 무게가 실리는 자세라 서서 떨지 않는다 (12-23: 무게가 0.10 N·m 안이면 떤다).

이름마다 후보를 좋은 차례로 낸다. 후보 하나는 판의 각 turn [°]과 그때의 관절 각이다. turn은 설계 탑(판의 각 0°에서 홀수 층이 베이스 +x)을
위에서 보아 반시계로 돌린 양이다. 이름의 꼴은 jenga `jenga_skills.names`이고, 도구로 미는 자세는 "12/0/+"처럼 따로 둔다.

- 미는 자세: 도구 끝이 끝면 앞 30 mm, J6은 ±25° 안(카메라가 도구 옆면의 표식을 본다).
- 무는 자세, 놓는 자세: `export_poses`와 같은 출발 자세. 무는 자세는 카메라가 탑 쪽에 있는 것이 먼저다 (물 블록의 옆면이 보인다).
- 보는 자세: 팔은 두 자세(TOUR)로만 서고 판이 돈다. 책상 위 탑의 표에서 탑에 견준 카메라의 높이와 거리를 그대로 쓴다.

    uv run python -m horibot_design.studies.jenga_table <낼 파일> <책상 위 탑의 자세 표> --at 200 192 --base 42.4
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
from collections.abc import Callable, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from horibot_design.pages import jenga_tools_page as jp
from horibot_design.robot import rotation
from horibot_design.statics import frame_poses, holding_torques
from horibot_design.studies import jenga as jg
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.packaging import DEG, MM, Z

PEDESTAL = 65.0
"""돌림판 받침의 반폭 [mm] (지름 140을 네모로 본 것)"""
PUSH_STEPS = (-30.0, -10.0, 0.0, 15.0, 30.0, 38.0)
"""도구 끝이 서는 자리: 끝면에서 들어간 깊이 [mm]"""
SIDES = (0.0, -8.0, 8.0, -16.0, 16.0)
"""일하는 쪽 [°]: 미는 방향이 베이스 +x에서 +y로 돈 각"""
QUIET = 0.17
"""팔꿈치에 이만큼 [N·m]은 실려야 떨지 않는다"""
KEEP = 3
"""이름마다 남기는 후보 수"""
VIEW_STEP = 15
TOUR = {
    "03": ("03", 130.0),
    "04": ("03", -50.0),
    "01": ("03", 40.0),
    "05": ("03", -140.0),
    "06": ("06", -50.0),
    "02": ("06", 130.0),
    "08": ("06", -140.0),
    "07": ("06", 40.0),
}
"""둘레 보기의 이름 → 본뜰 책상 위 보기와, 탑에서 본 카메라 쪽 [°]. 03은 실물에서 가장 잘 보인 높이와 거리이고, 06은 더 낮아 위에 블록이 쌓인 탑도
풀린다"""
LOOK_FROM = (-150.0, -115.0)
"""카메라가 서는 쪽 [°] (베이스 좌표, 탑에서 본 것): 로봇 쪽이라 팔을 덜 뻗는다"""
LAYERS = range(2, 14)
TOPS = range(14, 18)
SIGN = {1: "+", -1: "-"}
INDEX = {-1: "-1", 0: "0", 1: "+1"}


@dataclass(frozen=True)
class Spot:
    x: float
    y: float
    base: float

    def tower(self, yaw_deg: float) -> jg.Tower:
        return jg.Tower(self.x, self.y, yaw_deg * DEG, base=self.base, pedestal=PEDESTAL)


def elbow(h: uc.Hori, q: np.ndarray) -> float:
    """팔꿈치가 버티는 토크의 크기 [N·m]."""
    return abs(float(holding_torques(h.robot, q, h.masses)[2]))


def ranked(
    h: uc.Hori,
    paths: Sequence[Sequence[np.ndarray]],
    side: float,
    seen: Callable[[np.ndarray], bool] = lambda q: True,
) -> list[dict]:
    """줄들을 후보로: 보이고, 떨지 않고, 짐이 가벼운 것부터."""
    rows = []
    for path in paths:
        t3 = min(elbow(h, q) for q in path)
        load = jg.path_load(h, path)
        rows.append(
            {
                "side": side,
                "q_deg": [round(math.degrees(float(v)), 2) for v in path[0]],
                "elbow": round(t3, 2),
                "load": round(load, 2),
                "seen": bool(seen(path[0])),
            }
        )
    return sorted(rows, key=rank)


def rank(row: dict) -> tuple:
    return not row["seen"], row["elbow"] < QUIET, row["load"] + abs(row["side"]) * 0.01


def tower_side(h: uc.Hori, grip: np.ndarray, inward: np.ndarray) -> Callable[[np.ndarray], bool]:
    """카메라가 무는 점보다 탑 쪽(inward)에 있는가."""

    def seen(q: np.ndarray) -> bool:
        lens, _ = jg.camera_pose(h, q)
        return float((lens / MM - grip) @ inward) > 0.0

    return seen


def work(args: tuple[Spot, str, int, float]) -> list[tuple[str, int, int, int, list[dict]]]:
    """일 하나: (꼴, 층, 자리, eta, 후보들). 일하는 쪽을 앞(+x)에 둔 탑에서 셈한다."""
    spot, what, k, side = args
    t = spot.tower(side if k % 2 else side - 90.0)
    sc = jg.Scenes(t)
    out: list[tuple[str, int, int, int, list[dict]]] = []
    if what == "push":
        h = jg.arm(jp.HOLD_OPEN, jp.TOOL_G)
        full = sc.get(h, ("full",), lambda: jg.tower_prims(t))
        d = t.axis(k)
        for i in (-1, 0, 1):
            face = t.block(k, i) - d * jg.BLOCK_L / 2
            paths: list[list[np.ndarray]] = []
            for up in (1, -1):
                steps = [
                    (full, jg.flange_pose(face + d * s, up * jg.UP, d, (0.0, jp.TIP_H, 0.0)))
                    for s in PUSH_STEPS
                ]
                paths += jg.chains(h, steps)
            near = [p for p in paths if all(abs(math.degrees(float(q[5]))) <= 25.0 for q in p)]
            out.append((what, k, i, 0, ranked(h, near, side)))
        return out
    h = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    for i in (-1, 0, 1):
        for eta in (1, -1):
            if what == "grab":
                near = sc.get(
                    h,
                    ("stub", k, i),
                    lambda i=i: jg.tower_prims(t, jg.LAYERS, stub=(k, i, -jg.PUSH_DEPTH)),
                )
                gone = sc.get(
                    h, ("slot", k, i), lambda i=i: jg.tower_prims(t, jg.LAYERS, slot=(k, i))
                )
                a, b, c = jg.side_grab_poses(t, k, i, -1, eta)
                paths = jg.chains(h, [(near, a), (near, b), (gone, c)])
                grip = t.block(k, i) - t.axis(k) * (jg.BLOCK_L / 2 + jg.GRIP_FROM_FACE)
                rows = ranked(h, paths, side, tower_side(h, grip, t.axis(k)))
            else:
                full = sc.get(h, ("full", k - 1), lambda: jg.tower_prims(t, k - 1))
                paths = jg.chains(h, [(full, T) for T in jg.top_place_poses(t, k - 1, i, -1, eta)])
                rows = ranked(h, paths, side)
            out.append((what, k, i, eta, rows))
    return out


def view(args: tuple[Spot, str, list[float], tuple[float, float, float], int]) -> list[dict]:
    """책상 위 탑을 보던 자세를, 돌림판 위 탑에 견주어 같은 자리에서 보는 후보들."""
    spot, _, q_old, (x, y, yaw), turn = args
    h = jg.arm(jg.OPEN_SIDE, 0.0)
    t = spot.tower(float(turn))
    old = frame_poses(h.robot, np.radians(q_old))[-1]
    here = np.eye(4)
    here[:3, :3], here[:3, 3] = rotation(Z, yaw * DEG), np.array([x, y, 0.0]) * MM
    there = np.eye(4)
    there[:3, :3] = rotation(Z, turn * DEG)
    there[:3, 3] = np.array([spot.x, spot.y, spot.base]) * MM
    T = there @ np.linalg.inv(here) @ old
    scene = jg.Scenes(t).get(h, ("full",), lambda: jg.tower_prims(t))
    rows = ranked(h, [[q] for q in jg.free(h, scene, T)], 0.0)
    for row in rows:
        lens, _ = jg.camera_pose(h, np.radians(row["q_deg"]))
        out = lens[:2] / MM - (spot.x, spot.y)
        row |= {"turn": turn, "from": round(math.degrees(math.atan2(out[1], out[0])), 1)}
    return rows


def names_of(what: str, k: int, i: int, eta: int) -> list[tuple[str, int]]:
    """일하는 쪽을 앞에 둔 자리 (층, 자리)가 판의 각마다 가리키는 이름들과 그 각 [°]."""
    base = 0 if k % 2 else -90
    if what == "push":
        return [
            (f"{k:02d}/{INDEX[s * i]}/{SIGN[s]}", base + (0 if s > 0 else 180)) for s in (1, -1)
        ]
    found = []
    for s in (1, -1):
        turn = base + (0 if s < 0 else 180)
        kind = "잡기" if what == "grab" else "놓기"
        last = f"옆{SIGN[eta]}" if what == "grab" else SIGN[eta]
        found.append((f"jenga/{kind}/{k:02d}/{INDEX[-s * i]}/{SIGN[s]}/{last}", turn))
    return found


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument("table", type=Path)
    ap.add_argument("--at", type=float, nargs=2, default=(200.0, 192.0))
    ap.add_argument("--base", type=float, default=42.4)
    args = ap.parse_args()
    spot = Spot(*args.at, args.base)
    old = json.loads(args.table.read_text(encoding="utf-8"))
    place = re.match(r"\s*([-0-9.]+)\s+([-0-9.]+)\s+([-0-9.]+)", old["made"]["tower"])
    assert place is not None
    at = tuple(float(v) for v in place.groups())
    jobs = [
        (spot, what, k, side)
        for what, ks in (("push", LAYERS), ("grab", LAYERS), ("place", TOPS))
        for k in ks
        for side in SIDES
    ]
    looks = {n: q for n, q in old["poses_deg"].items() if n.startswith("jenga/보기/")}
    looks.pop("jenga/보기/집는자리", None)
    spins = [(spot, n, q, at, turn) for n, q in looks.items() for turn in range(0, 360, VIEW_STEP)]
    poses: dict[str, list[dict]] = {}
    tool: dict[str, list[dict]] = {}
    with ProcessPoolExecutor() as pool:
        for rows in pool.map(work, jobs, chunksize=2):
            for what, k, i, eta, found in rows:
                for name, turn in names_of(what, k, i, eta):
                    into = tool if what == "push" else poses
                    into.setdefault(name, []).extend(
                        {**row, "turn": round((turn + row["side"]) % 360.0, 1)} for row in found
                    )
        seen: dict[str, list[dict]] = {}
        for (_, name, *_), rows in zip(spins, pool.map(view, spins, chunksize=4), strict=True):
            seen.setdefault(name, []).extend(rows)
    for name in seen:
        if "/위/" in name:
            poses[name] = seen[name]
    for number, (like, face) in TOUR.items():
        rows = seen[f"jenga/보기/둘레/{like}"]
        near = [r for r in rows if LOOK_FROM[0] <= r["from"] <= LOOK_FROM[1]]
        poses[f"jenga/보기/둘레/{number}"] = [
            {**row, "turn": round((row["from"] - face) % 360.0, 1)}
            for row in sorted(near, key=rank)[:1]
        ]
    for table in (poses, tool):
        for name, rows in list(table.items()):
            table[name] = [
                {k: row[k] for k in ("turn", "q_deg", "elbow", "load", "seen")}
                for row in sorted(rows, key=rank)[:KEEP]
            ]
            if not rows:
                del table[name]
    commit = subprocess.run(
        ["git", "describe", "--always", "--dirty"], capture_output=True, text=True, check=False
    ).stdout.strip()
    made = {
        "commit": commit,
        "tower": f"{spot.x:g} {spot.y:g} 0",
        "base_mm": spot.base,
        "views_from": old["made"]["tower"],
    }
    lines = [f' "made": {json.dumps(made, ensure_ascii=False)}']
    for key, table in (("tool", tool), ("poses", poses)):
        rows = [
            f"  {json.dumps(n, ensure_ascii=False)}: {json.dumps(r)}"
            for n, r in sorted(table.items())
        ]
        lines.append(f' "{key}": {{\n' + ",\n".join(rows) + "\n }")
    args.out.write_text("{\n" + ",\n".join(lines) + "\n}\n", encoding="utf-8")
    print(f"밀기 {len(tool)}, 물기·놓기·보기 {len(poses)}")


if __name__ == "__main__":
    main()
