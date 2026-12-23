"""돌림판 위 탑의 자세 표 (jenga 갈래 006·007, 2026-12-24).

탑을 돌림판에 얹으면 로봇은 늘 한쪽(벽 쪽)에서 일한다: 밀 때는 벽 쪽에서 사람 쪽으로 밀고, 나온 끝을 벽 쪽으로 돌려 물고, 그 자리에서 위에
놓는다. 팔꿈치(J3)에 무게가 실리는 자세라 서서 떨지 않는다 (12-23: 무게가 0.10 N·m 안이면 떤다).

이름마다 후보를 좋은 차례로 낸다. 후보 하나는 판의 각 turn [°]과 그때의 관절 각이다. turn은 설계 탑(판의 각 0°에서 홀수 층이 베이스 +x)을
위에서 보아 반시계로 돌린 양이다. 이름의 꼴은 jenga `jenga_skills.names`이고, 도구로 미는 자세는 "12/0/+"처럼 따로 둔다.

- 미는 자세: 도구 끝이 끝면 앞 30 mm, J6은 ±25° 안(카메라가 도구 옆면의 표식을 본다).
- 무는 자세, 놓는 자세: `export_poses`와 같은 출발 자세. 둘 다 카메라가 탑 쪽에 있는 것만 적는다: 그래야 물 블록의 옆면과 끌려오는 위층이
  보인다. 문 채로 손을 뒤집을 수 없어, 하나라도 반대쪽이 섞이면 안 보이는 자세로 물게 된다.
- 놓는 자세는 놓기 전에 탑 옆으로 물러나 재는 자리에서 이어 갈 수 있고 놓은 뒤 물러날 수 있는 것만 적는다: 도구가 로봇 쪽에서 들어가는 것
  (eta +1)은 물러나면 팔이 접혀, 일하는 쪽이 24° 넘게 돌아 있어야 된다. 두 쪽이 다 있어야 한쪽에 블록 끝이 나와 있어도 다른 쪽에서 놓는다.
- 보는 자세: 팔은 두 자세(TOUR)로만 서고 판이 돈다. 책상 위 탑의 표에서 탑에 견준 카메라의 높이와 거리를 그대로 쓴다.

판은 책상의 여러 자리에 놓일 수 있어 자리(--at)마다 셈해 다 적는다: 쓰는 쪽이 지금 판에 가까운 자리의 것부터 해 본다.

    uv run python -m horibot_design.studies.jenga_table <낼 파일> <책상 위 탑의 자세 표> --at 200 192 --at 168 192 --base 42.4
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
from collections.abc import Callable, Iterable, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from horibot_design.pages import jenga_tools_page as jp
from horibot_design.parts import gripper as gp
from horibot_design.robot import rotation
from horibot_design.statics import frame_poses, holding_torques
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.packaging import DEG, MM, Z

PEDESTAL = 65.0
"""돌림판 받침의 반폭 [mm] (지름 140을 네모로 본 것)"""
PUSH_STEPS = (-30.0, -10.0, 0.0, 15.0, 30.0, 38.0)
"""도구 끝이 서는 자리: 끝면에서 들어간 깊이 [mm]"""
SIDES = (0.0, -8.0, 8.0, -16.0, 16.0)
"""일하는 쪽 [°]: 미는 방향이 베이스 +x에서 +y로 돈 각"""
PLACE_SIDES = (*SIDES, -24.0, 24.0, -32.0, 32.0, -40.0, 40.0)
"""놓을 때의 일하는 쪽"""
QUIET = 0.17
"""팔꿈치에 이만큼 [N·m]은 실려야 떨지 않는다"""
KEEP = 3
"""이름마다 남기는 후보 수"""
PEEK_MM = (70.0, 15.0)
"""놓기 전에 탑을 재러 서는 곳: 탑 옆으로 이만큼에 블록의 자리를 더한 만큼 물러나고, 뜬 곳보다 이만큼 낮다 (jenga `tower_place.PEEKS_MM`)"""
BACK_MM = (50.0, 22.0)
"""놓은 뒤 도구 축으로 물러나는 양: 앞의 것이 막히면 뒤의 것 (jenga `params.top.retreat`, `RETREAT_CLEAR`)"""
TURN_DEG = 10.0
"""실제로는 손등을 탑 바깥으로 이만큼 돌려 문다 (jenga `tower_place.TURN_DEG`): 손목이 로봇 쪽으로 3 cm쯤 더 온다"""
HELD_MM = (15.0, 21.0)
"""탑 면에서 무는 가운데까지: 랙 집이 맨 위층 위를 지날 수 있는 가장 가까운 자리와 설계한 자리"""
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
STANDS = {
    "jenga/보기/둘레/03": (-54.0, -37.0, 66.0, 222.0, 49.0, 30.0),
    "jenga/보기/둘레/06": (-137.0, -40.0, 35.0, 285.0, 113.0, -25.0),
    "jenga/보기/위/13": (-87.0, -27.0, 14.0, 276.0, 66.0, 20.0),
    "jenga/보기/위/14": (-86.0, -23.0, 15.0, 276.0, 64.0, 5.0),
}
"""보기마다 먼저 쓸 팔 꼴 [°]. 로봇 모듈에 물어 골랐다 (12-24): 대기에서 곧은 길로 가지고, 선 채로 판이 돌아도 팔이 탑에서 55 mm 넘게 떨어져
있다. 짐만 보고 고른 꼴은 팔이 접혀 제 몸 여유(5 mm)에 걸려, 갈 때마다 돌아가는 길을 찾느라 5 ~ 8초가 들었다"""
STAND_DEG = 20.0
"""그 꼴에서 어느 관절이든 이만큼 안이면 같은 꼴이다"""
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


def ranked(h: uc.Hori, paths: Iterable[Sequence[np.ndarray]], side: float) -> list[dict]:
    """줄들을 후보로: 떨지 않고, 짐이 가벼운 것부터."""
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
            }
        )
    return sorted(rows, key=rank)


def rank(row: dict) -> tuple:
    return row["elbow"] < QUIET, row["load"] + abs(row["side"]) * 0.01


def like(row: dict, name: str) -> tuple:
    """보기의 차례: 골라 둔 팔 꼴(STANDS)이 먼저다."""
    want = STANDS.get(name)
    far = (
        want is None or max(abs(a - b) for a, b in zip(row["q_deg"], want, strict=True)) > STAND_DEG
    )
    return (row["elbow"] < QUIET or far, *rank(row))


def tower_side(
    h: uc.Hori, grip: np.ndarray, inward: np.ndarray
) -> Callable[[Sequence[np.ndarray]], bool]:
    """그 줄로 서면 카메라가 무는 점보다 탑 쪽(inward)에 있는가."""

    def seen(path: Sequence[np.ndarray]) -> bool:
        lens, _ = jg.camera_pose(h, path[0])
        return float((lens / MM - grip) @ inward) > 0.0

    return seen


def follows(h: uc.Hori, scene: pk.Scene, q: np.ndarray, steps: Sequence[np.ndarray]) -> bool:
    """q에 선 팔이 steps의 플랜지 자세들을 차례로, 관절이 크게 뛰지 않고 지나갈 수 있는가."""
    for T in steps:
        found = jg.free(h, scene, T)
        if not found:
            return False
        near = min(found, key=lambda s: float(np.abs(s - q).max()))
        if np.abs(near - q).max() > jg.MAX_JUMP:
            return False
        q = near
    return True


def laid_whole(
    h: uc.Hori, scene: pk.Scene, t: jg.Tower, k: int, i: int, eta: int
) -> Callable[[Sequence[np.ndarray]], bool]:
    """놓는 줄의 앞뒤가 이어지는가: 실제로 무는 만큼 손을 돌리고 블록을 깊이 놓을 때도, 탑 옆으로 물러나 재는 자리에서 뜬 곳, 놓는 곳을 지나
    물러날 때까지. 문 끝은 −쪽 탑 면 밖이다 (`work`)."""
    axis = -eta * t.across(k)
    tool = rotation(Z, eta * TURN_DEG * DEG) @ axis
    side = t.block(k, i)
    away = PEEK_MM[0] + float((side - t.block(k, 0)) @ axis)

    def at(held: float, back: np.ndarray, up: float) -> np.ndarray:
        grip = side - t.axis(k) * (t.half + held) + tool * jg.REACH_PAST - back
        tip = (0.0, gp.H_TIP, 0.0)
        return jg.flange_pose(grip + np.array([0.0, 0.0, up]), jg.UP, tool, tip)

    def whole(path: Sequence[np.ndarray]) -> bool:
        for held in HELD_MM:
            peek = [
                at(held, axis * away * s, jg.LIFT - PEEK_MM[1] * s)
                for s in (0.0, 0.25, 0.5, 0.75, 1.0)
            ]
            if not follows(h, scene, path[0], peek):
                return False
            down = at(held, axis * 0.0, 0.0)
            backs = ([at(held, tool * mm * s, 0.0) for s in (0.5, 1.0)] for mm in BACK_MM)
            if not any(follows(h, scene, path[-1], [down, *back]) for back in backs):
                return False
        return True

    return whole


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
                rows = ranked(h, filter(tower_side(h, grip, t.axis(k)), paths), side)
            else:
                full = sc.get(h, ("full", k - 1), lambda: jg.tower_prims(t, k - 1))
                up, down = jg.top_place_poses(t, k - 1, i, -1, eta)
                paths = jg.chains(h, [(full, up), (full, down)])
                out_mm = jg.BLOCK_L / 2 + jg.OVERHANG - jg.GRIP_FROM_END
                grip = t.block(k, i) - t.axis(k) * out_mm
                seen = filter(tower_side(h, grip, t.axis(k)), paths)
                rows = ranked(h, filter(laid_whole(h, full, t, k, i, eta), seen), side)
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
    ap.add_argument("--at", type=float, nargs=2, action="append", required=True)
    ap.add_argument("--base", type=float, default=42.4)
    args = ap.parse_args()
    spots = [Spot(x, y, args.base) for x, y in args.at]
    old = json.loads(args.table.read_text(encoding="utf-8"))
    place = re.match(r"\s*([-0-9.]+)\s+([-0-9.]+)\s+([-0-9.]+)", old["made"]["tower"])
    assert place is not None
    at = tuple(float(v) for v in place.groups())
    jobs = [
        (spot, what, k, side)
        for spot in spots
        for what, ks in (("push", LAYERS), ("grab", LAYERS), ("place", TOPS))
        for k in ks
        for side in (PLACE_SIDES if what == "place" else SIDES)
    ]
    looks = {n: q for n, q in old["poses_deg"].items() if n.startswith("jenga/보기/")}
    looks.pop("jenga/보기/집는자리", None)
    spins = [
        (spot, n, q, at, turn)
        for spot in spots
        for n, q in looks.items()
        for turn in range(0, 360, VIEW_STEP)
    ]
    poses: dict[str, list[dict]] = {}
    tool: dict[str, list[dict]] = {}

    def keep(into: dict[str, list[dict]], name: str, spot: Spot, rows: list[dict]) -> None:
        """그 자리의 좋은 것 몇 개를 적는다."""
        kept = [
            {
                "at": [spot.x, spot.y],
                **{k: row[k] for k in ("turn", "q_deg", "elbow", "load")},
            }
            for row in rows[:KEEP]
        ]
        if kept:
            into.setdefault(name, []).extend(kept)

    with ProcessPoolExecutor() as pool:
        all_rows: dict[tuple[str, str, Spot], list[dict]] = {}
        for (spot, *_), found_rows in zip(jobs, pool.map(work, jobs, chunksize=2), strict=True):
            for what, k, i, eta, found in found_rows:
                for name, turn in names_of(what, k, i, eta):
                    all_rows.setdefault((what, name, spot), []).extend(
                        {**row, "turn": round((turn + row["side"]) % 360.0, 1)} for row in found
                    )
        for (what, name, spot), rows in all_rows.items():
            keep(tool if what == "push" else poses, name, spot, sorted(rows, key=rank))
        seen: dict[tuple[str, Spot], list[dict]] = {}
        for (spot, name, *_), rows in zip(spins, pool.map(view, spins, chunksize=4), strict=True):
            seen.setdefault((name, spot), []).extend(rows)
    for (name, spot), rows in seen.items():
        if "/위/" in name:
            keep(poses, name, spot, sorted(rows, key=lambda r, n=name: like(r, n)))
    for number, (of, face) in TOUR.items():
        name = f"jenga/보기/둘레/{of}"
        for spot in spots:
            good = [
                row
                for row in sorted(seen[(name, spot)], key=lambda r, n=name: like(r, n))
                if not like(row, name)[0] or LOOK_FROM[0] <= row["from"] <= LOOK_FROM[1]
            ]
            turned = [{**r, "turn": round((r["from"] - face) % 360.0, 1)} for r in good]
            keep(poses, f"jenga/보기/둘레/{number}", spot, turned)
    commit = subprocess.run(
        ["git", "describe", "--always", "--dirty"], capture_output=True, text=True, check=False
    ).stdout.strip()
    made = {
        "commit": commit,
        "tower": f"{spots[0].x:g} {spots[0].y:g} 0",
        "base_mm": args.base,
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
