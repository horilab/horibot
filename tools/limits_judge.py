"""이동 확인 판의 판정 (docs/decisions/0032-run-loop.md의 8): 같은 순서(data/scripts/tuning/limits.toml)를 지금 설정으로
돈 실행 기록(바탕)과 고른 한계(--trial)로 돈 실행 기록(시험)으로 기준 다섯을 본다.

    uv run tools/limits_judge.py <바탕 실행 기록 폴더> <시험 실행 기록 폴더> [--robot data/robot.toml] [--json <파일>]

1. 시험: 0.3초 넘게 이어진 목표와의 차가 모든 관절에서 4° 안 (12-07: 0.26 ~ 1.23°).
2. 시험: 2초 넘게 이어진 부하가 그 관절 토크 한도(관절의 torque_limit_percent, 없으면 run_loop의 torque_cap_percent)의
   80 % 안.
3. 넘침(run_metrics의 넘침): 관절마다 가장 큰 넘침이 바탕보다 1칸 넘게 늘지 않는다. 처음 기준(2칸 안)은 지금 설정의
   실물 기록(12-05 J2 22칸)과 시뮬레이션(J2 9칸)도 넘어 새 한계를 가르지 못해, 같은 움직임의 바탕과 견준다
   (사용자, 2026-12-08).
4. J1이 멈춘 뒤 1초 안에 오간 몫이 바탕보다 늘지 않는다. 처음 기준(12-07의 14 %, 86번 가운데 12번보다 작다)은 순서의
   J1 멈춤이 6번뿐이라 한 번만 오가도 17 %가 되어 바탕(1/6)도 넘었다. 그래서 같은 움직임의 바탕과 견준다 (사용자,
   2026-12-08). 12-07의 몫은 같이 적는다.
5. 길에서 벗어난 양 (mm): 적기만 한다. 기준은 이 값으로 길 찾기의 계획 여유와 같이 정한다.

움직임 지표는 motion_metrics.py, 넘침과 멈춘 뒤 오감은 run_metrics.py의 셈을 그대로 쓴다.
"""

from __future__ import annotations

import argparse
import json
import sys
import tomllib
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).parent))
import motion_metrics
import run_metrics

ROOT = Path(__file__).resolve().parents[1]
JOINTS = [f"j{n}" for n in range(1, 7)]
LASTING_ERROR_MAX_DEG = 4.0
LOAD_SHARE = 0.8
OVERSHOOT_MORE_STEPS = 1.0


def torque_limits(robot_toml: Path) -> dict[str, float]:
    robot = tomllib.loads(robot_toml.read_text(encoding="utf-8"))
    cap = float(robot["run_loop"]["torque_cap_percent"])
    joints = robot.get("joints", {})
    return {name: float(joints.get(name, {}).get("torque_limit_percent", cap)) for name in JOINTS}


def measure(folder: Path) -> dict[str, Any]:
    motion = motion_metrics.analyze(motion_metrics.load_log(folder), {})
    record = run_metrics.load_record(folder)
    metrics = run_metrics.analyze(record)
    overshoot = {
        name: max((value for _, value in metrics[name].overshoots), default=0.0)
        for name in JOINTS
        if name in metrics
    }
    turns = metrics["j1"].stop_turns if "j1" in metrics else []
    return {
        "folder": str(folder),
        "lasting_error_deg": motion["lasting_error_deg"],
        "lasting_load_percent": motion["lasting_load_percent"],
        "deviation_mm": motion["deviation_mm"],
        "overshoot_max_steps": overshoot,
        "j1_stops": len(turns),
        "j1_turned": sum(1 for _, count in turns if count > 0),
    }


def judge(
    base: dict[str, Any], trial: dict[str, Any], limits: dict[str, float]
) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    errors = trial["lasting_error_deg"]
    out.append(
        {
            "criterion": "1. 이어진 차 4° 안",
            "passed": all(v < LASTING_ERROR_MAX_DEG for v in errors.values()),
            "detail": f"시험 {errors}, 바탕 {base['lasting_error_deg']}",
        }
    )
    loads = trial["lasting_load_percent"]
    bounds = {f"J{n}": round(limits[f"j{n}"] * LOAD_SHARE, 1) for n in range(1, 7)}
    out.append(
        {
            "criterion": "2. 이어진 부하가 토크 한도의 80 % 안",
            "passed": all(loads[j] < bounds[j] for j in loads),
            "detail": f"시험 {loads}, 한계 {bounds}, 바탕 {base['lasting_load_percent']}",
        }
    )
    more = {
        name: trial["overshoot_max_steps"].get(name, 0.0)
        - base["overshoot_max_steps"].get(name, 0.0)
        for name in JOINTS
    }
    out.append(
        {
            "criterion": "3. 넘침이 바탕보다 1칸 넘게 늘지 않는다",
            "passed": all(v <= OVERSHOOT_MORE_STEPS for v in more.values()),
            "detail": f"시험 {trial['overshoot_max_steps']}, 바탕 {base['overshoot_max_steps']} (칸)",
        }
    )
    stops, turned = trial["j1_stops"], trial["j1_turned"]
    share = turned / stops if stops else 0.0
    base_share = base["j1_turned"] / base["j1_stops"] if base["j1_stops"] else 0.0
    out.append(
        {
            "criterion": "4. J1이 멈춘 뒤 1초 안에 오간 몫이 바탕보다 늘지 않는다",
            "passed": share <= base_share,
            "detail": f"시험 {turned}/{stops} ({share:.0%}), 바탕 {base['j1_turned']}/{base['j1_stops']} "
            f"({base_share:.0%}), 12-07 12/86 (14%)",
        }
    )
    out.append(
        {
            "criterion": "5. 길에서 벗어난 양 (적기만)",
            "passed": None,
            "detail": f"시험 {trial['deviation_mm']} mm, 바탕 {base['deviation_mm']} mm",
        }
    )
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="이동 확인 판의 판정 (0032의 8)")
    parser.add_argument("base", type=Path, help="지금 설정으로 돈 실행 기록 폴더")
    parser.add_argument("trial", type=Path, help="고른 한계로 돈 실행 기록 폴더")
    parser.add_argument("--robot", type=Path, default=ROOT / "data" / "robot.toml")
    parser.add_argument("--json", type=Path, default=None)
    args = parser.parse_args(argv)
    base, trial = measure(args.base), measure(args.trial)
    results = judge(base, trial, torque_limits(args.robot))
    for r in results:
        mark = {True: "지남", False: "못 지남", None: "적음"}[r["passed"]]
        print(f"{mark}: {r['criterion']} — {r['detail']}")
    passed = all(r["passed"] is not False for r in results)
    print(
        "다 지났다: 고른 값을 실물 설정에 넣는다"
        if passed
        else "못 지난 것이 있다: 0032의 8의 '모자라면' 차례"
    )
    if args.json is not None:
        args.json.write_text(
            json.dumps(
                {"base": base, "trial": trial, "results": results}, ensure_ascii=False, indent=1
            )
            + "\n",
            encoding="utf-8",
            newline="\n",
        )
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
