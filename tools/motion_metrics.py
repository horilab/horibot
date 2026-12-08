"""판 하나의 이동 전부에서 느림, 끌려감, 섰다 뛰기, 넘침, 이어진 차와 부하, 길에서 벗어난 양을 낸다
(docs/decisions/0032-run-loop.md의 이동 한계와 확인 판).

    uv run tools/motion_metrics.py <서비스 기록 폴더나 MCAP 파일, 또는 실행 기록 폴더> [--limits <JSON>] [--json <파일>]

컨트롤러 서비스 기록(0047의 6)의 관절 값(목표 `target`, 읽은 위치 `position`, 부하 `load`, 100 Hz)과 이동 구간
(`/segments`의 `move`. 빠르기 몫이 있으면 관절 이동, 없으면 직선 이동)을 읽는다. 순서 파일을 실행 명령으로 돌린
기록(records/run/<기록>/의 samples.csv, 이동 확인 판)도 읽는다: 이동 구간은 단계 이름(`<번호>-move`, `-line`)이 이어진
박자다. run_metrics.py가 관절 하나만
움직인 이동의 떨림과 처짐을 보는 것과 달리, 여러 관절이 같이 가는 이동을 모두 본다. numpy를 써서 PC의 uv
환경에서 돈다. 한 칸은 서보 값 1(0.088°)이다.

- 이동 시간: 관절 이동과 직선 이동의 수와 시간 합, 관절 이동마다 가장 멀리 간 관절. `--limits`에 이름마다 관절
  여섯의 [속도 °/s, 가속 °/s², 저크 °/s³]를 주면, 같은 관절 이동들을 그 한계의 100 %로 다시 간다고 셈한 시간
  합과 시간을 정한 관절을 낸다. 셈은 멈춘 채 시작해 멈춘 채 끝나는 저크 제한 이동이고, 가장 오래 걸리는 관절이
  정한다 (12-07 판에서 쓴 몫 50 %로 셈하면 실제와 0.6 % 다르다).
- 끌려간 시간: J1 ~ J3마다, 목표의 가장 큰 속도가 0.5 ~ 5°/s인 관절 이동의 시간 합. 큰 관절이 섰다 뛰는 빠르기에
  머문 시간이다.
- 섰다 뛰기와 흔들림: 이동마다 관절마다, 목표 속도(0.1초 동안 간 양)가 그 이동에서 가장 큰 속도의 80 % 넘는
  구간에서 (읽은 위치 − 한 박자 앞 목표)의 곧은 맞춤을 뺀 나머지의 표준편차와 흔들림(1.2 ~ 12 Hz에서 가장 큰
  성분의 크기와 주파수), 섰다 뛰기(읽은 위치가 6박자 넘게 그대로인 채 목표가 3칸 넘게 간 것)의 초당 번수.
  종류(관절·직선)와 빠르기 띠(0 ~ 2, 2 ~ 5, 5 ~ 10, 10°/s 넘게)마다 모은다.
- 멈춘 뒤 1.5초: 이동에서 20칸 넘게 간 관절이 이동의 끝 목표나 가라앉은 자리를 움직이던 쪽으로 넘은 양.
- 이어진 차와 부하: 관절마다 0.3초 넘게 이어진 |읽은 위치 − 한 박자 앞 목표|의 가장 큰 값과 2초 넘게 이어진
  부하(%)의 가장 큰 값. 0032의 확인 판 기준 1·2다.
- 길에서 벗어난 양: 목표가 어느 관절이든 20° 넘게 간 관절 이동마다, 읽은 자세에서 목표가 지나간 길(앞 0.6초 ~ 뒤
  0.1초)까지 가장 가까운 거리의 가장 큰 값. 거리는 관절마다 벗어난 각에 관절 축에서 손끝까지의 거리 어림(`REACH_MM`,
  가정)을 곱해 더한 것이라 팔의 실제 점이 벗어난 양의 위쪽 한계다.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
import tomllib
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from run_metrics import STEP_DEG, mcap_files, read_service_files, segments

TICK_S = 0.01  # 서비스 기록의 박자
SPEED_TICKS = 10  # 목표 속도를 재는 폭 (박자)
DRAG_DEG_S = (0.5, 5.0)  # 끌려간 이동: 목표의 가장 큰 속도가 이 사이
STEADY_SHARE = 0.8  # 고르게 가는 구간: 그 이동에서 가장 큰 목표 속도의 이 몫 넘게
STEADY_MIN_TICKS = 50
STALL_TICKS = 6  # 섰다 뛰기: 읽은 위치가 이만큼(박자) 넘게 그대로이고
STALL_STEPS = 3  # 그동안 목표가 이만큼(칸) 넘게 갔다
SHAKE_HZ = (1.2, 12.0)
BANDS = ((0.0, 2.0), (2.0, 5.0), (5.0, 10.0), (10.0, math.inf))  # 빠르기 띠 [°/s]
AFTER_S = 1.5  # 멈춘 뒤 보는 시간
AFTER_MIN_STEPS = 20  # 멈춘 뒤: 이동에서 이만큼(칸) 넘게 간 관절만
LASTING_ERROR_S = 0.3  # 이어진 차 (0032의 따라가기 오차와 같은 시간)
LASTING_LOAD_S = 2.0  # 이어진 부하 (0032의 부하 지킴이와 같은 시간)
DEVIATION_MIN_DEG = 20.0  # 길에서 벗어난 양: 어느 관절이든 이만큼 넘게 간 관절 이동만
DEVIATION_BACK_S, DEVIATION_AHEAD_S = 0.6, 0.1  # 목표가 지나간 길을 찾는 폭
REACH_MM = np.array([400.0, 450.0, 300.0, 200.0, 130.0, 50.0])  # 관절 축에서 손끝까지 (어림, 가정)


@dataclass
class Log:
    """토크가 켜진 동안의 관절 값 (박자마다)과 이동 구간."""

    t: np.ndarray  # [s]
    position: np.ndarray  # [칸] (박자, 관절 여섯)
    target: np.ndarray  # [칸]
    load: np.ndarray  # [%]
    moves: list[dict[str, Any]]


@dataclass
class Move:
    kind: str  # "joint" | "line"
    speed_percent: float | None
    seconds: float
    end: float  # 구간이 끝난 때 [s]
    first: int  # 관절 값의 첫 박자 번호
    last: int  # 끝 박자 번호 (넣지 않는다)
    travel_deg: np.ndarray  # 관절마다 목표가 간 각 (끝 − 처음)
    peak_deg_s: np.ndarray  # 관절마다 목표의 가장 큰 속도


def load_log(path: Path) -> Log:
    files = mcap_files(path)
    if not files:
        if (path / "samples.csv").is_file():
            return load_run_log(path)
        raise SystemExit(f"{path}에 서비스 기록(MCAP)도 실행 기록(samples.csv)도 없다")
    _, joints, spans = read_service_files(files)
    rows = sorted((j for j in joints if j.get("mode") is not None), key=lambda j: j["t"])
    return Log(
        t=np.array([j["t"] for j in rows], dtype=float),
        position=np.array([j["position"][:6] for j in rows], dtype=float),
        target=np.array([j["target"][:6] for j in rows], dtype=float),
        load=np.abs(np.array([j["load"][:6] for j in rows], dtype=float)) / 10,
        moves=sorted((s for s in spans if s.get("kind") == "move"), key=lambda s: s["start"]),
    )


def load_run_log(folder: Path) -> Log:
    """실행 명령의 기록 (records/run/<기록>/의 samples.csv와 meta.json, 확인 판처럼 순서 파일로 돈 것): 박자마다 관절
    값이고, 이동 구간은 단계 이름(`<번호>-move`, `<번호>-line`)이 이어진 박자다. 관절 이동의 빠르기 몫은 순서의 그
    단계에 있으면 그것, 없으면 순서 전체의 몫이다."""
    meta: dict[str, Any] = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    script = tomllib.loads(meta.get("script", ""))
    steps: list[dict[str, Any]] = list(script.get("steps", []))
    default_speed = float(script.get("speed_percent", 100.0))
    with (folder / "samples.csv").open(encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    column = {name: k for k, name in enumerate(header)}

    def joint_columns(suffix: str) -> np.ndarray:
        ks = [column[f"j{n}_{suffix}"] for n in range(1, 7)]
        return np.array([[float(row[k]) for k in ks] for row in rows], dtype=float)

    t = np.array([float(row[column["t_s"]]) for row in rows], dtype=float)
    labels = [row[column["step"]] for row in rows]
    moves: list[dict[str, Any]] = []
    for segment in segments(labels):
        if segment.number is None or segment.kind not in ("move", "line"):
            continue
        step = steps[segment.number - 1] if 0 < segment.number <= len(steps) else {}
        speed = step.get("speed_percent", default_speed) if segment.kind == "move" else None
        moves.append(
            {
                "kind": "move",
                "start": float(t[segment.start]),
                "end": float(t[segment.end - 1]),
                "speed_percent": None if speed is None else float(speed),
            }
        )
    return Log(
        t=t,
        position=joint_columns("position"),
        target=joint_columns("target"),
        load=np.abs(joint_columns("load")) / 10,
        moves=moves,
    )


def target_speed(t: np.ndarray, target: np.ndarray) -> np.ndarray:
    """박자마다 목표 속도 [°/s] (SPEED_TICKS 동안 간 양)."""
    n = SPEED_TICKS
    if len(t) <= n:
        return np.zeros((0, target.shape[1]))
    return np.abs(target[n:] - target[:-n]) * STEP_DEG / (t[n:] - t[:-n])[:, None]


def moves_of(log: Log, min_ticks: int = 20) -> list[Move]:
    out = []
    for span in log.moves:
        first = bisect.bisect_left(log.t, span["start"])
        last = bisect.bisect_right(log.t, span["end"])
        if last - first < min_ticks:
            continue
        g = log.target[first:last]
        speed = target_speed(log.t[first:last], g)
        out.append(
            Move(
                kind="joint" if span.get("speed_percent") is not None else "line",
                speed_percent=span.get("speed_percent"),
                seconds=span["end"] - span["start"],
                end=span["end"],
                first=first,
                last=last,
                travel_deg=(g[-1] - g[0]) * STEP_DEG,
                peak_deg_s=speed.max(axis=0) if len(speed) else np.zeros(6),
            )
        )
    return out


def scurve_s(distance: float, speed: float, accel: float, jerk: float) -> float:
    """멈춘 채 시작해 멈춘 채 끝나는 저크 제한 이동의 가장 짧은 시간 [s] (값은 같은 각 단위)."""
    if distance <= 0:
        return 0.0
    ramp = (
        accel / jerk + speed / accel
        if speed * jerk >= accel * accel
        else 2 * math.sqrt(speed / jerk)
    )
    if distance >= speed * ramp:
        return ramp + distance / speed
    top = (
        (-accel / jerk + math.sqrt(accel * accel / (jerk * jerk) + 4 * distance / accel))
        * accel
        / 2
    )
    if top >= accel * accel / jerk:
        return 2 * (accel / jerk + top / accel)
    return 4 * (distance / (2 * jerk)) ** (1 / 3)


def model_time(moves: list[Move], limits: list[list[float]]) -> tuple[float, Counter[str]]:
    """관절 이동들을 관절마다 한계(속도, 가속, 저크)의 100 %로 다시 간다고 셈한 시간 합과 시간을 정한 관절."""
    total, decided = 0.0, Counter[str]()
    for m in moves:
        times = [scurve_s(abs(float(m.travel_deg[k])), *limits[k]) for k in range(6)]
        total += max(times)
        decided[f"J{int(np.argmax(times)) + 1}"] += 1
    return total, decided


def drag_seconds(moves: list[Move]) -> list[float]:
    """J1 ~ J3마다 목표의 가장 큰 속도가 DRAG_DEG_S 사이인 관절 이동의 시간 합 [s]."""
    lo, hi = DRAG_DEG_S
    return [sum(m.seconds for m in moves if lo < m.peak_deg_s[k] < hi) for k in range(3)]


def stalls(position: np.ndarray, target: np.ndarray) -> int:
    """읽은 위치가 STALL_TICKS 넘게 그대로인 채 목표가 STALL_STEPS 넘게 간 번수."""
    count, run, start = 0, 0, target[0]
    for q in range(1, len(position)):
        if position[q] == position[q - 1]:
            run += 1
            continue
        if run >= STALL_TICKS and abs(target[q - 1] - start) > STALL_STEPS:
            count += 1
        run, start = 0, target[q]
    return count


def shake(residual: np.ndarray) -> tuple[float, float]:
    """흔들림: SHAKE_HZ 안에서 가장 큰 성분의 크기 [칸]과 주파수 [Hz]."""
    window = np.hanning(len(residual))
    spectrum = np.abs(np.fft.rfft(residual * window)) * 2 / window.sum()
    freq = np.fft.rfftfreq(len(residual), TICK_S)
    band = (freq >= SHAKE_HZ[0]) & (freq <= SHAKE_HZ[1])
    if not band.any():
        return 0.0, float("nan")
    k = int(np.argmax(spectrum[band]))
    return float(spectrum[band][k]), float(freq[band][k])


def steady_shake(
    log: Log, moves: list[Move]
) -> dict[tuple[str, int, tuple[float, float]], list[dict[str, float]]]:
    """(종류, 관절, 빠르기 띠)마다 고르게 가는 구간의 떨림."""
    out: dict[tuple[str, int, tuple[float, float]], list[dict[str, float]]] = defaultdict(list)
    for m in moves:
        if m.last - m.first < 60:
            continue
        for k in range(6):
            g = log.target[m.first : m.last, k]
            p = log.position[m.first : m.last, k]
            if abs(g[-1] - g[0]) < 6 and np.abs(np.diff(g)).sum() < 6:
                continue
            speed = np.abs(g[SPEED_TICKS:] - g[:-SPEED_TICKS]) * STEP_DEG / (SPEED_TICKS * TICK_S)
            peak = float(speed.max())
            if peak < 0.3:
                continue
            fast = np.where(speed > STEADY_SHARE * peak)[0]
            if len(fast) < STEADY_MIN_TICKS:
                continue
            a, b = fast[0] + 1, fast[-1] + 1
            error = p[a:b] - g[a - 1 : b - 1]
            if len(error) < STEADY_MIN_TICKS:
                continue
            x = np.arange(len(error))
            residual = error - np.polyval(np.polyfit(x, error, 1), x)
            amp, hz = shake(residual)
            band = next(b_ for b_ in BANDS if b_[0] <= peak < b_[1])
            out[(m.kind, k, band)].append(
                {
                    "std": float(residual.std()),
                    "shake": amp,
                    "hz": hz,
                    "stalls": stalls(p[a:b], g[a:b]),
                    "seconds": len(error) * TICK_S,
                }
            )
    return out


def overshoots(log: Log, moves: list[Move]) -> dict[int, list[float]]:
    """관절마다 멈춘 뒤 AFTER_S 동안 움직이던 쪽으로 넘은 양 [칸]. 목표가 다시 움직이면(다음 이동) 거기까지만 보고,
    그 앞이 1초가 안 되면 보지 않는다."""
    out: dict[int, list[float]] = defaultdict(list)
    for m in moves:
        after = bisect.bisect_right(log.t, m.end + AFTER_S)
        if after - m.last < 100 or log.t[after - 1] - log.t[m.last] > AFTER_S + 0.2:
            continue  # 멈춘 뒤가 이어지지 않는다 (끈 때)
        held = np.all(log.target[m.last : after] == log.target[m.last - 1], axis=1)
        if not held.all():
            after = m.last + int(np.argmin(held))
        if after - m.last < 100:
            continue  # 다음 이동이 바로 붙었다
        for k in range(6):
            g = log.target[m.first : m.last, k]
            if abs(g[-1] - g[0]) < AFTER_MIN_STEPS:
                continue
            sign = np.sign(g[-1] - g[0])
            rest = log.position[m.last : after, k]
            settled = float(np.median(rest[-30:]))
            edge = max(sign * settled, sign * g[-1])
            out[k].append(max(0.0, float((sign * rest - edge).max())))
    return out


def lasting(values: np.ndarray, ticks: int) -> float:
    """`ticks` 박자 넘게 이어진 값의 가장 큰 것 (창마다 가장 작은 값의 가장 큰 것)."""
    if len(values) < ticks:
        return 0.0
    return float(np.lib.stride_tricks.sliding_window_view(values, ticks).min(axis=1).max())


def lasting_values(log: Log) -> tuple[list[float], list[float]]:
    """관절마다 LASTING_ERROR_S 넘게 이어진 |위치 − 한 박자 앞 목표| [°]와 LASTING_LOAD_S 넘게 이어진 부하 [%].
    토크가 꺼졌던 틈(박자 사이 0.05초 넘게)은 잇지 않는다."""
    error = np.abs(log.position[1:] - log.target[:-1]) * STEP_DEG
    gaps = np.where(np.diff(log.t) > 0.05)[0]
    errors, loads = [0.0] * 6, [0.0] * 6
    for lo, hi in zip(np.r_[0, gaps + 1], np.r_[gaps + 1, len(log.t)], strict=True):
        for k in range(6):
            errors[k] = max(
                errors[k], lasting(error[lo : hi - 1, k], round(LASTING_ERROR_S / TICK_S))
            )
            loads[k] = max(loads[k], lasting(log.load[lo:hi, k], round(LASTING_LOAD_S / TICK_S)))
    return errors, loads


def deviation_mm(log: Log, moves: list[Move]) -> list[tuple[float, np.ndarray]]:
    """관절 이동마다 (길에서 옆으로 벗어난 양의 가장 큰 값 [mm], 그때 관절마다 벗어난 각 [°])."""
    back, ahead = round(DEVIATION_BACK_S / TICK_S), round(DEVIATION_AHEAD_S / TICK_S)
    out = []
    for m in moves:
        if (
            m.kind != "joint"
            or m.last - m.first < 100
            or np.abs(m.travel_deg).max() < DEVIATION_MIN_DEG
        ):
            continue
        g = np.radians(log.target[m.first : m.last] * STEP_DEG)
        p = np.radians(log.position[m.first : m.last] * STEP_DEG)
        worst, angles = 0.0, np.zeros(6)
        for n in range(0, len(p), 3):
            near = g[max(0, n - back) : min(len(g), n + ahead)]
            distance = (np.abs(near - p[n]) * REACH_MM).sum(axis=1)
            j = int(np.argmin(distance))
            if distance[j] > worst:
                worst, angles = float(distance[j]), np.degrees(np.abs(near[j] - p[n]))
        out.append((worst, angles))
    return out


def percentiles(values: list[float]) -> dict[str, float]:
    if not values:
        return {}
    a = np.array(values)
    return {
        "n": len(values),
        "p50": round(float(np.median(a)), 2),
        "p90": round(float(np.percentile(a, 90)), 2),
        "max": round(float(a.max()), 2),
    }


def analyze(log: Log, limits: dict[str, list[list[float]]]) -> dict[str, Any]:
    moves = moves_of(log)
    joint_moves = [m for m in moves if m.kind == "joint"]
    line_moves = [m for m in moves if m.kind == "line"]
    farthest = Counter(f"J{int(np.argmax(np.abs(m.travel_deg))) + 1}" for m in joint_moves)
    result: dict[str, Any] = {
        "joint_moves": {
            "n": len(joint_moves),
            "seconds": round(sum(m.seconds for m in joint_moves), 1),
        },
        "line_moves": {
            "n": len(line_moves),
            "seconds": round(sum(m.seconds for m in line_moves), 1),
        },
        "speed_percent": sorted(Counter(m.speed_percent for m in joint_moves).items()),
        "farthest_joint": dict(sorted(farthest.items())),
        "models": {},
    }
    for name, value in limits.items():
        seconds, decided = model_time(joint_moves, value)
        result["models"][name] = {
            "seconds": round(seconds, 1),
            "decided_by": dict(sorted(decided.items())),
        }
    result["drag_seconds"] = {
        f"J{k + 1}": round(s, 1) for k, s in enumerate(drag_seconds(joint_moves))
    }
    groups = steady_shake(log, moves)
    result["steady"] = [
        {
            "kind": kind,
            "joint": f"J{k + 1}",
            "band_deg_s": [band[0], None if math.isinf(band[1]) else band[1]],
            "parts": len(rows),
            "seconds": round(sum(r["seconds"] for r in rows), 1),
            "std_p50": round(float(np.median([r["std"] for r in rows])), 2),
            "shake_max": round(max(r["shake"] for r in rows), 2),
            "shake_hz": round(max(rows, key=lambda r: r["shake"])["hz"], 1),
            "stalls_per_s": round(
                sum(r["stalls"] for r in rows) / sum(r["seconds"] for r in rows), 2
            ),
        }
        for (kind, k, band), rows in sorted(groups.items())
    ]
    result["overshoot_steps"] = {
        f"J{k + 1}": percentiles(v) for k, v in sorted(overshoots(log, moves).items())
    }
    errors, loads = lasting_values(log)
    result["lasting_error_deg"] = {f"J{k + 1}": round(v, 2) for k, v in enumerate(errors)}
    result["lasting_load_percent"] = {f"J{k + 1}": round(v, 1) for k, v in enumerate(loads)}
    deviations = deviation_mm(log, moves)
    result["deviation_mm"] = percentiles([d for d, _ in deviations])
    if deviations:
        result["deviation_worst_deg"] = [
            round(float(a), 2) for a in max(deviations, key=lambda d: d[0])[1]
        ]
    return result


def report(result: dict[str, Any]) -> list[str]:
    jm, lm = result["joint_moves"], result["line_moves"]
    lines = [
        f"관절 이동 {jm['n']}개 {jm['seconds']} s (빠르기 몫 {result['speed_percent']}), 직선 이동 {lm['n']}개 {lm['seconds']} s",
        f"관절 이동에서 가장 멀리 간 관절: {result['farthest_joint']}",
    ]
    for name, model in result["models"].items():
        lines.append(
            f"한계 {name}의 100 %로 셈한 관절 이동 시간: {model['seconds']} s, 시간을 정한 관절 {model['decided_by']}"
        )
    lines.append(
        f"끌려간 시간 (목표의 가장 큰 속도 {DRAG_DEG_S[0]} ~ {DRAG_DEG_S[1]}°/s인 관절 이동): {result['drag_seconds']}"
    )
    lines.append(
        "고르게 가는 구간 (칸): 종류 관절 빠르기띠 | 구간 초 | 표준편차 중간 | 흔들림 최대 (Hz) | 섰다 뛰기/초"
    )
    for s in result["steady"]:
        band = f"{s['band_deg_s'][0]:g}~{'' if s['band_deg_s'][1] is None else format(s['band_deg_s'][1], 'g')}"
        lines.append(
            f"  {s['kind']:5} {s['joint']} {band:>6} | {s['parts']:3d} {s['seconds']:6.1f} | {s['std_p50']:4.2f} | "
            f"{s['shake_max']:4.2f} ({s['shake_hz']}) | {s['stalls_per_s']:4.2f}"
        )
    lines.append(f"멈춘 뒤 {AFTER_S} s의 넘침 (칸): {result['overshoot_steps']}")
    lines.append(f"{LASTING_ERROR_S} s 넘게 이어진 차 (°): {result['lasting_error_deg']}")
    lines.append(f"{LASTING_LOAD_S} s 넘게 이어진 부하 (%): {result['lasting_load_percent']}")
    lines.append(
        f"길에서 벗어난 양 (mm, 어느 관절이든 {DEVIATION_MIN_DEG:g}° 넘게 간 관절 이동): {result['deviation_mm']}"
        + (
            f", 가장 큰 것의 관절마다 각 {result['deviation_worst_deg']}"
            if "deviation_worst_deg" in result
            else ""
        )
    )
    return lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="판 하나의 이동 지표 (0032의 이동 한계와 확인 판)")
    parser.add_argument("record", type=Path, help="서비스 기록 폴더나 MCAP 파일")
    parser.add_argument(
        "--limits",
        default=None,
        help='이름마다 관절 여섯의 [속도, 가속, 저크]: JSON 글이나 파일 (예: {"지금": [[30, 60, 300], ...]})',
    )
    parser.add_argument("--json", type=Path, default=None, help="결과를 JSON으로도 쓴다")
    args = parser.parse_args(argv)
    limits: dict[str, list[list[float]]] = {}
    if args.limits:
        text = (
            Path(args.limits).read_text(encoding="utf-8")
            if Path(args.limits).is_file()
            else args.limits
        )
        limits = json.loads(text)
    result = analyze(load_log(args.record), limits)
    print("\n".join(report(result)))
    if args.json:
        args.json.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
