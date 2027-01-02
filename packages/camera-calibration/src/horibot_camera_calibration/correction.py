"""관절 각 보정 (docs/decisions/0049의 5): 서보가 읽은 각 ↔ 실제 관절 각.

실제 각 = 읽은 각 + 표_j(τ_j) + 한결같은 몫_j + 주기_j(q_j) + 옆 무게_j · M_j. 컨트롤러의 관절 층(crates/controller의
`correction`)과 같은 셈이다.

- M_j는 무게 모형(링크마다 질량과 무게 중심, `data/masses.json`)이 설계 기구학(축 기울기와 원점 비낌 없이)으로
  **읽은 각**에서 낸, 관절이 버티는 모멘트 [N·m]다. 관절이 돌기 전의 좌표계(앞 링크)에서 본 벡터이고, 관절 축
  방향의 성분이 버팀 토크 τ_j다.
- 표: 관절마다 τ → 더할 각의 마디이고, 마디 사이는 곧게 잇고 끝 밖은 끝 값을 그대로 둔다.
- 주기: Σ(s_n·sin nq + c_n·cos nq) (`wave_deg` = [s1, c1, s2, c2, …]). 각 센서가 한 바퀴 도는 동안 규칙적으로 어긋나는
  몫이다.
- 옆 무게: 관절 축이 아닌 두 축의 모멘트에 비례해 관절이 도는 몫이다 (`side_deg_per_nm`, x, y, z 차례의 둘).

- 읽기: 읽은 각 → 실제 각은 바로 셈한다 (`actual`).
- 쓰기: 실제 각 → 서보 목표는 서보 각 = 실제 각 − 보정(τ(서보 각))을 되풀이로 푼다 (`servo_for`).
- 표 채우기 (`fill`): 보정 결과 파일의 관절마다 꼴(`form`)로 마디를 채우고(다른 칸은 그대로 둔다), 컨트롤러와 견줄
  자세 묶음(`data/calibration-check.json`)을 같이 쓴다. 꼴은 풀이가 고른다:
    off   e
    lin   e − c·τ
    step  e − (g·tanh((τ − t0)/s) + c·(τ − t0))          토크 0 둘레의 틈 (가운데 t0, 넘어가는 폭 s)
    soft  e − (cs·clip(x, −w, w) + co·(x − clip(x, −w, w))), x = τ − t0     무른 구간과 바깥 기울기

    uv run python -m horibot_camera_calibration.correction fill [data/calibration.toml] [--model build/robot-model.json]
"""

from __future__ import annotations

import argparse
import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from horibot_camera_calibration.robot import RobotModel

Mat = NDArray[np.float64]
JOINTS = ("j1", "j2", "j3", "j4", "j5", "j6")
REPO = Path(__file__).resolve().parents[4]
CALIBRATION = REPO / "data" / "calibration.toml"
CHECK = REPO / "data" / "calibration-check.json"
MASSES = REPO / "data" / "masses.json"
FILL_TOLERANCE_RAD = math.radians(0.0005)  # 마디 사이를 곧게 이어 꼴에서 벗어나는 한도
FILL_STEP_NM = 1e-4  # 마디를 고를 때 꼴을 보는 간격 [N·m]
SERVO_TOLERANCE_RAD = 1e-10  # 서보 각 되풀이를 멈추는 차
SERVO_MAX_ROUNDS = 50
PAYLOAD_MARGIN_KG = 0.1  # 표의 토크 범위: 끝점에 이만큼 든 짐까지 덮는다


@dataclass(frozen=True)
class Masses:
    """무게 모형: 링크 1 ~ 6의 질량 [kg]과 링크 좌표계에서 본 무게 중심 [m]."""

    gravity: float
    mass: Mat  # (6,)
    center: Mat  # (6, 3)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Masses:
        links = sorted(data["links"], key=lambda link: int(link["link"]))
        if [int(link["link"]) for link in links] != [1, 2, 3, 4, 5, 6]:
            raise ValueError("무게 모형에는 링크 1 ~ 6이 하나씩 있어야 한다")
        return cls(
            gravity=float(data["gravity_m_s2"]),
            mass=np.array([float(link["mass_kg"]) for link in links]),
            center=np.array([[float(v) for v in link["center_m"]] for link in links]),
        )

    @classmethod
    def load(cls, path: Path = MASSES) -> Masses:
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def holding_moments(
    model: RobotModel, masses: Masses, q: Mat, tool: tuple[float, Mat] | None = None
) -> Mat:
    """자세 q [rad]에서 중력을 버티려고 관절마다 내야 하는 모멘트 (6, 3) [N·m]: 관절이 돌기 전의 좌표계(앞 링크)에서
    본 벡터 (설계 기구학).

    tool은 링크 6 좌표계에서 본 든 짐 (질량 [kg], 자리 [m])이다."""
    frames = model.links(np.asarray(q, dtype=np.float64), design=True)
    origins = [T[:3, 3] for T in frames]
    points = [
        (frames[k][:3, :3] @ masses.center[k] + frames[k][:3, 3], masses.mass[k], k)
        for k in range(6)
    ]
    if tool is not None and tool[0] > 0.0:
        points.append((frames[5][:3, :3] @ np.asarray(tool[1]) + frames[5][:3, 3], tool[0], 5))
    out = np.zeros((6, 3))
    for position, mass, link in points:
        force = np.array([0.0, 0.0, -masses.gravity * mass])
        for i in range(link + 1):
            out[i] -= np.cross(position - origins[i], force)
    for k in range(1, 6):
        out[k] = frames[k - 1][:3, :3].T @ out[k]
    return out


def holding_torques(
    model: RobotModel, masses: Masses, q: Mat, tool: tuple[float, Mat] | None = None
) -> Mat:
    """자세 q [rad]에서 관절마다 버팀 토크 (6,) [N·m]: 버티는 모멘트의 관절 축 방향 성분."""
    return np.sum(holding_moments(model, masses, q, tool) * model.axes, axis=1)


def wave(values: Mat, q: float) -> float:
    """읽은 각 q [rad]를 따라 되풀이되는 몫: [s1, c1, s2, c2, …] → Σ(s_n·sin nq + c_n·cos nq)."""
    pairs = np.asarray(values, dtype=np.float64).reshape(-1, 2)
    n = np.arange(1, len(pairs) + 1)
    return float(pairs[:, 0] @ np.sin(n * q) + pairs[:, 1] @ np.cos(n * q))


def beside_axis(axis: Mat, values: Any) -> Mat:
    """관절 축이 아닌 두 축의 값을 x, y, z 차례의 벡터로 옮긴다. 관절 축의 성분은 0이다."""
    out = np.zeros(3)
    out[np.abs(np.asarray(axis)) < 0.5] = np.asarray(values, dtype=np.float64)
    return out


@dataclass(frozen=True)
class Table:
    """토크 [N·m] → 더할 각 [rad]의 마디. 마디 사이는 곧게, 끝 밖은 끝 값."""

    torque: Mat
    add: Mat

    def __post_init__(self) -> None:
        if len(self.torque) < 1 or len(self.torque) != len(self.add):
            raise ValueError("마디의 토크와 각은 수가 같고 하나 이상이다")
        if np.any(np.diff(self.torque) <= 0.0):
            raise ValueError("마디의 토크는 늘어나는 차례다")

    def __call__(self, tau: float) -> float:
        return float(np.interp(tau, self.torque, self.add))


def form_delta(form: dict[str, Any], tau: Mat) -> Mat:
    """꼴의 더할 각 [rad] (설명은 모듈 머리말). 각은 °, 토크는 N·m로 적는다."""
    kind = form["kind"]
    tau = np.asarray(tau, dtype=np.float64)
    e = math.radians(float(form.get("e_deg", 0.0)))
    if kind == "off":
        return np.full_like(tau, e)
    if kind == "lin":
        return e - math.radians(float(form["slope_deg_per_nm"])) * tau
    if kind == "step":
        x = tau - float(form["center_nm"])
        return e - (
            math.radians(float(form["gap_deg"])) * np.tanh(x / float(form["width_nm"]))
            + math.radians(float(form["slope_deg_per_nm"])) * x
        )
    if kind == "soft":
        x = tau - float(form["center_nm"])
        w = float(form["half_width_nm"])
        inner = np.clip(x, -w, w)
        return e - (
            math.radians(float(form["inner_slope_deg_per_nm"])) * inner
            + math.radians(float(form["outer_slope_deg_per_nm"])) * (x - inner)
        )
    raise ValueError(f"모르는 꼴이다: {kind}")


def knots_of(form: dict[str, Any], low: float, high: float) -> Table:
    """꼴을 [low, high] N·m에서 마디로 옮긴다: 곧게 이은 값이 꼴에서 FILL_TOLERANCE_RAD 안에 들게 마디를 고른다."""
    grid = np.linspace(low, high, max(2, math.ceil((high - low) / FILL_STEP_NM) + 1))
    value = form_delta(form, grid)
    picked = [0]
    start = 0
    while start < len(grid) - 1:
        end = start + 1
        # 끝을 늘일 수 있는 데까지 늘인다
        while end + 1 < len(grid):
            trial = end + 1
            line = np.interp(grid[start : trial + 1], grid[[start, trial]], value[[start, trial]])
            if np.max(np.abs(line - value[start : trial + 1])) > FILL_TOLERANCE_RAD:
                break
            end = trial
        picked.append(end)
        start = end
    return Table(grid[picked], value[picked])


@dataclass(frozen=True)
class Correction:
    """관절마다 표, 한결같은 몫, 주기, 옆 무게의 몫. 없는 것은 더하지 않는다."""

    tables: tuple[Table | None, ...]  # (6,)
    offsets: Mat  # (6,) [rad]
    masses: Masses
    model: RobotModel
    waves: tuple[Mat, ...] = (np.zeros(0),) * 6  # 관절마다 [s1, c1, s2, c2, …] [rad]
    sides: Mat = field(
        default_factory=lambda: np.zeros((6, 3))
    )  # (6, 3) [rad/(N·m)], 관절 축의 성분은 0

    @classmethod
    def from_toml(cls, data: dict[str, Any], masses: Masses, model: RobotModel) -> Correction:
        tables: list[Table | None] = []
        offsets = np.zeros(6)
        waves = [np.zeros(0)] * 6
        sides = np.zeros((6, 3))
        joints = data.get("joints", {})
        unknown = sorted(set(joints) - set(JOINTS))
        if unknown:
            raise ValueError(f"모르는 관절: {unknown}")
        for k, name in enumerate(JOINTS):
            joint = joints.get(name)
            if joint is None or "torque_nm" not in joint:
                tables.append(None)
            else:
                tables.append(
                    Table(
                        np.asarray(joint["torque_nm"], dtype=np.float64),
                        np.radians(np.asarray(joint["add_deg"], dtype=np.float64)),
                    )
                )
            if joint is not None:
                offsets[k] = math.radians(float(joint.get("offset_deg", 0.0)))
                waves[k] = np.radians(np.asarray(joint.get("wave_deg", []), dtype=np.float64))
                side = joint.get("side_deg_per_nm", [0.0, 0.0])
                sides[k] = np.radians(beside_axis(model.axes[k], side))
        return cls(tuple(tables), offsets, masses, model, tuple(waves), sides)

    @classmethod
    def load(cls, path: Path, masses: Masses, model: RobotModel) -> Correction:
        return cls.from_toml(tomllib.loads(Path(path).read_text(encoding="utf-8")), masses, model)

    @classmethod
    def from_model(cls, model: RobotModel) -> Correction | None:
        """로봇 모델 파일에 실린 관절 각 보정 (컨트롤러가 쓰는 값 그대로). 보정이 없으면 None."""
        data = model.correction
        if data is None:
            return None
        masses = Masses(
            gravity=float(data["gravity_m_s2"]),
            mass=np.asarray(data["mass_kg"], dtype=np.float64),
            center=np.asarray(data["center_m"], dtype=np.float64),
        )
        tables = tuple(
            None
            if t is None
            else Table(
                np.asarray(t["torque_nm"], dtype=np.float64),
                np.asarray(t["add_rad"], dtype=np.float64),
            )
            for t in data["tables"]
        )
        waves = tuple(np.asarray(w, dtype=np.float64) for w in data.get("waves_rad", [[]] * 6))
        sides = np.asarray(data.get("sides_rad_per_nm", np.zeros((6, 3))), dtype=np.float64)
        offsets = np.asarray(data["offsets_rad"], dtype=np.float64)
        return cls(tables, offsets, masses, model, waves, sides)

    def delta(self, q_read: Mat) -> Mat:
        """읽은 각에 더할 값 [rad]."""
        moments = holding_moments(self.model, self.masses, q_read)
        tau = np.sum(moments * self.model.axes, axis=1)
        table = [0.0 if t is None else t(float(tau[k])) for k, t in enumerate(self.tables)]
        return self.offsets + np.array(table) + self.beside_table(q_read, moments)

    def beside_table(self, q_read: Mat, moments: Mat) -> Mat:
        """표와 한결같은 몫 말고 더할 값 [rad]: 주기와 옆 무게의 몫."""
        waves = [wave(w, float(q)) for w, q in zip(self.waves, q_read, strict=True)]
        return np.array(waves) + np.sum(self.sides * moments, axis=1)

    def actual(self, q_read: Mat) -> Mat:
        """서보가 읽은 각 → 실제 관절 각 [rad]."""
        q = np.asarray(q_read, dtype=np.float64)
        return q + self.delta(q)

    def servo_for(self, q_actual: Mat) -> Mat:
        """실제 관절 각 → 서보가 읽어야 할 각 [rad]: s = q − 보정(τ(s))를 되풀이로 푼다."""
        q = np.asarray(q_actual, dtype=np.float64)
        s = q.copy()
        for _ in range(SERVO_MAX_ROUNDS):
            nxt = q - self.delta(s)
            if float(np.max(np.abs(nxt - s))) < SERVO_TOLERANCE_RAD:
                return nxt
            s = nxt
        raise ValueError(f"서보 각이 {SERVO_MAX_ROUNDS}번 안에 풀리지 않았다: {np.degrees(q)}")


def torque_ranges(model: RobotModel, masses: Masses, count: int = 20000) -> Mat:
    """소프트 한계 안의 자세에서 관절마다 버팀 토크의 범위 [아래, 위] (6, 2) [N·m]: 끝점에 든 짐까지 덮는다."""
    rng = np.random.default_rng(7)
    low, high = model.limits[:, 0], model.limits[:, 1]
    flange = model.flange[:3, 3] + model.flange[:3, :3] @ model.tool
    out = np.zeros((6, 2))
    for _ in range(count):
        q = rng.uniform(low, high)
        for tool in (None, (PAYLOAD_MARGIN_KG, flange)):
            tau = holding_torques(model, masses, q, tool)
            out[:, 0] = np.minimum(out[:, 0], tau)
            out[:, 1] = np.maximum(out[:, 1], tau)
    return out


def _number(value: float) -> str:
    return repr(float(value))


def _numbers(values: Any) -> str:
    return "[" + ", ".join(_number(v) for v in values) + "]"


def _form_text(form: dict[str, Any]) -> str:
    parts = [f'kind = "{form["kind"]}"'] + [
        f"{key} = {_number(value)}" for key, value in form.items() if key != "kind"
    ]
    return "{ " + ", ".join(parts) + " }"


def fill(path: Path = CALIBRATION, model_path: Path | None = None) -> int:
    """보정 결과 파일의 꼴로 표를 채워 다시 쓰고, 컨트롤러와 견줄 자세 묶음을 쓴다."""
    model = RobotModel.load(model_path or REPO / "build" / "robot-model.json")
    masses = Masses.load()
    data = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    ranges = torque_ranges(model, masses)
    head = Path(path).read_text(encoding="utf-8").split("\n[joints.")[0].rstrip("\n")
    lines = [head, ""]
    for k, name in enumerate(JOINTS):
        joint = data.get("joints", {}).get(name)
        if joint is None:
            continue
        form = joint["form"]
        low, high = (float(v) for v in ranges[k])
        table = knots_of(form, low, high) if high - low > 1e-9 else None
        lines.append(f"[joints.{name}]")
        lines.append(f"form = {_form_text(form)}")
        lines.append(f"offset_deg = {_number(joint.get('offset_deg', 0.0))}")
        for key in ("wave_deg", "side_deg_per_nm"):
            if key in joint:
                lines.append(f"{key} = {_numbers(joint[key])}")
        if table is not None:
            lines.append("torque_nm = [" + ", ".join(f"{v:.6f}" for v in table.torque) + "]")
            lines.append(
                "add_deg = [" + ", ".join(f"{math.degrees(v):.6f}" for v in table.add) + "]"
            )
        lines.append("")
    text = "\n".join(lines).rstrip("\n") + "\n"
    Path(path).write_text(text, encoding="utf-8", newline="\n")
    correction = Correction.load(Path(path), masses, model)
    # 견줄 자세: 소프트 한계 안의 고른 자세와 이름 붙은 자세. 실제 각은 꼴로 바로 셈한 값이다 (표의 어긋남까지 본다)
    rng = np.random.default_rng(11)
    poses = [model.poses[name] for name in sorted(model.poses)]
    poses += [rng.uniform(model.limits[:, 0], model.limits[:, 1]) for _ in range(60)]
    samples = []
    forms = {
        k: data["joints"][n]["form"] for k, n in enumerate(JOINTS) if n in data.get("joints", {})
    }
    for q in poses:
        moments = holding_moments(model, masses, q)
        tau = np.sum(moments * model.axes, axis=1)
        exact = np.asarray(q, dtype=np.float64) + correction.offsets
        exact += correction.beside_table(q, moments)
        for k, form in forms.items():
            exact[k] += float(form_delta(form, np.array([tau[k]]))[0])
        samples.append(
            {
                "q_read_rad": [float(v) for v in q],
                "tau_nm": [float(v) for v in tau],
                "q_actual_rad": [float(v) for v in exact],
            }
        )
    worst = max(
        float(
            np.max(
                np.abs(correction.actual(np.array(s["q_read_rad"])) - np.array(s["q_actual_rad"]))
            )
        )
        for s in samples
    )
    check = {
        "note": (
            "관절 각 보정을 견줄 자세 (horibot_camera_calibration.correction fill이 쓴다). 읽은 각 → 버팀 토크와 "
            "실제 각(꼴로 바로 셈한 값). 컨트롤러와 이 모듈이 표로 셈한 값이 tolerance_deg 안이어야 한다"
        ),
        "calibration": Path(path).name,
        "tolerance_deg": 2.0 * math.degrees(FILL_TOLERANCE_RAD),
        "samples": samples,
    }
    CHECK.write_text(
        json.dumps(check, ensure_ascii=False, indent=1) + "\n", encoding="utf-8", newline="\n"
    )
    counts = ", ".join(
        f"{n} {0 if t is None else len(t.torque)}마디"
        for n, t in zip(JOINTS, correction.tables, strict=True)
    )
    print(
        f"{Path(path).name}: {counts}. 견줄 자세 {len(samples)}개, 표와 꼴의 가장 큰 차 {math.degrees(worst):.5f}°"
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m horibot_camera_calibration.correction",
        description="관절 각 보정 (0049의 5)",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("fill", help="보정 결과 파일의 꼴로 표를 채우고 견줄 자세를 쓴다")
    p.add_argument("path", nargs="?", type=Path, default=CALIBRATION)
    p.add_argument(
        "--model", type=Path, default=None, help="로봇 모델 파일 (기본 build/robot-model.json)"
    )
    ns = parser.parse_args(argv)
    return fill(ns.path, ns.model)


if __name__ == "__main__":
    raise SystemExit(main())
