"""실행 기록에서 떨림과 처짐의 지표를 낸다 (docs/decisions/0042의 재는 법).

    uv run tools/run_metrics.py <기록 폴더> [<기록 폴더> ...] [--json <파일>]
    ssh hori1 'python3 - /var/lib/horilab/records/run/<기록> ...' < tools/run_metrics.py   (컨트롤러 파이에서)

실행 명령의 기록(records/run/<기록>/의 samples.csv)과 컨트롤러 서비스의 기록(records/controller/<기록>/의 MCAP
파일들, 0047의 6. 파일 하나만 줘도 된다)을 읽는다. 서비스 기록은 구간(이동 하나, 조그 한 판, 일어나기, 쉬러
가기)을 순서의 단계처럼 보고, 구간 사이에 토크가 켜진 채 선 동안을 버티기로 본다. 꺼짐의 관절 값(1초마다)은
뺀다. 일어나기, 쉬러 가기, 직선 이동은 빠르기를 관절 하나의 °/s로 나타낼 수 없어 움직이기의 뒤처짐, 넘침, 자리
잡기에만 든다.

기록을 여럿 주면 기록마다 지표를 보이고, 첫 기록을 기준(보통 지금 설정)으로 놓고 관절마다 견준다. 순서에 trial
단계(한 판에 설정 여럿)가 있으면 단계마다 나눈 조각을 기록 하나처럼 본다. 실행 기록은 표준 라이브러리만 써서
컨트롤러 파이의 python3로도 돈다 (기록을 PC로 받기 전에 본다). 서비스 기록은 Python mcap이 있어야 해서 PC의 uv
환경에서 읽는다.

지표 (관절마다. 한 칸은 서보 값 1, 0.088°):
- 떨림: 관절 하나만 움직인 움직이기의 고르게 가는 구간(출발하고 0.5초 뒤부터, 목표 속도가 그 움직이기에서 가장 큰
  속도의 90 % 넘는 동안. 속도는 0.5초 동안 간 양)에서 (읽은 위치 - 목표)의 0.2초 이동 평균을 뺀 값. 움직이기마다
  그 표준편차, 1초 창마다 폭, 섰다 뛰기(읽은 위치가 5박자 넘게 그대로인 채 목표가 3칸 넘게 간 것)의 번수. 기준:
  섰다 뛰기가 없고 표준편차가 0.65칸 안이다. 위치와 목표가 둘 다 칸 단위라 고르게 따라가도 표준편차가 0.4 ~ 0.5칸,
  1초 폭이 2 ~ 3칸 나온다. 고르게 간 J1의 가장 긴 왕복(40°)은 같은 설정 아홉 판에서 0.52 ~ 0.61칸으로 흔들려,
  0.65칸은 그 평균 + 3 표준편차다. 마찰로 섰다 뛴 움직이기는 0.63 ~ 1.05칸이었고 모두 섰다 뛰기가 있었다
  (2026-11-29). 처음에는 움직이는 동안 전체의 1초 폭 2칸을 기준으로 했는데, 가장 큰 값이 출발과 멈춤 때의 차이
  변화와 칸 눈금에서 나와 떨림을 가리지 못했다.
- 출발 지연: 같은 움직이기에서 목표가 움직이기 시작한 뒤 읽은 위치가 2칸 움직일 때까지의 시간. 기준은 없다.
- 뒤처짐: 같은 움직이기에서 |읽은 위치 - 목표|의 가운데 값과 가장 큰 값, 그리고 여러 관절을 같이 움직인 것까지 모든
  움직이기에서 가장 큰 값. 기준은 없다 (따라가기 오차 기준을 고를 때 쓴다).
- 처짐: 버티기 단계에서 자리 잡은 뒤(시작에서 1초 뒤부터) 읽은 위치 - 목표의 가운데 값 (부호는 운동학의 관절 각).
  기준: 1칸 안.
- 헌팅: 같은 동안 오간 폭. 한 방향으로 목표에 다가가기만 한 것(처짐 보정이나 서보 I)은 세지 않고, 오르내린 폭과
  목표에 닿은 뒤 다시 벗어난 양 가운데 큰 것이다 (2026-11-28 첫 측정에서 다가가는 움직임을 5 ~ 7칸 헌팅으로 셌다).
  드물게(1 % 미만) 읽힌 값은 튄 값으로 거른다 (처음 전원의 어깨 버티기에서 J2가 4초에 한 박자만 한 칸 더 읽혔다).
  기준: 1칸 안.
- 흔들림: 같은 고르게 가는 구간에서 읽은 위치의 2차 맞춤을 뺀 나머지에 한(Hann) 창을 씌워, 1.2 ~ 12 Hz에서 가장 센
  주파수와 그 크기(진폭). 움직이기마다 낸다. 2026-11-29 기록에서 J1이 무른 서보 위에서 흔들렸는데(P 16에서 2.6 ~
  2.9 Hz, P를 올리면 빨라졌다), 떨림의 0.2초 이동 평균이 그 흔들림의 일부를 따라가 지워서 떨림과 섰다 뛰기로는 크기를
  보지 못했다 (0042). 기준은 없다: 설정끼리 견준다.
- 넘침: 움직임이 끝난 뒤 버티는 동안, 움직이던 쪽으로 목표와 자리 잡은 위치 가운데 먼 쪽을 넘은 가장 큰 양 (두 박자
  넘게 이어진 것. 처짐이 움직이던 쪽이면 처짐은 넘침에 넣지 않는다). 2초보다 짧게 버텨 자리 잡은 위치를 모르면 목표를
  넘은 양 그대로다. 기준: 2칸 안.
- 지나쳐 선 뒤 돌아오기: 움직이던 쪽으로 2칸 넘게(두 박자 넘게) 지나쳐 섰으면, 멈춘 때부터 목표의 1칸 안으로
  돌아오기까지의 시간 (버티는 동안 못 돌아오면 못 돌아온 것으로 센다). 2026-11-29 확인 판의 J4는 2칸 지나쳐 선 뒤
  5.5초 만에 툭 돌아왔는데, 넘침은 그 자리를 처짐으로 보아 0칸으로 셌다 (0042). 기준은 없다.
- 자리 잡기: 움직임이 끝난 뒤(움직이기 단계의 끝, 조그에서 목표가 0.5초 넘게 선 곳) 읽은 위치가 목표의 1칸 안에 들어
  0.3초 머물기까지의 시간, 그리고 그 첫 1초 동안 위치가 2칸 넘게 되돌아간 번수(오감, 1칸 오르내림은 세지 않는다).
  처짐과 헌팅은 버티기의 1초 뒤부터 보아서, 멈춘 직후의 떨림은 이것으로 본다 (2026-11-29 첫 실물 조그에서 빠름의
  J1이 멈춘 뒤 1초 안에 3 ~ 5번 오갔다, 0043). 기준은 아직 없다: 다음 실물 조그에서 사람이 느낀 것과 맞춰 정한다.
- 열과 부하: 온도(처음 1초와 끝 1초의 가운데 값, 1초 가운데 값의 가장 큰 것: 한두 박자씩 튀어 읽히는 값을 거른다),
  |부하|의 평균(관절 하나만 움직일 때, 버틸 때)과 가장 큰 값. 기준은 없다: 첫 기록과 견주어 눈에 띄게 늘었는지 본다.

목표는 기록의 target 칸(실행 루프가 노린 자리, 처짐 보정을 뺀 것)을 한 박자 늦춰 쓴다: 그 박자에 읽은 위치는 지난
박자에 쓴 목표를 따라간 것이다. target 칸이 없는 기록(2026-11-28까지)은 goal 칸(서보에서 읽은 목표, 지난 박자에 쓴
것)을 쓴다: 처짐 보정을 켜지 않았으면 둘이 같다.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import statistics
import sys
import tomllib
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

STEP_DEG = 360 / 4096  # 서보 값 한 칸 [°]
SETTLE_S = 1.0  # 움직임이 끝나고 자리 잡는 시간: 처짐과 헌팅은 그 뒤로 본다
WINDOW_S = 1.0  # 떨림을 재는 창
AVERAGE_HALF = 10  # 떨림에서 빼는 이동 평균의 반 폭 (박자): 21박자, 0.2초
STOP_S = 5.0  # 넘침을 보는 시간 (움직임이 끝난 뒤)
READING_ROWS = 101  # 온도의 가운데 값을 내는 박자 수 (실행 루프의 판단 창과 같다, 약 1초)
MOVED_STEPS = 2  # 움직이기에서 목표가 이만큼(칸) 넘게 바뀐 관절을 움직인 관절로 본다
START_STEPS = 2  # 출발: 읽은 위치가 이만큼(칸) 움직였을 때
STEADY_AFTER_S = 0.5  # 고르게 가는 구간은 출발하고 이만큼 뒤부터
STEADY_HALF_S = 0.25  # 고르게 가는 구간을 가를 목표 속도: 앞뒤로 이만큼 (0.5초) 동안 간 양
STEADY_SHARE = (
    0.9  # 목표 속도가 그 움직이기에서 가장 큰 속도의 이만큼 넘는 동안이 고르게 가는 구간이다
)
STALL_TICKS = 5  # 섰다 뛰기: 읽은 위치가 이만큼(박자) 넘게 그대로이고
STALL_STEPS = 3  # 그동안 목표가 이만큼(칸) 넘게 갔다
SETTLED_STEPS = 1  # 자리 잡기: 읽은 위치가 목표에서 이만큼(칸) 안에
SETTLED_HOLD_S = 0.3  # 이만큼 머물면 자리 잡았다
TURN_STEPS = 2  # 오감: 위치가 이만큼(칸) 넘게 되돌아가면 한 번
JOG_STILL_S = 0.5  # 조그에서 팔 전체의 목표가 이만큼 넘게 서 있으면 멈춘 것이다
JOG_GRACE_S = (
    0.6  # 조그 멈춤: 팔 전체가 서기 이만큼 앞까지 움직이던 관절을 그 멈춤의 관절로 본다 (감속 꼬리)
)
SHAKE_HZ = (1.2, 12.0)  # 흔들림을 찾는 주파수 [Hz]
SHAKE_STEP_HZ = 0.1  # 흔들림을 찾는 간격 [Hz]
SHAKE_ROWS = 100  # 흔들림은 고르게 가는 구간이 이만큼(박자) 넘을 때만 본다
PAST_STEPS = 2  # 지나쳐 선 뒤 돌아오기: 움직이던 쪽으로 이만큼(칸) 넘게 지나쳐 선 것
HOLDING, MOVING, JOGGING = 0, 1, 3  # 기록의 mode 칸
GRIPPER = "gripper"  # 그리퍼는 온도와 부하만 본다
MOVE_KINDS = (
    "move",
    "wake",
    "rest",
)  # 움직이기로 보는 단계 (서비스 기록의 일어나기, 쉬러 가기 포함)
JOINTS_TOPIC = "/joints"  # 서비스 기록의 관절 값
SEGMENTS_TOPIC = "/segments"  # 서비스 기록의 구간
GAP_S = 0.05  # 서비스 기록에서 관절 값 사이가 이보다 벌면 이어진 박자가 아니다 (꺼짐, 버린 기록)

# 통과 기준 [칸, 섰다 뛰기는 번] (0042)
LIMITS = {"judder": 0.65, "stalls": 0, "sag": 1.0, "hunting": 1.0, "overshoot": 2.0}
NO_TRIAL = "없음 (지금 설정)"  # 시험 값을 주지 않은 기록


@dataclass
class Series:
    """서보 하나의 박자마다 값 (서보 값, 0.1 %, °C)."""

    position: list[int]
    reference: list[int]
    load: list[int]
    temperature: list[int]
    direction: int  # 관절 각이 늘 때 서보 값이 늘면 1, 줄면 -1


@dataclass
class Record:
    folder: Path
    meta: dict[str, Any]
    t: list[float]
    labels: list[str]
    modes: list[int]
    servos: dict[str, Series]
    has_target: bool
    script_steps: list[dict[str, Any]]
    script_speed: float  # [%]
    max_speed_deg_s: float
    setting: str | None = None  # 순서의 trial 단계로 나눈 조각이면 그 단계의 시험 값
    # 서비스 기록: 단계 이름 → 빠르기 [°/s] (관절 하나의 빠르기로 나타낼 수 없는 움직이기는 None)
    speeds: dict[str, float | None] = field(default_factory=dict)


@dataclass
class Segment:
    """같은 단계 이름(`3-move`, `4-hold`)이 이어진 박자들 [start, end)."""

    label: str
    number: int | None  # 순서의 단계 번호 (1부터)
    kind: str
    start: int
    end: int


@dataclass
class JointMetrics:
    """관절 하나의 지표. 값은 칸(서보 값), 처짐은 운동학 부호를 붙인 칸이다."""

    judder: dict[float, list[float]] = field(
        default_factory=dict
    )  # 빠르기 [°/s] → 고른 구간의 1초 창마다 폭
    judder_std: dict[float, list[float]] = field(
        default_factory=dict
    )  # 빠르기 → 움직이기마다 표준편차
    steady_s: dict[float, float] = field(default_factory=dict)  # 빠르기 → 고른 구간 길이의 합 [s]
    stalls: dict[float, int] = field(default_factory=dict)  # 빠르기 → 섰다 뛰기 번수
    start_delays: dict[float, list[float]] = field(
        default_factory=dict
    )  # 빠르기 → 움직이기마다 [s]
    lag: dict[float, list[float]] = field(default_factory=dict)  # 빠르기 → 박자마다 |차이|
    lag_all: int = 0  # 모든 움직이기에서 가장 큰 |차이|
    # 빠르기 → 움직이기마다 (가장 센 주파수 [Hz], 크기 [칸])
    shakes: dict[float, list[tuple[float, float]]] = field(default_factory=dict)
    holds: list[tuple[str, float, float]] = field(default_factory=list)  # (단계, 처짐, 헌팅)
    overshoots: list[tuple[str, float]] = field(default_factory=list)  # (단계, 넘침)
    # (단계, 지나쳐 선 뒤 1칸 안으로 돌아오기까지 [s]): 버티는 동안 못 돌아오면 inf
    late_returns: list[tuple[str, float]] = field(default_factory=list)
    # (단계, 자리 잡기까지 [s]): STOP_S 안에 못 들면 inf
    settles: list[tuple[str, float]] = field(default_factory=list)
    stop_turns: list[tuple[str, int]] = field(default_factory=list)  # (단계, 멈춘 뒤 1초 안 오감)
    temperature: tuple[float, float, float] | None = None  # 처음, 끝, 가장 높은 것 [°C]
    load_moving: list[int] = field(default_factory=list)  # |부하| [0.1 %]
    load_holding: list[int] = field(default_factory=list)
    load_peak: int = 0


def load_record(folder: Path) -> Record:
    """실행 기록(samples.csv) 또는 서비스 기록(MCAP 파일이나 그 폴더)을 읽는다."""
    files = mcap_files(folder)
    if files:
        return load_service_record(folder, files)
    meta: dict[str, Any] = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    with (folder / "samples.csv").open(encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    column = {name: k for k, name in enumerate(header)}
    names: list[str] = meta.get("joints") or [
        name.removesuffix("_position") for name in header if name.endswith("_position")
    ]
    robot = tomllib.loads(meta.get("robot_toml", ""))
    script = tomllib.loads(meta.get("script", ""))
    has_target = all(f"{name}_target" in column for name in names)

    def ints(name: str) -> list[int]:
        k = column[name]
        return [int(row[k]) for row in rows]

    servos: dict[str, Series] = {}
    for name in names:
        if name == GRIPPER:
            direction = robot.get("gripper", {}).get("direction", 1)
        else:
            direction = robot.get("joints", {}).get(name, {}).get("direction", 1)
        if has_target:
            target = ints(f"{name}_target")
            reference = target[:1] + target[:-1]
        else:
            reference = ints(f"{name}_goal")
        servos[name] = Series(
            position=ints(f"{name}_position"),
            reference=reference,
            load=ints(f"{name}_load"),
            temperature=ints(f"{name}_temperature"),
            direction=int(direction),
        )
    return Record(
        folder=folder,
        meta=meta,
        t=[float(row[column["t_s"]]) for row in rows],
        labels=[row[column["step"]] for row in rows],
        modes=ints("mode"),
        servos=servos,
        has_target=has_target,
        script_steps=list(script.get("steps", [])),
        script_speed=float(script.get("speed_percent", 100.0)),
        max_speed_deg_s=float(robot.get("run_loop", {}).get("max_speed_deg_s", 0.0)),
    )


def mcap_files(path: Path) -> list[Path]:
    """서비스 기록의 MCAP 파일들 (파일 이름 차례). 실행 기록이면 빈 목록."""
    if path.is_file():
        return [path] if path.suffix == ".mcap" else []
    return sorted(path.glob("*.mcap")) if path.is_dir() else []


def read_service_files(
    files: list[Path],
) -> tuple[dict[str, dict[str, str]], list[dict[str, Any]], list[dict[str, Any]]]:
    """서비스 기록 파일들의 (메타데이터, 관절 값, 구간). 메타데이터는 이름마다 첫 파일의 것이고 요약(summary)만
    마지막 파일의 것이다. 끝까지 닫히지 못한 파일(전원이 끊겼다)은 읽히는 데까지 읽는다."""
    try:
        from mcap.exceptions import McapError
        from mcap.reader import make_reader
    except ImportError as error:
        raise SystemExit(
            "서비스 기록(MCAP)은 Python mcap이 있는 PC의 uv 환경에서 읽는다 (uv run tools/run_metrics.py)"
        ) from error
    metadata: dict[str, dict[str, str]] = {}
    joints: list[dict[str, Any]] = []
    spans: list[dict[str, Any]] = []
    for path in files:
        with path.open("rb") as f:
            reader = make_reader(f)
            try:
                for record in reader.iter_metadata():
                    if record.name == "summary" or record.name not in metadata:
                        metadata[record.name] = dict(record.metadata)
                messages = reader.iter_messages(
                    topics=[JOINTS_TOPIC, SEGMENTS_TOPIC], log_time_order=False
                )
                for _, channel, message in messages:
                    body = json.loads(message.data)
                    (joints if channel.topic == JOINTS_TOPIC else spans).append(body)
            except McapError as error:
                print(f"알림: {path.name}를 끝까지 읽지 못했다 ({error}): 읽은 데까지 쓴다")
    return metadata, joints, spans


def load_service_record(folder: Path, files: list[Path]) -> Record:
    """서비스 기록 (0047의 6): 토크가 켜진 동안의 관절 값을 박자로 보고, 박자마다 그 박자가 든 구간을 단계 이름
    (`<번호>-<종류>`)으로 붙인다. 구간 사이에 토크가 켜진 채 선 동안은 `<번호>-hold`다."""
    metadata, joints, spans = read_service_files(files)
    robot = tomllib.loads(metadata.get("settings", {}).get("robot_toml", ""))
    max_speed = float(robot.get("run_loop", {}).get("max_speed_deg_s", 0.0))
    rows = sorted((body for body in joints if body.get("mode") is not None), key=lambda b: b["t"])
    names: list[str] = []
    if rows:
        names = [name for name in rows[0]["names"] if all(name in row["names"] for row in rows)]
    spans.sort(key=lambda span: span["start"])
    labels: list[str] = []
    speeds: dict[str, float | None] = {}
    number = 0
    current: tuple[str, int] | None = None
    label = ""
    k = 0
    for row in rows:
        t = row["t"]
        while k < len(spans) and spans[k]["end"] <= t:
            k += 1
        span = spans[k] if k < len(spans) and spans[k]["start"] <= t else None
        key = ("span" if span else "hold", k)
        if key != current:
            current = key
            number += 1
            label = f"{number}-{span['kind'] if span else 'hold'}"
            if span is not None:
                percent = span.get("speed_percent")
                speeds[label] = (
                    round(percent / 100.0 * max_speed, 2)
                    if span["kind"] == "move" and percent is not None
                    else None
                )
        labels.append(label)
    t = [float(row["t"]) for row in rows]

    def values(name: str, field_name: str) -> list[int]:
        return [int(row[field_name][row["names"].index(name)]) for row in rows]

    servos: dict[str, Series] = {}
    for name in names:
        if name == GRIPPER:
            direction = robot.get("gripper", {}).get("direction", 1)
        else:
            direction = robot.get("joints", {}).get(name, {}).get("direction", 1)
        target = values(name, "target")
        # 그 박자에 읽은 위치는 지난 박자의 목표를 따라간 것이다. 이어지지 않은 박자(꺼짐 뒤)는 제 목표를 쓴다
        reference = [
            target[n - 1] if n > 0 and t[n] - t[n - 1] < GAP_S else target[n]
            for n in range(len(target))
        ]
        servos[name] = Series(
            position=values(name, "position"),
            reference=reference,
            load=values(name, "load"),
            temperature=values(name, "temperature"),
            direction=int(direction),
        )
    service = metadata.get("service", {})
    summary = metadata.get("summary", {})
    meta: dict[str, Any] = {
        "kind": "serve",
        "script_name": f"서비스 ({service.get('backend', '?')}, {service.get('host', '?')})",
        "end": summary.get("end", "닫히지 않았다"),
        "robot_toml": metadata.get("settings", {}).get("robot_toml", ""),
        "joints": names,
    }
    return Record(
        folder=folder,
        meta=meta,
        t=t,
        labels=labels,
        modes=[int(row["mode"]) for row in rows],
        servos=servos,
        has_target=True,
        script_steps=[],
        script_speed=100.0,
        max_speed_deg_s=max_speed,
        speeds=speeds,
    )


def segments(labels: list[str]) -> list[Segment]:
    found: list[Segment] = []
    start = 0
    for k in range(1, len(labels) + 1):
        if k == len(labels) or labels[k] != labels[start]:
            label = labels[start]
            number_text, _, kind = label.partition("-")
            number = int(number_text) if number_text.isdigit() else None
            found.append(Segment(label, number, kind if number is not None else label, start, k))
            start = k
    return found


def split_by_trials(record: Record) -> list[Record]:
    """순서의 trial 단계(0042: 한 판에 설정 여럿을 잰다)마다 기록을 나눈다. trial 단계가 없으면 그대로다. 조각의
    이름은 `<기록> #<번호>`이고, 설정은 그 단계에 적은 시험 값이다 (첫 조각은 실행 명령의 시험 값뿐이다). 움직이기와
    버티기가 없는 조각은 뺀다.

    trial 단계는 박자를 쓰지 않고 지나가서 기록에 그 이름이 남지 않는다 (2026-11-29 실물 기록). 그래서 박자마다 단계
    번호를 보고, 그 앞의 마지막 trial 단계로 나눈다."""
    trials = [n for n, step in enumerate(record.script_steps, start=1) if "trial" in step]
    if not trials:
        return [record]
    owner: list[int] = []  # 박자마다 그 앞의 마지막 trial 단계가 몇 번째 trial 단계인지 (없으면 0)
    current = 0
    for label in record.labels:
        number_text, _, _ = label.partition("-")
        if number_text.isdigit():
            current = sum(1 for n in trials if n < int(number_text))
        owner.append(current)
    bounds: list[tuple[int, int, int]] = []  # (몇 번째 trial 단계, 시작, 끝)
    start = 0
    for k in range(1, len(owner) + 1):
        if k == len(owner) or owner[k] != owner[start]:
            bounds.append((owner[start], start, k))
            start = k
    parts: list[Record] = []
    for k, i, j in bounds:
        labels = record.labels[i:j]
        if not any(label.endswith(("-move", "-hold")) for label in labels):
            continue
        setting = None
        if k > 0:
            asked = record.script_steps[trials[k - 1] - 1].get("trial") or []
            setting = "순서의 시험 값: " + (", ".join(asked) if asked else "처음 값으로")
        parts.append(
            Record(
                folder=record.folder.with_name(f"{record.folder.name} #{k}"),
                meta=record.meta,
                t=record.t[i:j],
                labels=labels,
                modes=record.modes[i:j],
                servos={
                    name: Series(
                        position=s.position[i:j],
                        reference=s.reference[i:j],
                        load=s.load[i:j],
                        temperature=s.temperature[i:j],
                        direction=s.direction,
                    )
                    for name, s in record.servos.items()
                },
                has_target=record.has_target,
                script_steps=record.script_steps,
                script_speed=record.script_speed,
                max_speed_deg_s=record.max_speed_deg_s,
                setting=setting,
            )
        )
    return parts


def moving_average(values: list[int], half: int) -> list[float]:
    """가운데에 놓인 이동 평균 (끝에서는 있는 값만)."""
    prefix = [0.0]
    for value in values:
        prefix.append(prefix[-1] + value)
    n = len(values)
    out: list[float] = []
    for k in range(n):
        low, high = max(0, k - half), min(n, k + half + 1)
        out.append((prefix[high] - prefix[low]) / (high - low))
    return out


def back_and_forth(errors: list[int]) -> float:
    """버티는 동안 (읽은 위치 - 목표)가 오간 폭. 드물게(1 % 미만) 읽힌 값은 튄 값으로 거른다. 한 방향으로 목표에
    다가가기만 하면(처짐 보정이나 서보 I) 0이다. 오르내렸으면 가장 낮은 곳에서 오른 양과 가장 높은 곳에서 내린 양
    가운데 작은 것, 목표에 닿거나 지나친 뒤 다시 벗어났으면 그 가장 큰 양이고, 둘 가운데 큰 것을 낸다."""
    counts = Counter(errors)
    kept = [v for v in errors if counts[v] * 100 >= len(errors)]
    if not kept:
        return 0.0
    low = high = kept[0]
    rise = fall = 0
    for v in kept:
        low, high = min(low, v), max(high, v)
        rise, fall = max(rise, v - low), max(fall, high - v)
    reached = next((k for k, v in enumerate(kept) if v == 0 or v * kept[0] < 0), None)
    past = 0 if reached is None else max(abs(v) for v in kept[reached:])
    return float(max(min(rise, fall), past))


def lasting_peak(values: list[int]) -> int:
    """두 박자 넘게 이어진 값 가운데 가장 큰 것 (한 박자 튄 값을 거른다). 값이 하나면 그 값."""
    if len(values) < 2:
        return max(values)
    return max(min(a, b) for a, b in itertools.pairwise(values))


def turns(values: list[int], threshold: int = TURN_STEPS) -> int:
    """값이 한쪽으로 간 뒤 `threshold`칸 넘게 되돌아간 번수 (그보다 작은 오르내림은 세지 않는다)."""
    count = 0
    way = 0  # 지금 가는 쪽 (처음 threshold칸 갈 때까지는 모른다)
    extreme = values[0] if values else 0  # 그쪽으로 가장 멀리 간 값
    for value in values[1:]:
        if way == 0:
            if abs(value - extreme) >= threshold:
                way = 1 if value > extreme else -1
                extreme = value
        elif (value - extreme) * way > 0:
            extreme = value
        elif abs(value - extreme) >= threshold:
            count += 1
            way = -way
            extreme = value
    return count


def settling(
    t: list[float], errors: list[int], positions: list[int], stopped: int, still: list[int]
) -> tuple[float | None, int | None]:
    """멈춘 박자 `stopped` 뒤 목표가 서 있는 박자들 `still`에서: 위치가 목표의 1칸 안에 들어 SETTLED_HOLD_S 동안
    머물기 시작한 때까지의 시간 [s] (STOP_S를 다 보고도 못 들면 inf, 보기 전에 `still`이 끝나면 None)과 첫 SETTLE_S
    동안의 오감 (그만큼 보지 못하면 None)."""
    hold = round(SETTLED_HOLD_S * 100)
    seconds: float | None = None
    for i, k in enumerate(still):
        span = still[i : i + hold]
        if len(span) < hold:
            break
        if all(abs(errors[n]) <= SETTLED_STEPS for n in span):
            seconds = t[k] - t[stopped]
            break
    if seconds is None and still and t[still[-1]] - t[stopped] >= STOP_S - 0.05:
        seconds = float("inf")
    first = [positions[k] for k in still if t[k] - t[stopped] <= SETTLE_S]
    covered = bool(still) and t[still[-1]] - t[stopped] >= SETTLE_S - 0.05
    return seconds, (turns([positions[stopped], *first]) if covered else None)


def late_return(
    t: list[float], errors: list[int], way: int, stopped: int, still: list[int]
) -> float | None:
    """멈춘 박자 `stopped` 뒤 버티는 박자들 `still`에서, 움직이던 쪽(`way`)으로 PAST_STEPS칸 넘게(두 박자 넘게)
    지나쳐 섰으면 목표의 1칸 안으로 돌아오기까지의 시간 [s] (못 돌아오면 inf). 지나치지 않았으면 None."""
    values = [errors[k] * way for k in still]
    first = next(
        (i for i, (a, b) in enumerate(itertools.pairwise(values)) if min(a, b) >= PAST_STEPS),
        None,
    )
    if first is None:
        return None
    for k in still[first:]:
        if abs(errors[k]) <= SETTLED_STEPS:
            return t[k] - t[stopped]
    return float("inf")


def solve3(a: list[list[float]], b: list[float]) -> list[float]:
    """3 × 3 연립 방정식 (가우스 소거, 부분 피벗)."""
    m = [[*row, value] for row, value in zip(a, b, strict=True)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(col + 1, 3):
            f = m[r][col] / m[col][col]
            for c in range(col, 4):
                m[r][c] -= f * m[col][c]
    x = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        x[r] = (m[r][3] - sum(m[r][c] * x[c] for c in range(r + 1, 3))) / m[r][r]
    return x


def shake(t: list[float], positions: list[int], part: range) -> tuple[float, float] | None:
    """고르게 가는 구간의 흔들림: 읽은 위치에서 2차 맞춤을 뺀 나머지에 한(Hann) 창을 씌워 SHAKE_HZ 안에서 가장 센
    주파수 [Hz]와 그 크기(진폭) [칸]. 구간이 SHAKE_ROWS박자보다 짧으면 None."""
    n = len(part)
    if n < SHAKE_ROWS:
        return None
    xs = [t[k] - t[part.start] for k in part]
    mid = statistics.fmean(xs)
    us = [x - mid for x in xs]
    ys = [float(positions[k]) for k in part]
    powers = [sum(u**p for u in us) for p in range(5)]
    sums = [sum(y * u**p for y, u in zip(ys, us, strict=True)) for p in range(3)]
    a = solve3([powers[0:3], powers[1:4], powers[2:5]], sums)
    window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    weighted = [
        (y - (a[0] + a[1] * u + a[2] * u * u)) * w for y, u, w in zip(ys, us, window, strict=True)
    ]
    total = sum(window)
    best = (0.0, -1.0)
    for i in range(round((SHAKE_HZ[1] - SHAKE_HZ[0]) / SHAKE_STEP_HZ) + 1):
        hz = SHAKE_HZ[0] + i * SHAKE_STEP_HZ
        w = 2 * math.pi * hz
        re = sum(v * math.cos(w * x) for v, x in zip(weighted, xs, strict=True))
        im = sum(v * math.sin(w * x) for v, x in zip(weighted, xs, strict=True))
        size = 2 * math.hypot(re, im) / total
        if size > best[1]:
            best = (round(hz, 1), size)
    return best


def note_settling(
    m: JointMetrics,
    label: str,
    t: list[float],
    errors: list[int],
    positions: list[int],
    stopped: int,
    still: list[int],
) -> None:
    """멈춘 뒤의 자리 잡기와 오감을 지표에 더한다 (볼 만큼 서 있지 않았으면 더하지 않는다)."""
    seconds, turned = settling(t, errors, positions, stopped, still)
    if seconds is not None:
        m.settles.append((label, seconds))
    if turned is not None:
        m.stop_turns.append((label, turned))


def jog_stops(
    metrics: dict[str, JointMetrics],
    segment: Segment,
    t: list[float],
    errors: dict[str, list[int]],
    servos: dict[str, Series],
) -> None:
    """조그 단계에서 팔 전체(`servos`의 목표)가 JOG_STILL_S 넘게 선 곳마다, 그 앞 JOG_GRACE_S 안까지 움직이던 관절
    (선 박자 앞 0.3초 동안 MOVED_STEPS 넘게 간 관절)의 자리 잡기를 본다. 자리 잡기를 보는 동안은 그 관절이 선 때부터
    어느 목표든 다시 움직이기 전까지(STOP_S까지)다. 다른 관절이 아직 움직이거나 바로 다시 민 때의 흔들림은 그 관절의
    멈춤이 아니다: 관절마다 따로 보니 2026-11-29 둘째 실물 조그에서 J1이 15번 가운데 6번 오갔다고 냈는데, 모든 목표가
    선 멈춤만 보면 11번 가운데 1번이었다. 이름은 `<단계> <시각>s`(그 관절이 선 때)다."""
    references = [s.reference for s in servos.values()]

    def changed(n: int) -> bool:
        return any(r[n] != r[n - 1] for r in references)

    n = segment.start + 30
    while n < segment.end:
        # n: 팔 전체가 선 첫 박자 (바로 앞 박자에 어느 목표가 바뀌었다)
        if not changed(n - 1) or changed(n):
            n += 1
            continue
        quiet = n
        while quiet < segment.end and not changed(quiet) and t[quiet] - t[n] <= STOP_S:
            quiet += 1
        if t[quiet - 1] - t[n] >= JOG_STILL_S:
            for name, s in servos.items():
                r = s.reference
                # 이 관절의 목표가 마지막으로 바뀐 박자 (팔이 서기 JOG_GRACE_S 앞까지)
                last = n - 1
                while (
                    last > segment.start
                    and r[last] == r[last - 1]
                    and t[n] - t[last] <= JOG_GRACE_S
                ):
                    last -= 1
                k = last + 1  # 이 관절의 목표가 선 첫 박자
                if r[last] == r[last - 1] or k - 30 < segment.start:
                    continue  # 그 앞에 서 있었다
                if abs(r[k - 1] - r[k - 30]) < MOVED_STEPS:
                    continue
                label = f"{segment.label} {t[k]:.1f}s"
                note_settling(
                    metrics[name], label, t, errors[name], s.position, k - 1, list(range(k, quiet))
                )
        n = quiet + 1


def seconds_text(value: float) -> str:
    return f"{value:.2f}초" if value != float("inf") else f"{STOP_S:g}초 넘음"


def windows(t: list[float], first: int, last: int) -> list[tuple[int, int]]:
    """[first, last] 안의 1초 창들 [i, j). 끝을 넘는 마지막 창은 버린다."""
    out: list[tuple[int, int]] = []
    i = first
    while i <= last:
        j = i
        while j <= last and t[j] - t[i] < WINDOW_S - 1e-9:
            j += 1
        if j > last:
            break
        out.append((i, j))
        i = j
    return out


def start_of_motion(t: list[float], s: Series, first: int, last: int) -> tuple[int, int] | None:
    """(목표가 움직이기 시작한 박자, 읽은 위치가 START_STEPS칸 움직인 박자). 못 찾으면 None."""
    begin = next(
        (k for k in range(first, last + 1) if abs(s.reference[k] - s.reference[first]) >= 1), None
    )
    if begin is None:
        return None
    go = next(
        (
            k
            for k in range(begin, last + 1)
            if abs(s.position[k] - s.position[begin]) >= START_STEPS
        ),
        None,
    )
    return None if go is None else (begin, go)


def steady_part(t: list[float], s: Series, first: int, last: int, go: int) -> range | None:
    """고르게 가는 구간 [a, b): 출발하고 STEADY_AFTER_S 뒤부터, 목표 속도(앞뒤 STEADY_HALF_S 동안 간 양)가 이
    움직이기에서 가장 큰 속도의 STEADY_SHARE 넘는 첫 박자와 마지막 박자 사이. 1초보다 짧으면 None.

    목표도 칸 단위라 한 박자 속도는 들쭉날쭉해서 0.5초 동안 간 양으로 본다."""
    ref = s.reference
    speeds: dict[int, float] = {}
    for k in range(first, last + 1):
        i = next((j for j in range(k, first - 1, -1) if t[k] - t[j] >= STEADY_HALF_S), None)
        j = next((j for j in range(k, last + 1) if t[j] - t[k] >= STEADY_HALF_S), None)
        if i is not None and j is not None:
            speeds[k] = abs(ref[j] - ref[i]) / (t[j] - t[i])
    if not speeds:
        return None
    peak = max(speeds.values())
    fast = [
        k for k, v in speeds.items() if v >= STEADY_SHARE * peak and t[k] - t[go] >= STEADY_AFTER_S
    ]
    if not fast or t[fast[-1]] - t[fast[0]] < WINDOW_S - 1e-9:
        return None
    return range(fast[0], fast[-1] + 1)


def count_stalls(s: Series, part: range) -> int:
    """섰다 뛰기: 고르게 가는 동안 읽은 위치가 STALL_TICKS박자 넘게 그대로인 채 목표가 STALL_STEPS칸 넘게 간 번수."""
    count = 0
    k = part.start
    while k < part.stop:
        j = k
        while j + 1 < part.stop and s.position[j + 1] == s.position[k]:
            j += 1
        if j - k + 1 >= STALL_TICKS and abs(s.reference[j] - s.reference[k]) >= STALL_STEPS:
            count += 1
        k = j + 1
    return count


def judge_motion(
    t: list[float],
    s: Series,
    e: list[int],
    average: list[float],
    m: JointMetrics,
    speed: float,
    first: int,
    last: int,
) -> None:
    """관절 하나만 움직인 움직이기의 출발 지연과 고르게 가는 구간의 떨림을 m에 더한다."""
    start = start_of_motion(t, s, first, last)
    if start is None:
        return
    begin, go = start
    m.start_delays.setdefault(speed, []).append(t[go] - t[begin])
    part = steady_part(t, s, first, last, go)
    if part is None:
        return
    residual = [e[k] - average[k] for k in part]
    m.judder_std.setdefault(speed, []).append(statistics.pstdev(residual))
    found = shake(t, s.position, part)
    if found is not None:
        m.shakes.setdefault(speed, []).append(found)
    m.steady_s[speed] = m.steady_s.get(speed, 0.0) + t[part[-1]] - t[part[0]]
    m.stalls[speed] = m.stalls.get(speed, 0) + count_stalls(s, part)
    for i, j in windows(t, part.start, part.stop - 1):
        piece = [e[k] - average[k] for k in range(i, j)]
        m.judder.setdefault(speed, []).append(max(piece) - min(piece))


def step_speed(record: Record, segment: Segment) -> float | None:
    """움직이기 단계의 빠르기 [°/s]: 단계의 speed_percent, 없으면 순서의 것. 서비스 기록은 구간의 빠르기다 (관절
    하나의 빠르기로 나타낼 수 없으면 None)."""
    if segment.label in record.speeds:
        return record.speeds[segment.label]
    percent = record.script_speed
    if segment.number is not None and segment.number <= len(record.script_steps):
        percent = float(record.script_steps[segment.number - 1].get("speed_percent", percent))
    return round(percent / 100.0 * record.max_speed_deg_s, 2)


def analyze(record: Record) -> dict[str, JointMetrics]:
    metrics = {name: JointMetrics() for name in record.servos}
    t, modes = record.t, record.modes
    errors = {
        name: [p - r for p, r in zip(s.position, s.reference, strict=True)]
        for name, s in record.servos.items()
    }
    averages = {name: moving_average(e, AVERAGE_HALF) for name, e in errors.items()}
    parts = segments(record.labels)
    for segment in parts:
        rows = range(segment.start, segment.end)
        if segment.kind in MOVE_KINDS:
            moving = [k for k in rows if modes[k] == MOVING]
            if not moving:
                continue
            first, last = moving[0], moving[-1]
            moved = [
                name
                for name, s in record.servos.items()
                if name != GRIPPER
                and abs(s.reference[segment.end - 1] - s.reference[segment.start]) >= MOVED_STEPS
            ]
            speed = step_speed(record, segment)
            for name in moved:
                s, e, m = record.servos[name], errors[name], metrics[name]
                m.lag_all = max(m.lag_all, max(abs(e[k]) for k in moving))
                if len(moved) == 1 and speed is not None:
                    m.lag.setdefault(speed, []).extend(abs(e[k]) for k in moving)
                    m.load_moving.extend(abs(s.load[k]) for k in moving)
                    judge_motion(t, s, e, averages[name], m, speed, first, last)
                # 넘침: 움직임이 끝난 뒤 버티는 동안 (다음 움직임이 시작하기 전, STOP_S까지)
                way = 1 if s.reference[last] > s.reference[segment.start] else -1
                stop = []
                k = last + 1
                while k < len(t) and modes[k] == HOLDING and t[k] - t[last] <= STOP_S:
                    stop.append(k)
                    k += 1
                note_settling(m, segment.label, t, e, s.position, last, stop)
                if not stop:
                    continue
                returned = late_return(t, e, way, last, stop)
                if returned is not None:
                    m.late_returns.append((segment.label, returned))
                peak = lasting_peak([e[k] * way for k in stop])
                settled = [k for k in stop if t[k] - t[last] >= SETTLE_S]
                # 자리 잡은 뒤를 볼 만큼 버티지 않았으면 처짐을 가르지 못해 목표를 넘은 양 그대로다
                rest = (
                    0.0
                    if len(settled) * 2 < len(stop) or not settled
                    else statistics.median(e[k] * way for k in settled)
                )
                m.overshoots.append((segment.label, max(0.0, peak - max(rest, 0.0))))
        elif segment.kind == "hold":
            settled = [
                k for k in rows if modes[k] == HOLDING and t[k] - t[segment.start] >= SETTLE_S
            ]
            if not settled or t[settled[-1]] - t[settled[0]] < WINDOW_S - 0.05:
                continue
            for name, s in record.servos.items():
                if name == GRIPPER:
                    continue  # 쥔 짐에 막혀 목표 앞에 선 것은 처짐이 아니다
                e = errors[name]
                # + 0.0: 처짐이 0이면 방향을 곱해도 -0이 아니게
                sag = statistics.median(e[k] for k in settled) * s.direction + 0.0
                hunting = back_and_forth([e[k] for k in settled])
                metrics[name].holds.append((segment.label, float(sag), hunting))
                metrics[name].load_holding.extend(abs(s.load[k]) for k in settled)
        elif segment.kind == "jog":
            arm = {name: s for name, s in record.servos.items() if name != GRIPPER}
            jog_stops(metrics, segment, t, errors, arm)
    for name, s in record.servos.items():
        temperature = s.temperature
        if len(temperature) >= READING_ROWS:
            medians = [
                statistics.median(temperature[i : i + READING_ROWS])
                for i in range(0, len(temperature) - READING_ROWS + 1, READING_ROWS)
            ]
            metrics[name].temperature = (
                float(statistics.median(temperature[:READING_ROWS])),
                float(statistics.median(temperature[-READING_ROWS:])),
                float(max(medians)),
            )
        metrics[name].load_peak = max((abs(v) for v in s.load), default=0)
    return metrics


# 보이기


def verdict(value: float, limit: float) -> str:
    return "통과" if value <= limit + 1e-9 else "넘음"


def steps_text(value: float) -> str:
    return f"{value:.1f}칸 ({value * STEP_DEG:.2f}°)"


def speed_text(speed: float) -> str:
    return f"{speed:g}°/s"


def trial_text(meta: dict[str, Any]) -> str:
    """기록의 시험 값 (--trial): 쓰기 전 → 쓴 값. 없으면 지금 설정."""
    trial = meta.get("trial") or {}
    parts: list[str] = []
    written = trial.get("written") or {}
    asked = trial.get("asked") or {}
    if written:
        for joint, values in written.items():
            changes = ", ".join(f"{k} {v['before']}→{v['trial']}" for k, v in values.items())
            parts.append(f"{joint} {changes}")
    else:
        for joint, values in (asked.get("servos") or {}).items():
            parts.append(f"{joint} " + ", ".join(f"{k} {v}" for k, v in values.items()))
    gain = asked.get("sag_gain_per_s")
    if gain is not None:
        parts.append(f"처짐 보정 이득 {gain:g}/s")
    lead = asked.get("lead_s")
    if lead is not None:
        parts.append(f"목표 앞당김 {lead:g} s")
    if trial.get("restored") not in (None, True):
        parts.append(f"되돌리지 못했다: {trial['restored']}")
    return " | ".join(parts) if parts else NO_TRIAL


def setting_text(record: Record) -> str:
    """견주기 머리말의 설정: 실행 명령의 시험 값과, trial 단계로 나눈 조각이면 그 단계의 시험 값."""
    text = trial_text(record.meta)
    if not record.setting:
        return text
    return record.setting if text == NO_TRIAL else f"{text} | {record.setting}"


def servo_values_text(meta: dict[str, Any]) -> str:
    values = meta.get("servo_values") or {}
    parts = []
    for joint, v in values.items():
        if "error" in v:
            parts.append(f"{joint} 못 읽음")
        else:
            friction = ""
            if "min_starting_torque" in v:
                friction = (
                    f" 기동{v.get('min_starting_torque')} "
                    f"불감대{v.get('dead_zone_positive')}/{v.get('dead_zone_negative')}"
                )
            parts.append(
                f"{joint} P{v.get('p_gain')} D{v.get('d_gain')} I{v.get('i_gain')}{friction} "
                f"가속{v.get('acceleration')}"
            )
    return " | ".join(parts)


def report(record: Record, metrics: dict[str, JointMetrics]) -> list[str]:
    meta = record.meta
    lines = [
        f"== {record.folder.name}: {meta.get('script_name', '?')} (끝: {meta.get('end', '?')})",
        f"   시험 값: {trial_text(meta)}",
    ]
    if record.setting:
        lines.append(f"   {record.setting}")
    servo_values = servo_values_text(meta)
    if servo_values:
        lines.append(f"   서보 값(시험 값을 쓰기 전): {servo_values}")
    if not record.has_target:
        lines.append("   목표: goal 칸 (target 칸이 없는 기록)")
    lines.append(
        f"   기준: 떨림(고른 구간의 표준편차) {LIMITS['judder']:g}칸과 섰다 뛰기 없음, 처짐 "
        f"{LIMITS['sag']:g}칸, 헌팅 {LIMITS['hunting']:g}칸, 넘침 {LIMITS['overshoot']:g}칸 안 "
        f"(한 칸 {STEP_DEG:.3f}°)"
    )
    for name, m in metrics.items():
        lines.append(name)
        for speed, stds in sorted(m.judder_std.items()):
            worst = max(stds)
            stalls = m.stalls.get(speed, 0)
            widths = m.judder.get(speed, [])
            judged = (
                "통과"
                if worst <= LIMITS["judder"] + 1e-9 and stalls <= LIMITS["stalls"]
                else "넘음"
            )
            lines.append(
                f"  떨림 {speed_text(speed)}: 고른 구간 {len(stds)}번 {m.steady_s.get(speed, 0.0):.1f}초, "
                f"표준편차 가장 큰 {worst:.2f}칸, 1초 폭 가장 큰 {max(widths, default=0.0):.1f}칸, "
                f"섰다 뛰기 {stalls}번 {judged}"
            )
        for speed, found in sorted(m.shakes.items()):
            sizes = [size for _, size in found]
            hz = statistics.median(hz for hz, _ in found)
            lines.append(
                f"  흔들림 {speed_text(speed)}: {len(found)}번, 크기 가운데 "
                f"{statistics.median(sizes):.2f}칸 ({hz:.1f} Hz), 가장 큰 {max(sizes):.2f}칸"
            )
        for speed, delays in sorted(m.start_delays.items()):
            lines.append(
                f"  출발 지연 {speed_text(speed)}: 가운데 {statistics.median(delays):.2f}초, "
                f"가장 큰 {max(delays):.2f}초"
            )
        for speed, lags in sorted(m.lag.items()):
            if lags:
                lines.append(
                    f"  뒤처짐 {speed_text(speed)}: 가운데 {statistics.median(lags) * STEP_DEG:.2f}°, "
                    f"가장 큰 {max(lags) * STEP_DEG:.2f}°"
                )
        if m.lag_all:
            lines.append(f"  뒤처짐 (모든 움직이기): 가장 큰 {m.lag_all * STEP_DEG:.2f}°")
        if m.holds:
            sag = max(m.holds, key=lambda hold: abs(hold[1]))
            hunting = max(hold[2] for hold in m.holds)
            each = ", ".join(f"{label} {value * STEP_DEG:+.2f}°" for label, value, _ in m.holds)
            lines.append(
                f"  처짐: 버티기 {len(m.holds)}번, 가장 큰 {sag[1] * STEP_DEG:+.2f}° "
                f"({abs(sag[1]):.1f}칸) {verdict(abs(sag[1]), LIMITS['sag'])} [{each}]"
            )
            lines.append(f"  헌팅: 가장 큰 {hunting:.0f}칸 {verdict(hunting, LIMITS['hunting'])}")
        if m.overshoots:
            worst = max(value for _, value in m.overshoots)
            lines.append(
                f"  넘침: {len(m.overshoots)}번, 가장 큰 {worst:.1f}칸 "
                f"{verdict(worst, LIMITS['overshoot'])}"
            )
        if m.late_returns:
            values = [value for _, value in m.late_returns]
            never = sum(1 for value in values if value == float("inf"))
            back = [value for value in values if value != float("inf")]
            latest = f", 가장 늦은 {max(back):.2f}초" if back else ""
            lines.append(
                f"  지나쳐 선 뒤 돌아오기: {len(values)}번{latest}"
                + (f" (버티는 동안 못 돌아온 것 {never}번)" if never else "")
            )
        if m.settles:
            values = [value for _, value in m.settles]
            never = sum(1 for value in values if value == float("inf"))
            lines.append(
                f"  자리 잡기: {len(values)}번, 가운데 {seconds_text(statistics.median(values))}, "
                f"가장 긴 {seconds_text(max(values))}"
                + (f" ({STOP_S:g}초 안에 못 든 것 {never}번)" if never else "")
            )
        if m.stop_turns:
            counts = [count for _, count in m.stop_turns]
            lines.append(
                f"  멈춘 뒤 1초 안 오감: {len(counts)}번 가운데 오간 것 "
                f"{sum(1 for c in counts if c)}번, 가장 많은 {max(counts)}번"
            )
        parts = []
        if m.temperature:
            start, end, peak = m.temperature
            parts.append(f"온도 {start:.0f} → {end:.0f} °C (1초 가운데 값의 가장 큰 것 {peak:.0f})")
        loads = []
        if m.load_moving:
            loads.append(f"움직일 때 {statistics.fmean(m.load_moving) / 10:.1f}%")
        if m.load_holding:
            loads.append(f"버틸 때 {statistics.fmean(m.load_holding) / 10:.1f}%")
        loads.append(f"가장 큰 {m.load_peak / 10:.1f}%")
        parts.append("부하: " + ", ".join(loads))
        lines.append("  " + " | ".join(parts))
    return lines


def summary(m: JointMetrics) -> dict[str, Any]:
    """견주기와 JSON에 쓰는 관절 하나의 값 (칸, 처짐은 °도 같이)."""
    out: dict[str, Any] = {
        "judder_std_max": {str(s): max(v) for s, v in sorted(m.judder_std.items()) if v},
        "stalls": {str(s): m.stalls.get(s, 0) for s in sorted(m.judder_std)},
        "judder_max": {str(s): max(w) for s, w in sorted(m.judder.items()) if w},
        "start_delay_max_s": {str(s): max(v) for s, v in sorted(m.start_delays.items()) if v},
        "lag_max_deg": {str(s): max(v) * STEP_DEG for s, v in sorted(m.lag.items()) if v},
        "lag_all_max_deg": m.lag_all * STEP_DEG,
        "holds": [{"step": label, "sag": sag, "hunting": hunt} for label, sag, hunt in m.holds],
        "overshoots": [{"step": label, "overshoot": value} for label, value in m.overshoots],
        "shake_size": {
            str(s): statistics.median(size for _, size in v) for s, v in sorted(m.shakes.items())
        },
        "shake_hz": {
            str(s): statistics.median(hz for hz, _ in v) for s, v in sorted(m.shakes.items())
        },
        "load_peak_percent": m.load_peak / 10,
    }
    if m.late_returns:
        # 버티는 동안 못 돌아온 것(inf)은 JSON에 null로 쓴다
        out["late_returns"] = [
            {"step": label, "seconds": None if value == float("inf") else value}
            for label, value in m.late_returns
        ]
        out["late_return_never"] = sum(1 for _, value in m.late_returns if value == float("inf"))
        back = [value for _, value in m.late_returns if value != float("inf")]
        if back:
            out["late_return_max_s"] = max(back)
    if m.holds:
        out["sag_max"] = max((abs(sag) for _, sag, _ in m.holds), default=0.0)
        out["hunting_max"] = max(hunt for _, _, hunt in m.holds)
    if m.overshoots:
        out["overshoot_max"] = max(value for _, value in m.overshoots)
    if m.settles:
        values = [value for _, value in m.settles]
        # STOP_S 안에 못 든 것(inf)은 JSON에 null로 쓴다
        finite = lambda value: None if value == float("inf") else value  # noqa: E731
        out["settles"] = [{"step": label, "seconds": finite(value)} for label, value in m.settles]
        out["settle_median_s"] = finite(statistics.median(values))
        out["settle_max_s"] = finite(max(values))
    if m.stop_turns:
        out["stop_turns_max"] = max(count for _, count in m.stop_turns)
    if m.temperature:
        start, end, peak = m.temperature
        out["temperature_c"] = {"start": start, "end": end, "peak": peak}
    if m.load_moving:
        out["load_moving_percent"] = statistics.fmean(m.load_moving) / 10
    if m.load_holding:
        out["load_holding_percent"] = statistics.fmean(m.load_holding) / 10
    return out


def compare(records: list[Record], summaries: list[dict[str, dict[str, Any]]]) -> list[str]:
    """첫 기록을 기준으로 관절마다 지표를 한 줄에 견준다."""
    lines = ["== 견주기 (R1이 기준)"]
    for k, record in enumerate(records, 1):
        lines.append(f"R{k} {record.folder.name}: {setting_text(record)}")
    names: list[str] = []
    for found in summaries:
        names.extend(name for name in found if name not in names)

    def row(name: str, title: str, cell: Callable[[dict[str, Any]], str | None]) -> None:
        cells = []
        for k, found in enumerate(summaries, 1):
            value = cell(found[name]) if name in found else None
            cells.append(f"R{k} {'-' if value is None else value}")
        if any(not c.endswith(" -") for c in cells):
            lines.append(f"{name} {title}: " + " | ".join(cells))

    def judged(key: str, limit: float, digits: int) -> Callable[[dict[str, Any]], str | None]:
        def cell(v: dict[str, Any]) -> str | None:
            return f"{v[key]:.{digits}f}칸 {verdict(v[key], limit)}" if key in v else None

        return cell

    def per_speed(
        key: str, speed: str, text: str, limit: float | None = None
    ) -> Callable[[dict[str, Any]], str | None]:
        def cell(v: dict[str, Any]) -> str | None:
            value = v[key].get(speed)
            if value is None:
                return None
            shown = text.format(value)
            return shown if limit is None else f"{shown} {verdict(value, limit)}"

        return cell

    for name in names:
        speeds = sorted(
            {
                s
                for found in summaries
                if name in found
                for key in ("judder_std_max", "start_delay_max_s", "lag_max_deg")
                for s in found[name][key]
            },
            key=float,
        )
        for speed in speeds:
            judder = per_speed("judder_std_max", speed, "{:.2f}칸", LIMITS["judder"])
            row(name, f"떨림 표준편차 가장 큰 {float(speed):g}°/s", judder)
        for speed in speeds:
            stalls = per_speed("stalls", speed, "{:.0f}번", LIMITS["stalls"])
            row(name, f"섰다 뛰기 {float(speed):g}°/s", stalls)
        for speed in speeds:
            size = per_speed("shake_size", speed, "{:.2f}칸")
            row(name, f"흔들림 크기 가운데 {float(speed):g}°/s", size)
        for speed in speeds:
            delay = per_speed("start_delay_max_s", speed, "{:.2f}초")
            row(name, f"출발 지연 가장 큰 {float(speed):g}°/s", delay)
        for speed in speeds:
            lag = per_speed("lag_max_deg", speed, "{:.2f}°")
            row(name, f"뒤처짐 가장 큰 {float(speed):g}°/s", lag)
        row(
            name,
            "뒤처짐 가장 큰 (모든 움직이기)",
            lambda v: f"{v['lag_all_max_deg']:.2f}°" if v["lag_all_max_deg"] else None,
        )
        row(name, "처짐 가장 큰", judged("sag_max", LIMITS["sag"], 1))
        row(name, "헌팅 가장 큰", judged("hunting_max", LIMITS["hunting"], 0))
        row(name, "넘침 가장 큰", judged("overshoot_max", LIMITS["overshoot"], 1))
        row(
            name,
            "지나쳐 선 뒤 돌아오기",
            lambda v: (
                f"{len(v['late_returns'])}번, 가장 늦은 {v.get('late_return_max_s', 0.0):.2f}초, "
                f"못 돌아온 것 {v['late_return_never']}번"
                if "late_returns" in v
                else None
            ),
        )

        def settle(key: str) -> Callable[[dict[str, Any]], str | None]:
            def cell(v: dict[str, Any]) -> str | None:
                if key not in v:
                    return None
                return seconds_text(float("inf") if v[key] is None else v[key])

            return cell

        row(name, "자리 잡기 가운데", settle("settle_median_s"))
        row(name, "자리 잡기 가장 긴", settle("settle_max_s"))
        row(
            name,
            "멈춘 뒤 오감 가장 많은",
            lambda v: f"{v['stop_turns_max']}번" if "stop_turns_max" in v else None,
        )
        row(
            name,
            "온도 오름",
            lambda v: (
                f"{v['temperature_c']['end'] - v['temperature_c']['start']:+.0f} °C"
                if "temperature_c" in v
                else None
            ),
        )
        row(
            name,
            "부하 움직일 때",
            lambda v: f"{v['load_moving_percent']:.1f}%" if "load_moving_percent" in v else None,
        )
        row(
            name,
            "부하 버틸 때",
            lambda v: f"{v['load_holding_percent']:.1f}%" if "load_holding_percent" in v else None,
        )
        row(name, "부하 가장 큰", lambda v: f"{v['load_peak_percent']:.1f}%")
    return lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="실행 기록의 떨림·처짐 지표 (0042)")
    parser.add_argument(
        "records",
        nargs="+",
        type=Path,
        help="records/run/의 기록 폴더, records/controller/의 서비스 기록 폴더나 그 MCAP 파일",
    )
    parser.add_argument("--json", type=Path, help="지표를 이 파일에 JSON으로 쓴다")
    args = parser.parse_args(argv)
    records = [part for folder in args.records for part in split_by_trials(load_record(folder))]
    summaries: list[dict[str, dict[str, Any]]] = []
    lines: list[str] = []
    for record in records:
        metrics = analyze(record)
        lines.extend(report(record, metrics))
        summaries.append({name: summary(m) for name, m in metrics.items()})
    if len(records) > 1:
        lines.extend(compare(records, summaries))
    print("\n".join(lines))
    if args.json:
        found = {
            record.folder.name: {
                "script_name": record.meta.get("script_name"),
                "trial": record.meta.get("trial"),
                "servo_values": record.meta.get("servo_values"),
                "joints": summary_of,
            }
            for record, summary_of in zip(records, summaries, strict=True)
        }
        args.json.write_text(json.dumps(found, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
