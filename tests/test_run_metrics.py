"""tools/run_metrics.py 검사 (docs/decisions/0042의 지표): 값을 아는 가짜 실행 기록을 만들어 지표마다 본다."""

import csv
import json
import math
from pathlib import Path

import pytest

from tools import run_metrics as rm

SCRIPT = """name = "t"
joints = ["j1", "j2"]
speed_percent = 50
[[steps]]
move = { j1 = 20.0 }
speed_percent = 25
[[steps]]
hold_s = 5
[[steps]]
move = { j1 = 0.0, j2 = 10.0 }
[[steps]]
hold_s = 3
"""
ROBOT = """[run_loop]
max_speed_deg_s = 30
[joints.j1]
direction = -1
[joints.j2]
direction = 1
"""
START = 2048
MOVING_ROWS = 450  # 4.5초: 떨림 1초 창 넷
RISE = 255  # j1이 오르는 칸 수 (85칸/s, 약 7.5°/s)
TOP = START + RISE


def _square(k: int) -> int:
    """주기 20박자(5 Hz)의 ±1칸 떨림."""
    return 1 if (k // 10) % 2 == 0 else -1


def _rows() -> list[dict[str, int | float | str]]:
    """박자마다 (단계, mode, j1·j2 목표·위치·부하·온도). 목표는 실행 루프가 그 박자에 노린 자리다."""
    rows: list[dict[str, int | float | str]] = []

    def add(
        step: str, mode: int, target1: int, position1: int, target2: int, position2: int, load1: int
    ) -> None:
        k = len(rows)
        rows.append(
            {
                "step": step,
                "mode": mode,
                "j1_target": target1,
                "j1_position": position1,
                "j1_load": load1,
                "j1_temperature": 76 if k % 50 == 7 else (30 if k < 900 else 32),
                "j2_target": target2,
                "j2_position": position2,
                "j2_load": 0,
                "j2_temperature": 30,
            }
        )

    # 1-move: j1만 오른다. 읽은 위치는 지난 박자의 목표보다 10칸 뒤에서 ±1칸 떤다
    add("1-move", 0, START, START, START, START, 0)
    add("1-move", 0, START, START, START, START, 0)
    previous = START
    for n in range(MOVING_ROWS):
        target = START + round(RISE * (n + 1) / MOVING_ROWS)
        add("1-move", 1, target, previous - 10 + _square(len(rows)), START, START, -100)
        previous = target
    add("1-move", 0, TOP, TOP - 4, START, START, 50)
    # 2-hold 5초: 0.3초 동안 3칸 넘어갔다가(그 사이 한 박자는 7칸으로 튄다) 1칸 모자란 자리에 선다. 일곱 박자마다 한
    # 칸 오가고(헌팅 1칸), 한 박자씩 두 번은 3칸 아래로 튀어 읽힌다
    for n in range(500):
        if n < 30:
            position = TOP + (7 if n == 10 else 3)
        elif n in (200, 300):
            position = TOP - 4
        else:
            position = TOP - 1 + (1 if n % 7 == 0 else 0)
        add("2-hold", 0, TOP, position, START, START, 300 if n == 100 else 50)
    # 3-move: 두 관절을 같이 움직인다 (떨림은 재지 않고, 모든 움직이기의 뒤처짐에만 든다)
    previous1, previous2 = TOP, START
    for n in range(200):
        target1 = TOP - round(RISE * (n + 1) / 200)
        target2 = START + round(114 * (n + 1) / 200)
        add("3-move", 1, target1, previous1 + 20, target2, previous2 - 5, -100)
        previous1, previous2 = target1, target2
    add("3-move", 0, START, START, START + 114, START + 114, 0)
    for _ in range(300):
        add("4-hold", 0, START, START, START + 114, START + 114, 0)
    return rows


def _write(folder: Path, with_target: bool = True, trial: dict | None = None) -> Path:
    folder.mkdir(parents=True)
    rows = _rows()
    names = [
        "goal",
        "position",
        "speed",
        "load",
        "temperature",
        "voltage",
        "current",
        "status",
        "torque",
    ]
    if with_target:
        names.append("target")
    header = ["t_s", "step", "mode", "wake_us", "tick_us"]
    for joint in ("j1", "j2"):
        header += [f"{joint}_{name}" for name in names]
    with (folder / "samples.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        last = {"j1": START, "j2": START}
        for k, row in enumerate(rows):
            line: list[object] = [f"{(k + 1) * 0.01:.3f}", row["step"], row["mode"], 10, 2000]
            for joint in ("j1", "j2"):
                # 서보에서 읽은 목표는 지난 박자에 쓴 것이다
                values = {
                    "goal": last[joint],
                    "position": row[f"{joint}_position"],
                    "speed": 0,
                    "load": row[f"{joint}_load"],
                    "temperature": row[f"{joint}_temperature"],
                    "voltage": 120,
                    "current": 0,
                    "status": 0,
                    "torque": 1,
                    "target": row[f"{joint}_target"],
                }
                line += [values[name] for name in names]
                last[joint] = int(row[f"{joint}_target"])
            writer.writerow(line)
    meta = {
        "kind": "run",
        "script_name": "시험",
        "script": SCRIPT,
        "robot_toml": ROBOT,
        "joints": ["j1", "j2"],
        "end": "done",
        "trial": trial,
        "servo_values": {
            "j1": {"p_gain": 32, "d_gain": 32, "i_gain": 0, "acceleration": 11},
            "j2": {"p_gain": 32, "d_gain": 32, "i_gain": 0, "acceleration": 11},
        },
    }
    (folder / "meta.json").write_text(json.dumps(meta, ensure_ascii=False), encoding="utf-8")
    return folder


SERVO_FIELDS = [
    "goal",
    "position",
    "speed",
    "load",
    "temperature",
    "voltage",
    "current",
    "status",
    "torque",
    "target",
]


def _write_service(folder: Path) -> Path:
    """같은 박자들을 컨트롤러 서비스의 기록(MCAP, 0047의 6)으로 쓴다: 관절 값은 박자마다 값마다 배열이고, 단계 1과
    3의 움직이기는 구간이다 (그 사이와 뒤는 구간 밖에서 선 동안이라 버티기다). 앞에 꺼짐의 관절 값을 하나 둔다."""
    from mcap.writer import CompressionType, Writer

    folder.mkdir(parents=True)
    rows = _rows()
    with (folder / "001.mcap").open("wb") as f:
        writer = Writer(f, compression=CompressionType.ZSTD)
        writer.start()
        writer.add_metadata("service", {"backend": "sim", "host": "시험"})
        writer.add_metadata("settings", {"robot_toml": ROBOT})
        joints = writer.register_channel(rm.JOINTS_TOPIC, "json", 0)
        spans = writer.register_channel(rm.SEGMENTS_TOPIC, "json", 0)

        def put(channel: int, t: float, body: dict[str, object]) -> None:
            ns = round(t * 1e9)
            writer.add_message(channel, ns, json.dumps(body).encode(), ns)

        put(joints, 0.0, {"t": 0.0, "mode": None, "names": ["j1"], "position": [7], "target": [7]})
        last = {"j1": START, "j2": START}
        for k, row in enumerate(rows):
            body: dict[str, object] = {
                "t": round((k + 1) * 0.01, 6),
                "mode": row["mode"],
                "wake_us": 10,
                "tick_us": 2000,
                "names": ["j1", "j2"],
            }
            values = {name: [] for name in SERVO_FIELDS}
            for joint in ("j1", "j2"):
                found = {
                    "goal": last[joint],
                    "position": row[f"{joint}_position"],
                    "speed": 0,
                    "load": row[f"{joint}_load"],
                    "temperature": row[f"{joint}_temperature"],
                    "voltage": 120,
                    "current": 0,
                    "status": 0,
                    "torque": 1,
                    "target": row[f"{joint}_target"],
                }
                for name in SERVO_FIELDS:
                    values[name].append(found[name])
                last[joint] = int(row[f"{joint}_target"])
            body.update(values)
            put(joints, (k + 1) * 0.01, body)
        labels = [str(row["step"]) for row in rows]
        for number, percent in ((1, 25.0), (3, 50.0)):
            first = labels.index(f"{number}-move")
            end = first + labels.count(f"{number}-move")
            start_t, end_t = round((first + 1) * 0.01, 6), round((end + 1) * 0.01, 6)
            put(
                spans,
                end_t,
                {
                    "kind": "move",
                    "start": start_t,
                    "end": end_t,
                    "ending": "done",
                    "session": 1,
                    "id": number,
                    "speed_percent": percent,
                },
            )
        writer.add_metadata("summary", {"end": "서비스가 끝났다"})
        writer.finish()
    return folder


def test_service_records_give_the_same_metrics(tmp_path: Path) -> None:
    """서비스 기록의 구간을 단계로 읽으면 같은 박자의 실행 기록과 지표가 같다 (꺼짐의 관절 값은 뺀다)."""
    service = rm.load_record(_write_service(tmp_path / "2026-11-30_120000_serve-pc"))
    run = rm.load_record(_write(tmp_path / "run"))
    assert service.labels == run.labels
    assert service.speeds == {"1-move": 7.5, "3-move": 15.0}
    assert service.t == pytest.approx(run.t)
    service_metrics, run_metrics = rm.analyze(service), rm.analyze(run)
    for name in ("j1", "j2"):
        assert rm.summary(service_metrics[name]) == rm.summary(run_metrics[name]), name
    text = "\n".join(rm.report(service, service_metrics))
    assert "== 2026-11-30_120000_serve-pc: 서비스 (sim, 시험) (끝: 서비스가 끝났다)" in text
    # 파일 하나만 줘도 읽는다
    single = rm.load_record(tmp_path / "2026-11-30_120000_serve-pc" / "001.mcap")
    assert single.labels == run.labels


def test_metrics_of_a_known_record(tmp_path: Path) -> None:
    record = rm.load_record(_write(tmp_path / "run"))
    assert record.has_target
    metrics = rm.analyze(record)
    j1, j2 = metrics["j1"], metrics["j2"]
    # 떨림: 빠르기는 단계의 speed_percent(25 %) × 30°/s. 고른 구간은 출발하고 0.5초 뒤부터 목표 속도가 가장 큰
    # 속도의 90 % 넘는 동안이다 (4.5초 움직임에서 3.7초). ±1칸 네모 떨림(주기 20박자)에서 0.2초(21박자) 평균을 빼면
    # ±(1 + 1/21)칸이 남는다: 표준편차 22/21칸, 1초 창의 폭 2 + 2/21칸
    assert j1.judder_std == {7.5: [pytest.approx(22 / 21, abs=1e-3)]}
    assert j1.steady_s[7.5] == pytest.approx(3.68, abs=0.02)
    assert j1.judder[7.5] == pytest.approx([2 + 2 / 21] * 3, abs=1e-6)
    # 위치가 거의 박자마다 바뀌어 섰다 뛰기는 없다. 출발 지연: 목표가 움직인 뒤 위치가 2칸 가기까지 4박자
    assert j1.stalls == {7.5: 0}
    assert j1.start_delays == {7.5: [pytest.approx(0.04, abs=1e-9)]}
    assert j2.judder == {}, "j2는 혼자 움직이지 않았다"
    # 뒤처짐: 10칸 뒤에서 ±1칸
    assert max(j1.lag[7.5]) == 11
    assert j1.lag_all == 20, "같이 움직인 이동에서 20칸"
    assert j2.lag_all == 5
    # 처짐: 1칸 모자라고, j1은 방향이 -1이라 관절 각으로는 +1칸. 헌팅은 튄 두 박자를 거르고 1칸
    label, sag, hunting = j1.holds[0]
    assert (label, sag, hunting) == ("2-hold", 1.0, 1.0)
    assert j2.holds[0][1:] == (0.0, 0.0)
    # 넘침: 3칸 넘어갔다 (한 박자 7칸은 거른다). 두 번째 움직이기는 곧바로 선다
    assert j1.overshoots[0] == ("1-move", 3.0)
    assert ("3-move", 0.0) in j1.overshoots
    # 흔들림: ±1칸 네모 떨림(5 Hz)의 첫 고조파는 4/π칸이다
    [(hz, size)] = j1.shakes[7.5]
    assert hz == pytest.approx(5.0)
    assert size == pytest.approx(4 / 3.141592653589793, rel=0.05)
    # 지나쳐 선 뒤 돌아오기: 3칸 넘어간 첫 움직이기는 멈추고 0.32초에 1칸 안으로 돌아왔다
    assert j1.late_returns == [("1-move", pytest.approx(0.32, abs=1e-6))]
    assert j2.late_returns == []
    # 자리 잡기: 첫 움직이기는 넘어갔다가 0.3초 뒤에 1칸 안에 든다 (마지막 움직인 박자에서 0.32초). 그동안 오른 뒤
    # 4칸 되돌아간 것이 한 번이고, 1칸 오르내림은 세지 않는다. 두 번째 움직이기는 다음 박자에 바로 든다
    assert [label for label, _ in j1.settles] == ["1-move", "3-move"]
    assert [value for _, value in j1.settles] == pytest.approx([0.32, 0.01], abs=1e-6)
    assert j1.stop_turns == [("1-move", 1), ("3-move", 0)]
    # 온도: 튄 76 °C는 거르고 30 → 32. 부하: 움직일 때 10 %, 버틸 때 5 %, 가장 큰 30 %
    assert j1.temperature == (30.0, 32.0, 32.0)
    assert sum(j1.load_moving) / len(j1.load_moving) == 100
    assert j1.load_peak == 300
    text = "\n".join(rm.report(record, metrics))
    for expected in [
        "떨림 7.5°/s: 고른 구간 1번 3.7초, 표준편차 가장 큰 1.05칸, 1초 폭 가장 큰 2.1칸, 섰다 뛰기 0번 넘음",
        "출발 지연 7.5°/s: 가운데 0.04초, 가장 큰 0.04초",
        "처짐: 버티기 2번, 가장 큰 +0.09° (1.0칸) 통과",
        "헌팅: 가장 큰 1칸 통과",
        "넘침: 2번, 가장 큰 3.0칸 넘음",
        "흔들림 7.5°/s: 1번, 크기 가운데 1.30칸 (5.0 Hz), 가장 큰 1.30칸",
        "지나쳐 선 뒤 돌아오기: 1번, 가장 늦은 0.32초",
        "자리 잡기: 2번,",
        "가장 긴 0.32초",
        "멈춘 뒤 1초 안 오감: 2번 가운데 오간 것 1번, 가장 많은 1번",
        "온도 30 → 32 °C",
        "시험 값: 없음 (지금 설정)",
        "서보 값(시험 값을 쓰기 전): j1 P32 D32 I0 가속11",
    ]:
        assert expected in text, f"{expected}:\n{text}"


def test_old_records_use_the_goal_column(tmp_path: Path) -> None:
    """target 칸이 없는 기록(2026-11-28까지)은 서보에서 읽은 목표로 같은 지표를 낸다 (처짐 보정이 꺼져 있었다)."""
    new = rm.analyze(rm.load_record(_write(tmp_path / "new")))
    old_record = rm.load_record(_write(tmp_path / "old", with_target=False))
    assert not old_record.has_target
    old = rm.analyze(old_record)
    for name in ("j1", "j2"):
        assert rm.summary(old[name]) == rm.summary(new[name]), name
    assert "goal 칸" in "\n".join(rm.report(old_record, old))


def test_runs_are_compared_against_the_first(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    trial = {
        "asked": {"servos": {"j1": {"p_gain": 48}}, "sag_gain_per_s": 2.0},
        "written": {"j1": {"p_gain": {"before": 32, "trial": 48}}},
        "restored": True,
    }
    base = _write(tmp_path / "base")
    tried = _write(tmp_path / "tried", trial=trial)
    out = tmp_path / "metrics.json"
    assert rm.main([str(base), str(tried), "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "== 견주기 (R1이 기준)" in text
    assert "R2 tried: j1 p_gain 32→48 | 처짐 보정 이득 2/s" in text
    assert "j1 떨림 표준편차 가장 큰 7.5°/s: R1 1.05칸 넘음 | R2 1.05칸 넘음" in text
    assert "j1 섰다 뛰기 7.5°/s: R1 0번 통과 | R2 0번 통과" in text
    assert "j1 출발 지연 가장 큰 7.5°/s: R1 0.04초 | R2 0.04초" in text
    assert "j1 처짐 가장 큰: R1 1.0칸 통과 | R2 1.0칸 통과" in text
    assert "j2 처짐 가장 큰: R1 0.0칸 통과" in text
    found = json.loads(out.read_text(encoding="utf-8"))
    assert found["tried"]["trial"]["written"]["j1"]["p_gain"]["trial"] == 48
    assert found["base"]["joints"]["j1"]["overshoot_max"] == 3.0


def test_turns_count_only_returns_beyond_the_threshold() -> None:
    # 6까지 오른 뒤 5칸 내려가고(한 번), 1에서 4칸 오른다(두 번). 1칸 오르내림은 세지 않는다
    assert rm.turns([0, 3, 6, 4, 1, 2, 5, 5]) == 2
    assert rm.turns([0, 1, 0, 1, 0, 1]) == 0
    assert rm.turns([10, 10, 10]) == 0


def test_jog_stops_are_found_where_the_target_rests() -> None:
    """조그에서 목표가 1칸/박자로 1초 가다 선다. 위치는 3칸 뒤에서 따라가다, 선 뒤 4칸 넘어갔다가 1칸 모자란
    자리로 돌아와 선다."""
    count = 300
    t = [k * 0.01 for k in range(count)]
    target = [min(k, 100) for k in range(count)]
    reference = target[:1] + target[:-1]
    position = []
    for k in range(count):
        if k <= 101:
            position.append(reference[k] - 3)
        elif k < 120:
            position.append(104)
        elif k < 140:
            position.append(99)
        else:
            position.append(100)
    series = rm.Series(
        position=position,
        reference=reference,
        load=[0] * count,
        temperature=[30] * count,
        direction=1,
    )
    errors = [p - r for p, r in zip(position, reference, strict=True)]
    m = rm.JointMetrics()
    segment = rm.Segment("3-jog", 3, "jog", 0, count)
    rm.jog_stops({"j1": m}, segment, t, {"j1": errors}, {"j1": series})
    # 목표가 선 박자(1.02초)의 앞 박자부터 1칸 안에 든 120번째 박자까지 0.19초, 넘어갔다 돌아온 것이 한 번
    assert [label for label, _ in m.settles] == ["3-jog 1.0s"]
    assert m.settles[0][1] == pytest.approx(0.19, abs=1e-6)
    assert m.stop_turns == [("3-jog 1.0s", 1)]


def test_jog_stops_wait_until_the_whole_arm_rests() -> None:
    """직교 조그처럼 관절 둘이 같이 간다. J1은 1초에 서고 J2는 3초까지 가다 선다: J1의 1초 멈춤은 팔이 아직
    움직여서 보지 않고, 3초 멈춤은 J2만 본다 (J1은 그 앞 2초 동안 서 있었다). 다음에 둘이 0.2초 차이로 서면 둘 다
    본다."""
    count = 800
    t = [k * 0.01 for k in range(count)]

    def ramp(stops: list[tuple[int, int]]) -> list[int]:
        """(시작, 끝) 박자 동안 박자마다 1칸씩 간다."""
        value, out = 0, []
        for k in range(count):
            if any(a <= k < b for a, b in stops):
                value += 1
            out.append(value)
        return out

    references = {"j1": ramp([(0, 100), (500, 600)]), "j2": ramp([(0, 300), (500, 620)])}
    servos = {
        name: rm.Series(
            position=list(r), reference=r, load=[0] * count, temperature=[30] * count, direction=1
        )
        for name, r in references.items()
    }
    metrics = {name: rm.JointMetrics() for name in servos}
    errors = {name: [0] * count for name in servos}
    rm.jog_stops(metrics, rm.Segment("3-jog", 3, "jog", 0, count), t, errors, servos)
    assert [label for label, _ in metrics["j1"].settles] == ["3-jog 6.0s"]
    assert [label for label, _ in metrics["j2"].settles] == ["3-jog 3.0s", "3-jog 6.2s"]


def test_a_joint_that_stops_past_the_target_is_timed_until_it_comes_back() -> None:
    # 2026-11-29 확인 판의 J4처럼 멈춘 뒤 2칸 지나친 채 5초 서 있다가 돌아온다 (0042)
    t = [k * 0.01 for k in range(700)]
    errors = [2] * 500 + [0] * 200
    still = list(range(1, 700))
    assert rm.late_return(t, errors, 1, 0, still) == pytest.approx(5.0)
    # 그사이 다음 움직이기가 시작하면 못 돌아온 것이다
    assert rm.late_return(t, errors, 1, 0, list(range(1, 400))) == float("inf")
    # 1칸 넘어간 것과, 움직이던 쪽의 반대로(모자라게) 선 것은 지나친 것이 아니다
    assert rm.late_return(t, [1] * 700, 1, 0, still) is None
    assert rm.late_return(t, errors, -1, 0, still) is None


def test_shake_finds_the_strongest_frequency_and_its_size() -> None:
    # J1이 고르게 가며 2.7 Hz, ±2칸으로 흔들린다 (읽은 위치는 칸 단위). 2차 맞춤이 고르게 가는 몫을 뺀다
    t = [k * 0.01 for k in range(300)]
    positions = [round(100 + 50 * x + 3 * x * x + 2 * math.sin(2 * math.pi * 2.7 * x)) for x in t]
    found = rm.shake(t, positions, range(300))
    assert found is not None
    hz, size = found
    assert hz == pytest.approx(2.7, abs=0.15)
    assert size == pytest.approx(2.0, abs=0.3)
    assert rm.shake(t, positions, range(50)) is None, "구간이 짧으면 보지 않는다"


def test_hunting_counts_back_and_forth_but_not_a_one_way_approach() -> None:
    # 처짐 보정이나 서보 I로 목표에 한 방향으로 다가가기만 하면 헌팅이 아니다 (2026-11-28 첫 측정)
    assert rm.back_and_forth([8] * 50 + [6] * 50 + [4] * 50 + [2] * 50) == 0.0
    # 목표에 닿은 뒤 마찰을 넘으며 한 번에 지나치면 그 양이다
    assert rm.back_and_forth([-7] * 30 + [0] * 30 + [-1] * 100 + [4] * 40) == 4.0
    # 목표에 닿지 않고 오가면 오르내린 폭이다. 한 박자 튄 값(1 % 미만)은 거른다
    swinging = ([-3] * 20 + [-7] * 20) * 5 + [-12]
    assert rm.back_and_forth(swinging) == 4.0


def test_a_stall_is_counted_when_the_position_sticks_while_the_target_goes_on() -> None:
    # 섰다 뛰기: 읽은 위치가 5박자 넘게 그대로인 채 목표가 3칸 넘게 갔다 (마찰에 걸렸다가 한 번에 뛴다)
    reference = list(range(100))
    stuck = reference[:40] + [40] * 8 + reference[48:]
    series = rm.Series(
        position=stuck, reference=reference, load=[0] * 100, temperature=[30] * 100, direction=1
    )
    assert rm.count_stalls(series, range(100)) == 1
    # 4박자 서 있던 것은 세지 않는다 (칸 단위로 읽어 고르게 가도 몇 박자씩 같은 값이 나온다)
    series.position = reference[:40] + [40] * 4 + reference[44:]
    assert rm.count_stalls(series, range(100)) == 0


def test_a_record_is_split_at_its_trial_steps() -> None:
    # 한 판에 설정 여럿 (0042): 1-trial(P 48) → 2-hold → 3-trial(처음 값으로) → 4-hold. trial 단계는 박자를 쓰지
    # 않고 지나가서 기록에 이름이 남지 않는다 (2026-11-29 실물 기록)
    labels = ["2-hold"] * 200 + ["4-hold"] * 200
    n = len(labels)
    series = rm.Series(
        position=[2048] * n, reference=[2048] * n, load=[0] * n, temperature=[30] * n, direction=1
    )
    record = rm.Record(
        folder=Path("2026-11-29_000000_run-hori1"),
        meta={},
        t=[k * 0.01 for k in range(n)],
        labels=labels,
        modes=[0] * n,
        servos={"j1": series},
        has_target=True,
        script_steps=[{"trial": ["j1:p_gain=48"]}, {"hold_s": 2}, {"trial": []}, {"hold_s": 2}],
        script_speed=50.0,
        max_speed_deg_s=30.0,
    )
    parts = rm.split_by_trials(record)
    assert [part.folder.name for part in parts] == [
        "2026-11-29_000000_run-hori1 #1",
        "2026-11-29_000000_run-hori1 #2",
    ]
    assert [part.setting for part in parts] == [
        "순서의 시험 값: j1:p_gain=48",
        "순서의 시험 값: 처음 값으로",
    ]
    assert [len(part.t) for part in parts] == [200, 200]
    # 견주기 머리말도 조각마다 그 단계의 시험 값을 보인다
    header = rm.compare(parts, [{}, {}])
    assert header[1:] == [
        "R1 2026-11-29_000000_run-hori1 #1: 순서의 시험 값: j1:p_gain=48",
        "R2 2026-11-29_000000_run-hori1 #2: 순서의 시험 값: 처음 값으로",
    ]
