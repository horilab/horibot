"""실물에 붙기만 (docs/decisions/0054의 만드는 순서와 구현 계획 15): 팔을 움직이지 않고 로봇 모듈, 카메라 모듈 둘,
카메라 캘리브레이션 모듈을 실물(컨트롤러 파이, 손목 카메라 파이, 셀 카메라 파이)에 붙여 본다.

    uv run tools/connect_check.py [--controller ws://hori1.local:5700/api] [--wrist hori2.local]
        [--cell "wss://hori3.local/preview"] [--insecure] [--store <보관함>] [--out <판 폴더>]

- 시험 라우터(zenohd)에 로봇 모듈(target/release), 카메라 모듈 `wrist`(무손실 `asked`)와 `cell`, 캘리브레이션 모듈을
  새 프로세스 묶음으로 띄운다. 판 폴더(`records/connect/<날짜시각>/`)를 각 모듈에 넘긴다: `camera/wrist/`,
  `settings/calibration/`, 모듈마다의 출력 `logs/`.
- 보는 것 (모두 지나야 0으로 끝난다):
  1. 로봇 정보: 컨트롤러에 붙었고 실물이며 API 판과 정의 지문이 이 버스 꾸러미와 같다.
  2. 값 묶음: 손목 카메라의 묶음을 쓸 수 있고 짝이 로봇 정보의 지문과 같다.
  3. 로봇 상태: 관절 각을 다 읽는다 (서보 전원이 켜져 있어야 한다. 토크는 꺼져 있어도 된다).
  4. 손목 장: "지금 뒤 2장"(그 모드의 흐름 모두)이 오고, 찍은 때마다 도우미가 카메라 자리를 낸다 (그때의 관절 각이 붙는다).
  5. 기록 멈춤: 팔이 꺼져 있으면 두 카메라 모두 쓰지 않고(건강의 기록 상태), 답한 장도 무손실 폴더에 남지 않는다.
  6. 셀 미리보기: 장 하나가 온다.
  7. 표적 찾기: 캘리브레이션 모듈이 손목 장 하나를 물어 답한다 (보드가 없으면 모서리 0개도 지난다).
- 팔이 일어나 있으면(꺼짐이 아니면) 기록 멈춤을 볼 수 없어 5를 건너뛴다고 알린다. 이 도구는 움직이는 명령을 보내지
  않는다 (조종권도 받지 않는다).
- 끝나면 모듈을 곱게 끈다 (윈도는 Ctrl+Break).
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import zenoh
from horibot_bus import bus
from horibot_bus.calibration import Calibration, CalibrationError
from horibot_bus.camera import Camera, CameraError, CameraTimeout, keys
from horibot_bus.robot import Robot
from horibot_bus.session import config
from pydantic import TypeAdapter

ROOT = Path(__file__).resolve().parents[1]
ZENOHD = ROOT.parent / "jenga" / ".tools" / "zenohd" / "bin" / "zenohd.exe"
ROBOT_MODULE = ROOT / "target" / "release" / "horibot-robot-module.exe"
STORE = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "horilab" / "calibration"
SENDER = "connect-check"
MESSAGE: TypeAdapter[bus.BusMessage] = TypeAdapter(bus.BusMessage)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Modules:
    """띄운 프로세스들: 거꾸로 곱게 끈다."""

    def __init__(self, logs: Path) -> None:
        self.logs = logs
        logs.mkdir(parents=True, exist_ok=True)
        self.children: list[tuple[str, subprocess.Popen[bytes], Any]] = []

    def start(self, name: str, command: list[str], env: dict[str, str] | None = None) -> None:
        group = subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform == "win32" else 0
        out = (self.logs / f"{name}.log").open("wb")
        child = subprocess.Popen(
            command,
            stdout=out,
            stderr=subprocess.STDOUT,
            env={**os.environ, **(env or {})},
            creationflags=group,
        )
        self.children.append((name, child, out))

    def stop(self) -> None:
        for name, child, out in reversed(self.children):
            if child.poll() is None:
                if name == "router":
                    child.terminate()
                else:
                    child.send_signal(
                        signal.CTRL_BREAK_EVENT if sys.platform == "win32" else signal.SIGINT
                    )
                try:
                    child.wait(30)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            out.close()
        self.children.clear()


class Checks:
    def __init__(self) -> None:
        self.results: list[dict[str, Any]] = []

    def add(self, name: str, passed: bool | None, detail: str) -> None:
        mark = {True: "지남", False: "못 지남", None: "건너뜀"}[passed]
        print(f"{mark}: {name} — {detail}", flush=True)
        self.results.append({"check": name, "passed": passed, "detail": detail})

    def ok(self) -> bool:
        return all(r["passed"] is not False for r in self.results)


def latest_health(
    session: zenoh.Session, camera: str, seconds: float = 3.0
) -> bus.CameraHealth | None:
    got: list[bus.CameraHealth] = []

    def on(sample: zenoh.Sample) -> None:
        message = MESSAGE.validate_json(sample.payload.to_bytes())
        if isinstance(message, bus.CameraHealthMsg):
            got.append(message.body)

    sub = session.declare_subscriber(keys(camera)["camera_health"], on)
    deadline = time.monotonic() + seconds
    while not got and time.monotonic() < deadline:
        time.sleep(0.05)
    sub.undeclare()
    return got[-1] if got else None


def wait_camera(
    session: zenoh.Session, camera: str, seconds: float = 30.0
) -> bus.CameraModuleInfo | None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        for reply in session.get(keys(camera)["camera_info"], timeout=1.0):
            if reply.ok is not None:
                message = MESSAGE.validate_json(reply.ok.payload.to_bytes())
                if isinstance(message, bus.CameraModuleInfoMsg) and message.body.streams:
                    return message.body
        time.sleep(0.5)
    return None


def run_checks(session: zenoh.Session, run: Path, checks: Checks) -> None:
    robot = Robot(session, sender=SENDER)
    try:
        state = robot.wait_state(lambda s: s.connected and s.controller is not None, timeout=60)
    except TimeoutError:
        checks.add(
            "로봇 정보",
            False,
            "60 s 안에 컨트롤러에 붙은 상태가 오지 않았다 (logs/robot-module.log)",
        )
        return
    info = robot.info()
    controller = info.controller
    same = info.api_version == bus.API_VERSION and info.schema_hash == bus.SCHEMA_HASH
    real = controller is not None and controller.backend == bus.Backend.real
    checks.add(
        "로봇 정보",
        same and real,
        f"API {info.api_version} (버스 꾸러미 {bus.API_VERSION}), 정의 지문 {info.schema_hash}, "
        f"{'실물' if real else '실물이 아니다'}, 보정 지문 {controller and controller.calibration_hash}, "
        f"기구학 지문 {controller and controller.kinematics_hash}, 컨트롤러 {controller and controller.controller}",
    )
    calibration = Calibration(session, sender=SENDER, cameras=("wrist",))
    deadline = time.monotonic() + 15
    values: bus.CameraValues | None = None
    error = ""
    while time.monotonic() < deadline:
        try:
            values = calibration.values("wrist")
            break
        except CalibrationError as e:
            error = str(e)
            time.sleep(0.5)
            calibration.refresh(timeout=1.0)
    checks.add(
        "값 묶음",
        values is not None,
        f"손목 묶음 {values.fingerprint}, 짝 {values.pair.calibration_hash}/{values.pair.kinematics_hash}"
        if values is not None
        else error,
    )
    q = None if state.controller is None else state.controller.q_deg
    complete = q is not None and all(v is not None for v in q)
    phase = None if state.controller is None else state.controller.phase
    checks.add("로봇 상태", complete, f"관절 각 {q}, 흐름 {phase}")
    if wait_camera(session, "wrist") is None:
        checks.add(
            "손목 장",
            False,
            "손목 카메라 모듈이 30 s 안에 장을 받지 못했다 (logs/camera-wrist.log)",
        )
        return
    camera = Camera(session, "wrist", sender=SENDER)
    try:
        frames = camera.frames(2, tag="connect-check")  # 모드마다 흐름이 달라 다 받는다
    except (CameraError, CameraTimeout) as e:
        checks.add("손목 장", False, f"장 묻기가 실패했다: {e}")
        frames = []
    poses = []
    for frame in frames:
        try:
            pose = calibration.pose_at("wrist", frame.captured_ms)
            poses.append((frame.frame, pose))
        except CalibrationError as e:
            checks.add("손목 장", False, f"장 {frame.frame}: 카메라 자리를 내지 못했다 ({e})")
    if frames and len(poses) == len(frames):
        lines = [
            f"장 {n}: 카메라 [{', '.join(f'{v * 1000:.1f}' for v in p.camera[:3, 3])}] mm, "
            f"상태와의 차 {abs(p.state_ms - f.captured_ms):.0f} ms"
            for (n, p), f in zip(poses, frames, strict=True)
        ]
        checks.add(
            "손목 장",
            True,
            f"{len(frames)}장, 흐름 {sorted(frames[0].planes)}; " + "; ".join(lines),
        )
    armed = phase is not None and phase != bus.Phase.off
    for name in ("wrist", "cell"):
        health = latest_health(session, name)
        if health is None:
            checks.add(f"기록 멈춤 ({name})", False, "건강이 오지 않는다")
        elif armed:
            checks.add(f"기록 멈춤 ({name})", None, f"팔이 꺼짐이 아니다 ({phase}): 볼 수 없다")
        else:
            checks.add(
                f"기록 멈춤 ({name})",
                not health.record.writing and health.record.paused is not None,
                f"쓰는 중 {health.record.writing}, 멈춘 까닭 {health.record.paused}, 쓴 장 {health.record.saved}, "
                f"영상 {health.record.video}",
            )
    saved = list((run / "camera" / "wrist").glob("*.png"))
    if not armed:
        checks.add("답한 장을 쓰지 않음", not saved, f"무손실 폴더의 PNG {len(saved)}개")
    # 셀 카메라 모듈은 장을 바랄 때만 파이에 붙는다: 팔이 꺼져 영상이 멈춘 동안은 물음이 붙게 한다 (처음은 붙는 시간)
    cell_error = ""
    for _ in range(3):
        try:
            head, jpeg = Camera(session, "cell", sender=SENDER).preview(timeout_ms=8000)
            checks.add(
                "셀 미리보기",
                True,
                f"장 {head.frame}, {head.width}x{head.height}, {len(jpeg)} 바이트",
            )
            break
        except (CameraError, CameraTimeout) as e:
            cell_error = str(e)
    else:
        checks.add("셀 미리보기", False, f"{cell_error} (logs/camera-cell.log)")
    request = {
        "sender": SENDER,
        "id": 1,
        "seq": 0,
        "t": int(time.time() * 1000),
        "type": "find_target",
    }
    request["body"] = {"camera": "wrist", "tag": "connect-check-board"}
    replies = [
        MESSAGE.validate_json(r.ok.payload.to_bytes())
        for r in session.get("calibration/request", payload=json.dumps(request), timeout=15.0)
        if r.ok is not None
    ]
    reply = next((m for m in replies if isinstance(m, bus.CalibrationReplyMsg)), None)
    if reply is None:
        checks.add("표적 찾기", False, "캘리브레이션 모듈이 답하지 않았다")
    else:
        target = reply.body.target
        checks.add(
            "표적 찾기",
            reply.body.code == bus.ReplyCode.ok,
            f"{reply.body.code}, 모서리 {0 if target is None else len(target.ids)}개 {reply.body.detail or ''}",
        )
    calibration.close()
    robot.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="실물에 붙기만 (팔은 움직이지 않는다)")
    parser.add_argument("--controller", default="ws://hori1.local:5700/api")
    parser.add_argument("--wrist", default="hori2.local", help="손목 카메라 파이")
    parser.add_argument(
        "--cell", default="wss://hori3.local/preview", help="셀 카메라 파이 미리보기 주소"
    )
    parser.add_argument(
        "--insecure", action="store_true", help="셀 미리보기 인증서를 확인하지 않는다"
    )
    parser.add_argument("--store", type=Path, default=STORE, help="캘리브레이션 보관함")
    parser.add_argument(
        "--out", type=Path, default=None, help="판 폴더 (없으면 records/connect/<날짜시각>)"
    )
    parser.add_argument("--zenohd", type=Path, default=ZENOHD)
    args = parser.parse_args(argv)
    run = args.out or ROOT / "records" / "connect" / datetime.now().strftime("%Y-%m-%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    router = f"tcp/127.0.0.1:{free_port()}"
    modules = Modules(run / "logs")
    py = [sys.executable, "-m"]
    checks = Checks()
    try:
        modules.start(
            "router",
            [str(args.zenohd), "--listen", router, "--no-multicast-scouting"],
            {"RUST_LOG": "warn"},
        )
        time.sleep(1.0)
        modules.start(
            "robot-module",
            [str(ROBOT_MODULE), "serve", "--router", router, "--controller", args.controller],
        )
        wrist = f"--camera wrist --source pi --host {args.wrist} --lossless asked".split()
        wrist += ["--router", router, "--record", str(run / "camera" / "wrist")]
        modules.start("camera-wrist", [*py, "horibot_camera_module", *wrist])
        cell = ["--camera", "cell", "--source", "preview", "--url", args.cell, "--video-fps", "10"]
        cell += ["--router", router, *(["--insecure"] if args.insecure else [])]
        modules.start("camera-cell", [*py, "horibot_camera_module", *cell])
        calib = ["--store", str(args.store), "--router", router]
        calib += ["--record", str(run / "settings" / "calibration")]
        modules.start("calibration", [*py, "horibot_camera_calibration", *calib])
        with zenoh.open(config(connect=router)) as session:
            run_checks(session, run, checks)
    finally:
        modules.stop()
    (run / "result.json").write_text(
        json.dumps(checks.results, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    print(f"{'다 지났다' if checks.ok() else '못 지난 것이 있다'}: {run}", flush=True)
    return 0 if checks.ok() else 1


if __name__ == "__main__":
    sys.exit(main())
