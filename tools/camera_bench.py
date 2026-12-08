"""새 재기 4 (docs/decisions/0053-camera-module.md의 7): 카메라 모듈을 실제 카메라 파이에 붙여 잰다.

    uv run tools/camera_bench.py wrist --host hori2.local [--minutes 10] --record <빈 폴더> --out <결과.json>
    uv run tools/camera_bench.py cell --url wss://hori3.local/preview --insecure [--minutes 10] --out <결과.json>

- 라우터(zenohd, `--zenohd`)를 시험 주소로 띄우고 카메라 모듈을 따로 된 프로세스로 띄운다. 로봇은 쉬는 자세
  그대로이고 움직이지 않는다: 기록 멈춤 규칙은 끈다 (`--no-pause`).
- wrist: 카메라를 쓰는 모드(`--mode`, 기본 1280x720@5+ir: 깊이, 왼쪽 눈, 컬러)로 바꾸고, 묻는 쪽 둘이 2초마다 같은
  때에 "지금 뒤 3장(깊이 + 왼쪽 눈)"을 묻는다. 무손실 기록은 `all`, 영상 흘림을 켠다. 무손실 장은 `--record` 폴더에
  쌓인다 (10분이면 7 GB쯤, 재기 뒤 지운다). 끝나면 카메라를 처음 모드로 되돌린다.
- cell: 미리보기를 초당 10번 묻고, 영상 흘림을 켠다.
- 같은 라우터에 100 Hz 작은 흘림(200바이트, 로봇 상태 대역)을 내고 받아 간격을 잰다.
- 잰다: 한 장의 답(모듈이 그 장의 첫 평면을 낸 때 = 봉투의 `t` → 묻는 쪽이 그 장의 마지막 평면을 받은 때, 같은 PC
  벽시계), 모듈의 CPU(코어 수)와 메모리(프로세스와 그 아래 프로세스의 합: 윈도의 uv 가상 환경 python은 진짜
  해석기를 아래 프로세스로 띄운다), 건강(빠진 장, 쓰지 못하고 버린 장), 작은 흘림의 간격. 판정은 0053의 7의
  기준이다.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import psutil
import zenoh
from horibot_bus import bus
from horibot_bus.camera import Camera, keys, unpack
from horibot_bus.session import config

ROOT = Path(__file__).resolve().parents[1]
ZENOHD = ROOT.parent / "jenga" / ".tools" / "zenohd" / "bin" / "zenohd.exe"
SMALL_KEY = "bench/robot/state"
WARMUP_S = 5.0


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def pct(values: list[float], p: float) -> float | None:
    if not values:
        return None
    v = sorted(values)
    return v[min(len(v) - 1, round(p * (len(v) - 1)))]


def stats(values: list[float]) -> dict[str, Any]:
    return {
        "n": len(values),
        "p50": pct(values, 0.5),
        "p99": pct(values, 0.99),
        "max": max(values) if values else None,
        "mean": statistics.fmean(values) if values else None,
    }


def envelope(kind: str, body: dict[str, Any], seq: int) -> str:
    return json.dumps(
        {
            "sender": "camera-bench",
            "id": seq,
            "seq": seq,
            "t": round(time.time() * 1000),
            "type": kind,
            "body": body,
        }
    )


class Bench:
    def __init__(self, router: str, camera: str, seconds: float) -> None:
        self.router = router
        self.camera = camera
        self.keys = keys(camera)
        self.seconds = seconds
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.answer_ms: list[float] = []  # 한 장의 답
        self.query_ms: list[float] = []  # 물은 때 → 그 물음의 마지막 답 (장을 기다리는 시간이 든다)
        self.errors: list[str] = []
        self.gaps_ms: list[float] = []
        self.health: list[dict[str, Any]] = []

    def session(self) -> zenoh.Session:
        return zenoh.open(config(connect=self.router))

    def ask_frames(self, number: int) -> None:
        s = self.session()
        seq = number * 1_000_000
        try:
            while not self.stop.is_set():
                # 두 묻는 쪽이 같은 때에 묻게 벽시계 2초 눈금에 맞춘다
                time.sleep(2.0 - (time.time() % 2.0))
                if self.stop.is_set():
                    break
                asked = time.time() * 1000
                payload = envelope(
                    "frames",
                    {
                        "after_ms": asked,
                        "count": 3,
                        "streams": ["depth", "left"],
                        "timeout_ms": 3000,
                    },
                    seq,
                )
                seq += 1
                # 장마다 [첫 평면을 낸 때, 마지막 평면을 받은 때]
                per_frame: dict[int, list[float]] = {}
                last = asked
                for reply in s.get(
                    self.keys["camera_frames"],
                    payload=payload,
                    consolidation=zenoh.ConsolidationMode.NONE,
                    timeout=6.0,
                ):
                    now = time.time() * 1000
                    if reply.ok is None:
                        self.errors.append("답 오류")
                        continue
                    raw = reply.ok.payload.to_bytes()
                    if raw[:1] == b"{":
                        self.errors.append(raw.decode(errors="replace")[:200])
                        continue
                    head, _ = unpack(raw)
                    assert isinstance(head, bus.PlaneMsg)
                    span = per_frame.setdefault(head.body.frame, [head.t, now])
                    span[0] = min(span[0], head.t)
                    span[1] = max(span[1], now)
                    last = now
                with self.lock:
                    self.answer_ms.extend(done - sent for sent, done in per_frame.values())
                    self.query_ms.append(last - asked)
                    if len(per_frame) != 3:
                        self.errors.append(f"장 {len(per_frame)}개 (3개를 물었다)")
        finally:
            s.close()

    def ask_preview(self) -> None:
        s = self.session()
        seq = 0
        after: int | None = None
        try:
            while not self.stop.wait(0.1):
                asked = time.time() * 1000
                body: dict[str, Any] = {"timeout_ms": 2000}
                if after is not None:
                    body["after"] = after
                payload = envelope("preview", body, seq)
                seq += 1
                got = False
                for reply in s.get(self.keys["camera_preview"], payload=payload, timeout=4.0):
                    now = time.time() * 1000
                    if reply.ok is None:
                        continue
                    raw = reply.ok.payload.to_bytes()
                    if raw[:1] == b"{":
                        self.errors.append(raw.decode(errors="replace")[:200])
                        continue
                    head, _ = unpack(raw)
                    assert isinstance(head, bus.PictureMsg)
                    after = head.body.frame
                    got = True
                    with self.lock:
                        self.answer_ms.append(now - head.t)
                        self.query_ms.append(now - asked)
                if not got:
                    self.errors.append("미리보기 답이 없다")
        finally:
            s.close()

    def small_pub(self) -> None:
        s = self.session()
        pub = s.declare_publisher(SMALL_KEY)
        filler = bytes(192)
        next_t = time.perf_counter()
        try:
            while not self.stop.is_set():
                next_t += 0.01
                time.sleep(max(0.0, next_t - time.perf_counter()))
                pub.put(time.time_ns().to_bytes(8, "little") + filler)
        finally:
            s.close()

    def small_sub(self) -> None:
        s = self.session()
        last: list[float] = []

        def on_sample(sample: zenoh.Sample) -> None:
            now = time.perf_counter()
            if last:
                with self.lock:
                    self.gaps_ms.append((now - last[0]) * 1000)
                last[:] = [now]
            else:
                last.append(now)

        sub = s.declare_subscriber(SMALL_KEY, on_sample)
        self.stop.wait()
        sub.undeclare()
        s.close()

    def watch_health(self) -> None:
        s = self.session()

        def on_health(sample: zenoh.Sample) -> None:
            message = json.loads(sample.payload.to_bytes())
            with self.lock:
                self.health.append(message["body"])

        sub = s.declare_subscriber(self.keys["camera_health"], on_health)
        self.stop.wait()
        sub.undeclare()
        s.close()


def process_tree(pid: int) -> list[psutil.Process]:
    root = psutil.Process(pid)
    return [root, *root.children(recursive=True)]


def cpu_seconds(processes: list[psutil.Process]) -> float:
    total = 0.0
    for process in processes:
        times = process.cpu_times()
        total += times.user + times.system
    return total


def rss_bytes(processes: list[psutil.Process]) -> int:
    return sum(process.memory_info().rss for process in processes)


def set_mode(router: str, camera: str, mode: str) -> str | None:
    """카메라 모드를 바꾸고, 새 값이 실린 첫 장 뒤의 모드를 낸다."""
    with zenoh.open(config(connect=router)) as s:
        reply = Camera(s, camera, sender="camera-bench").control(mode=mode)
    return reply.mode


def stop(module: subprocess.Popen[bytes], seconds: float = 120.0) -> float | None:
    """카메라 모듈을 곱게 끄고 걸린 시간 [s]을 낸다 (남은 무손실 장을 다 쓴다). 못 끄면 죽이고 None."""
    started = time.perf_counter()
    module.send_signal(signal.CTRL_BREAK_EVENT if sys.platform == "win32" else signal.SIGINT)
    try:
        module.wait(seconds)
    except subprocess.TimeoutExpired:
        module.kill()
        module.wait()
        return None
    return time.perf_counter() - started


def wait_ready(router: str, camera: str, seconds: float = 30.0) -> dict[str, Any]:
    deadline = time.monotonic() + seconds
    with zenoh.open(config(connect=router)) as s:
        while time.monotonic() < deadline:
            for reply in s.get(keys(camera)["camera_info"], timeout=1.0):
                if reply.ok is not None:
                    info = json.loads(reply.ok.payload.to_bytes())["body"]
                    if info.get("mode") or info.get("streams"):
                        return info
            time.sleep(0.5)
    raise SystemExit(f"카메라 모듈이 {seconds:g} s 안에 장을 받지 못했다")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="새 재기 4 (0053의 7)")
    parser.add_argument("camera", choices=("wrist", "cell"))
    parser.add_argument("--host", default="hori2.local", help="손목 카메라 파이 (wrist)")
    parser.add_argument("--url", default=None, help="셀 카메라 파이 미리보기 주소 (cell)")
    parser.add_argument("--insecure", action="store_true", help="미리보기 인증서를 확인하지 않는다")
    parser.add_argument("--minutes", type=float, default=10.0)
    parser.add_argument("--record", type=Path, default=None, help="무손실 장을 쓸 빈 폴더 (wrist)")
    parser.add_argument(
        "--mode", default="1280x720@5+ir", help="재는 동안의 카메라 모드 (wrist, 쓰는 모드)"
    )
    parser.add_argument("--zenohd", type=Path, default=ZENOHD)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    port = free_port()
    router = f"tcp/127.0.0.1:{port}"
    zenohd = subprocess.Popen(
        [str(args.zenohd), "--listen", router, "--no-multicast-scouting"],
        env={**os.environ, "RUST_LOG": "warn"},
    )
    time.sleep(1.0)
    command = [
        sys.executable,
        "-m",
        "horibot_camera_module",
        "--camera",
        args.camera,
        "--router",
        router,
        "--no-pause",
    ]
    if args.camera == "wrist":
        if args.record is None:
            raise SystemExit("wrist에는 --record <빈 폴더>가 있어야 한다 (무손실 all)")
        command += ["--source", "pi", "--host", args.host, "--record", str(args.record)]
        command += ["--lossless", "all", "--video-fps", "5"]
    else:
        if args.url is None:
            raise SystemExit("cell에는 --url이 있어야 한다")
        command += ["--source", "preview", "--url", args.url, "--video-fps", "10"]
        if args.insecure:
            command.append("--insecure")
    # 곱게 끄려고 새 프로세스 묶음으로 띄운다: 끝에 Ctrl+Break를 보내면 남은 무손실 장과 meta.json을 쓰고 끝난다
    group = subprocess.CREATE_NEW_PROCESS_GROUP if sys.platform == "win32" else 0
    module = subprocess.Popen(command, creationflags=group)
    first_mode: str | None = None
    try:
        info = wait_ready(router, args.camera)
        print(f"카메라 모듈이 떴다: {info.get('mode')} {info.get('source_detail')}", flush=True)
        if args.camera == "wrist" and info.get("mode") != args.mode:
            first_mode = info.get("mode")
            print(f"모드 {first_mode} → {set_mode(router, args.camera, args.mode)}", flush=True)
            info = wait_ready(router, args.camera)
        seconds = args.minutes * 60
        bench = Bench(router, args.camera, seconds)
        threads = [
            threading.Thread(target=bench.small_pub, daemon=True),
            threading.Thread(target=bench.small_sub, daemon=True),
            threading.Thread(target=bench.watch_health, daemon=True),
        ]
        if args.camera == "wrist":
            threads += [
                threading.Thread(target=bench.ask_frames, args=(n,), daemon=True) for n in (1, 2)
            ]
        else:
            threads.append(threading.Thread(target=bench.ask_preview, daemon=True))
        for thread in threads:
            thread.start()
        time.sleep(WARMUP_S)
        processes = process_tree(module.pid)
        names = [f"{process.pid} {process.name()}" for process in processes]
        with bench.lock:
            bench.answer_ms.clear()
            bench.query_ms.clear()
            bench.gaps_ms.clear()
            bench.errors.clear()
            health_start = bench.health[-1] if bench.health else None
        cpu_start = cpu_seconds(processes)
        started = time.perf_counter()
        rss_max = 0
        while time.perf_counter() - started < seconds:
            rss_max = max(rss_max, rss_bytes(processes))
            time.sleep(1.0)
        cpu_end = cpu_seconds(processes)
        window = time.perf_counter() - started
        bench.stop.set()
        time.sleep(3.0)
        with bench.lock:
            health_end = bench.health[-1] if bench.health else None
            answer, query, gaps, errors = (
                list(bench.answer_ms),
                list(bench.query_ms),
                list(bench.gaps_ms),
                list(bench.errors),
            )
    finally:
        if first_mode is not None:
            try:
                print(f"모드를 되돌린다: {set_mode(router, args.camera, first_mode)}", flush=True)
            except Exception as error:  # 되돌리지 못해도 결과는 남긴다
                print(f"모드를 되돌리지 못했다 ({first_mode}): {error}", flush=True)
        stopped_s = stop(module)
        zenohd.terminate()
        zenohd.wait(10)
    meta_path = None if args.record is None else args.record / "meta.json"
    meta = (
        json.loads(meta_path.read_text(encoding="utf-8"))
        if meta_path is not None and meta_path.exists()
        else {}
    )
    cores = (cpu_end - cpu_start) / window

    def grew(field: str) -> int:
        end = ((health_end or {}).get("record") or {}).get(field, 0)
        start = ((health_start or {}).get("record") or {}).get(field, 0)
        return end - start

    missed = (health_end or {}).get("missed", 0) - (health_start or {}).get("missed", 0)
    dropped = grew("dropped")
    gap_stats = stats(gaps)
    answer_stats = stats(answer)
    checks = {
        "빠진 장 0": missed == 0,
        "한 장의 답 99 %가 100 ms 안": (answer_stats["p99"] or 1e9) < 100,
        "모듈 CPU": cores < (1.0 if args.camera == "wrist" else 0.5),
        "모듈 메모리 500 MB 아래": rss_max < 500e6,
        "버린 장 0": dropped == 0,
        "작은 흘림 99 %가 20 ms 안, 가장 큰 것 200 ms 아래": (gap_stats["p99"] or 1e9) < 20
        and (gap_stats["max"] or 1e9) < 200,
    }
    result = {
        "camera": args.camera,
        "minutes": args.minutes,
        "window_s": window,
        "info": info,
        "answer_ms": answer_stats,
        "query_ms": stats(query),
        "small_gap_ms": gap_stats,
        "module_cores": cores,
        "module_rss_max_mb": rss_max / 1e6,
        "missed": missed,
        "dropped": dropped,
        "stopped_s": stopped_s,
        "write_max_s": meta.get("write_max_s"),
        "pending_max_mb": meta.get("pending_max_mb"),
        "saved_total": meta.get("saved"),
        "dropped_total": meta.get("dropped_writes"),
        "processes": names,
        "health_start": health_start,
        "health_end": health_end,
        "errors": errors[:50],
        "error_count": len(errors),
        "checks": checks,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    print(
        json.dumps(
            {
                k: result[k]
                for k in (
                    "answer_ms",
                    "query_ms",
                    "small_gap_ms",
                    "module_cores",
                    "module_rss_max_mb",
                    "missed",
                    "dropped",
                    "stopped_s",
                    "write_max_s",
                    "pending_max_mb",
                    "error_count",
                )
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    for name, ok in checks.items():
        print(f"{'지남' if ok else '못 지남'}: {name}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
