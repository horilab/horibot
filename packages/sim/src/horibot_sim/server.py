"""시뮬레이션 서버의 TCP 쪽: JSON 한 줄 요청에 JSON 한 줄로 답한다 (0033). 한 번에 한 클라이언트를 받는다.

요청 (op):
- hello {period, servos: [{id, joint, model, direction, position_offset?, p_gain?}], start?: {관절: 각 [rad]}}: 세계를
  새로 만든다. 맨 먼저 보낸다. direction은 로봇 설정의 방향(1, -1)이다: 서보는 그 방향으로 달려 범위 가운데가 2048로
  읽힌다. position_offset은 영점을 잴 때 구운 위치 오프셋이다 (없으면 0, 토크를 켤 때 컨트롤러가 견준다). p_gain은
  구운 P 게인이다: write_trial로 다른 P를 쓰면 강성이 그 비율만큼 달라진다 (없으면 늘 같다). start에 적은 관절은 그
  각에서, 나머지는 범위 가운데에서 시작한다.
- ping {id} → {model}. 없는 서보는 {"ok": false, "error": "no_reply"}.
- read {id, registers} → {values, fault}
- sync_read {ids, registers} → {replies: {id: {values, fault} | {error}}, time}. 답하기 전에 한 주기만큼 진행한다.
- write {id, register, value} → {fault}. sync_write {register, values: [[id, value]]}.
- write_trial {id, values: [[register, value]]}. dump {id} → {bytes} (메모리 표는 흉내 내지 않아 비어 있다).
- 시험용: power_cycle {id}, heat {id, celsius, at?} (시뮬레이션 시간 at부터 그 온도로 읽힌다. 온도는 흉내 내지
  않는다), state → {time, angles}.

`--viewer`면 MuJoCo 창을 띄워 세계를 보기 모델(build/sim/horibot_view.xml)로 그린다 (view.py).
"""

from __future__ import annotations

import argparse
import json
import socketserver
import time
from pathlib import Path
from typing import Any

from horibot_sim.view import VIEW_MODEL, View
from horibot_sim.world import World

NO_REPLY = {"ok": False, "error": "no_reply"}
# 레포 뿌리에서 띄운다고 본 기본 경로. 모델은 `uv run python -m horibot_design.mjcf`가 쓴다
SIM_MODEL = Path("build/sim/horibot.xml")
SERVO_SPECS = Path("params/servos.toml")


class Session:
    """클라이언트 하나와의 대화. 세계는 hello로 만든다."""

    def __init__(
        self, model: Path, servo_specs: Path, realtime: bool, view: View | None = None
    ) -> None:
        self.world: World | None = None
        self.model = model
        self.servo_specs = servo_specs
        self.realtime = realtime
        self.view = view
        self.started = 0.0

    def handle(self, request: dict[str, Any]) -> dict[str, Any]:
        op = request.get("op")
        if op == "hello":
            servos = [
                (
                    int(s["id"]),
                    str(s["joint"]),
                    int(s["model"]),
                    int(s["direction"]),
                    int(s.get("position_offset", 0)),
                )
                for s in request["servos"]
            ]
            start = {str(k): float(v) for k, v in request.get("start", {}).items()}
            p_gains = {int(s["id"]): int(s.get("p_gain", 0)) for s in request["servos"]}
            self.world = World(
                self.model, self.servo_specs, float(request["period"]), servos, start, p_gains
            )
            self.started = time.monotonic()
            if self.view is not None:
                self.view.update(self.world, force=True)
            return {"ok": True, "time": 0.0}
        world = self.world
        if world is None:
            return {"ok": False, "error": "hello를 먼저 보낸다"}
        servos = world.servos
        if op == "ping":
            servo = servos.get(int(request["id"]))
            return NO_REPLY if servo is None else {"ok": True, "model": servo.model}
        if op == "read":
            servo = servos.get(int(request["id"]))
            if servo is None:
                return NO_REPLY
            values = {name: servo.regs.get(name, 0) for name in request["registers"]}
            return {"ok": True, "values": values, "fault": servo.regs["status"]}
        if op == "sync_read":
            world.step()
            if self.view is not None:
                self.view.update(world)
            self._pace(world)
            replies: dict[str, Any] = {}
            for servo_id in request["ids"]:
                servo = servos.get(int(servo_id))
                if servo is None:
                    replies[str(servo_id)] = {"error": "no_reply"}
                else:
                    values = {name: servo.regs.get(name, 0) for name in request["registers"]}
                    replies[str(servo_id)] = {"values": values, "fault": servo.regs["status"]}
            return {"ok": True, "replies": replies, "time": world.time}
        if op == "write":
            servo_id = int(request["id"])
            if servo_id not in servos:
                return NO_REPLY
            world.write(servo_id, str(request["register"]), int(request["value"]))
            return {"ok": True, "fault": servos[servo_id].regs["status"]}
        if op == "sync_write":
            for servo_id, value in request["values"]:
                if int(servo_id) in servos:
                    world.write(int(servo_id), str(request["register"]), int(value))
            return {"ok": True}
        if op == "write_trial":
            servo_id = int(request["id"])
            if servo_id not in servos:
                return NO_REPLY
            for name, value in request["values"]:
                world.write(servo_id, str(name), int(value))
            return {"ok": True}
        if op == "dump":
            return NO_REPLY if int(request["id"]) not in servos else {"ok": True, "bytes": []}
        if op == "power_cycle":
            world.power_cycle(int(request["id"]))
            return {"ok": True}
        if op == "heat":
            servo_id = int(request["id"])
            if servo_id not in servos:
                return NO_REPLY
            world.heat(servo_id, int(request["celsius"]), float(request.get("at", 0.0)))
            return {"ok": True}
        if op == "state":
            angles = {servo.joint: world.angle(servo.id) for servo in servos.values()}
            return {"ok": True, "time": world.time, "angles": angles}
        return {"ok": False, "error": f"모르는 요청이다: {op}"}

    def _pace(self, world: World) -> None:
        """실시간 모드면 시뮬레이션 시간이 벽시계를 앞서지 않게 기다린다."""
        if self.realtime:
            ahead = self.started + world.time - time.monotonic()
            if ahead > 0:
                time.sleep(ahead)


class Handler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        server = self.server
        session = Session(
            Path(getattr(server, "model", SIM_MODEL)),
            Path(getattr(server, "servo_specs", SERVO_SPECS)),
            bool(getattr(server, "realtime", False)),
            getattr(server, "view", None),
        )
        for line in self.rfile:
            try:
                reply = session.handle(json.loads(line))
            except (ValueError, KeyError, TypeError) as error:
                reply = {"ok": False, "error": f"{type(error).__name__}: {error}"}
            self.wfile.write((json.dumps(reply) + "\n").encode())
            self.wfile.flush()


class Server(socketserver.TCPServer):
    allow_reuse_address = True

    def __init__(
        self,
        address: tuple[str, int],
        model: Path = SIM_MODEL,
        servo_specs: Path = SERVO_SPECS,
        realtime: bool = False,
        view: View | None = None,
    ) -> None:
        super().__init__(address, Handler)
        self.model = model
        self.servo_specs = servo_specs
        self.realtime = realtime
        self.view = view


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="horibot 시뮬레이션 서버 (0033)")
    parser.add_argument("--host", default="127.0.0.1", help="파이의 컨트롤러를 붙이려면 0.0.0.0")
    parser.add_argument("--port", type=int, default=5600, help="0이면 빈 포트를 고른다")
    parser.add_argument(
        "--realtime", action="store_true", help="벽시계에 맞춰 진행한다 (뷰어·펜던트)"
    )
    parser.add_argument("--model", type=Path, default=SIM_MODEL, help="설계가 쓴 MJCF")
    parser.add_argument("--servos", type=Path, default=SERVO_SPECS, help="서보 사양 (멈춤 토크)")
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="MuJoCo 창에 팔을 그린다 (보기 모델이 먼저 있어야 한다)",
    )
    parser.add_argument(
        "--view-model", type=Path, default=VIEW_MODEL, help="설계가 쓴 보기 모델 (mjcf_view)"
    )
    args = parser.parse_args(argv)
    view = None
    if args.viewer:
        view = View(args.view_model)
        view.show()
    try:
        with Server((args.host, args.port), args.model, args.servos, args.realtime, view) as server:
            print(f"listening {server.server_address[1]}", flush=True)
            server.serve_forever()
    finally:
        if view is not None:
            view.close()
