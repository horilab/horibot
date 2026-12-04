// 연결 (0048의 9): 인사, 받을 상태, 번호로 답 맞추기, 끊기면 다시 붙기, 판이 맞지 않으면 멈추기.

import { afterEach, beforeEach, expect, test, vi } from "vitest";

import type { Event, Reply, State, Welcome } from "@horibot/contract";
import { API_VERSION } from "@horibot/contract";

import {
  Link,
  PING_MS,
  RETRY_MS,
  apiUrl,
  type LinkListener,
  type LinkStatus,
} from "../src/link/link";
import { welcome as exampleWelcome } from "./examples";

class FakeSocket {
  static made: FakeSocket[] = [];
  readyState = 0;
  sent: Record<string, unknown>[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((message: { data: string }) => void) | null = null;
  onclose: ((close: { code: number; reason: string }) => void) | null = null;

  constructor(readonly url: string) {
    FakeSocket.made.push(this);
  }
  send(data: string) {
    this.sent.push(JSON.parse(data) as Record<string, unknown>);
  }
  close(code = 1000, reason = "") {
    if (this.readyState === 3) return;
    this.readyState = 3;
    this.onclose?.({ code, reason });
  }
  open() {
    this.readyState = 1;
    this.onopen?.();
  }
  push(message: Record<string, unknown>) {
    this.onmessage?.({ data: JSON.stringify({ seq: 0, t: 0, ...message }) });
  }
}

const WELCOME: Welcome = {
  kind: "welcome",
  api_version: API_VERSION,
  session: 7,
  robot: "horibot",
  tool: "평행 그리퍼",
  controller: "horibot-controller 0.1.0",
  backend: "sim",
  kinematics_hash: "00000000",
  collision_hash: "00000000",
  installation_hash: "00000000",
  calibration_hash: "none",
  base: exampleWelcome().base,
  poses: ["home"],
  limits: exampleWelcome().limits,
  geometry: exampleWelcome().geometry,
  cameras: exampleWelcome().cameras,
};

function setup() {
  const seen = {
    statuses: [] as [LinkStatus, string | undefined][],
    welcome: undefined as Welcome | undefined,
    states: [] as State[],
    events: [] as Event[],
    latency: [] as [number, number][],
  };
  const listener: LinkListener = {
    status: (status, detail) => seen.statuses.push([status, detail]),
    welcome: (welcome) => (seen.welcome = welcome),
    state: (state) => seen.states.push(state),
    event: (event) => seen.events.push(event),
    latency: (rtt, offset) => seen.latency.push([rtt, offset]),
  };
  const link = new Link(
    { url: "ws://robot/api", name: "폰", stateHz: 20 },
    listener,
    (url) => new FakeSocket(url) as unknown as WebSocket,
  );
  return { link, seen };
}

/** 기다리던 답이 이어지게 한다 */
const settle = async () => {
  for (let i = 0; i < 5; i++) await Promise.resolve();
};

beforeEach(() => {
  FakeSocket.made = [];
  vi.useFakeTimers();
});
afterEach(() => vi.useRealTimers());

test("열면 인사하고, 답을 받으면 상태를 청한다", async () => {
  const { link, seen } = setup();
  link.start();
  const socket = FakeSocket.made[0]!;
  expect(socket.url).toBe("ws://robot/api");
  socket.open();
  expect(socket.sent[0]).toMatchObject({
    id: 1,
    seq: 0,
    type: "hello",
    body: { api_version: API_VERSION, client: "pendant", name: "폰" },
  });
  socket.push({ id: 1, type: "reply", body: { code: "ok", result: WELCOME } });
  await settle();
  expect(seen.welcome?.session).toBe(7);
  expect(socket.sent[1]).toEqual({
    seq: 1,
    t: expect.any(Number),
    type: "subscribe",
    body: { state_hz: 20 },
  });
  expect(seen.statuses.at(-1)).toEqual(["open", undefined]);
  link.stop();
});

test("번호로 답을 맞추고, 상태와 이벤트를 넘긴다", async () => {
  const { link, seen } = setup();
  link.start();
  const socket = FakeSocket.made[0]!;
  socket.open();
  socket.push({ id: 1, type: "reply", body: { code: "ok", result: WELCOME } });
  await settle();
  const wake = link.request({ type: "wake" });
  const rest = link.request({ type: "rest" });
  // 인사 뒤 바로 핑(2)이 먼저 간다
  expect(socket.sent.slice(2).map((m) => [m.id, m.type])).toEqual([
    [2, "ping"],
    [3, "wake"],
    [4, "rest"],
  ]);
  const refused: Reply = { code: "bad_state", detail: "허용을 누른 채" };
  socket.push({ id: 4, type: "reply", body: refused });
  socket.push({ id: 3, type: "reply", body: { code: "ok" } });
  await expect(wake).resolves.toEqual({ code: "ok" });
  await expect(rest).resolves.toEqual(refused);
  socket.push({ type: "event", body: { kind: "mode_changed", mode: "auto" } });
  expect(seen.events).toEqual([{ kind: "mode_changed", mode: "auto" }]);
  expect(link.post({ type: "stop" })).toBe(true);
  expect(socket.sent.at(-1)).toMatchObject({ type: "stop" });
  expect(socket.sent.at(-1)).not.toHaveProperty("id");
  link.stop();
});

test("끊기면 기다리던 답을 실패로 끝내고 0.5초 뒤 다시 붙는다", async () => {
  const { link, seen } = setup();
  link.start();
  const first = FakeSocket.made[0]!;
  first.open();
  first.push({ id: 1, type: "reply", body: { code: "ok", result: WELCOME } });
  await settle();
  const waiting = link.request({ type: "wake" });
  first.close(1006, "");
  await expect(waiting).rejects.toThrow();
  expect(link.post({ type: "stop" })).toBe(false);
  expect(seen.statuses.at(-1)?.[0]).toBe("closed");
  vi.advanceTimersByTime(RETRY_MS[0]! - 1);
  expect(FakeSocket.made).toHaveLength(1);
  vi.advanceTimersByTime(1);
  expect(FakeSocket.made).toHaveLength(2);
  const second = FakeSocket.made[1]!;
  second.open();
  expect(second.sent[0]).toMatchObject({ id: 1, seq: 0, type: "hello" });
  link.stop();
});

test("판이 맞지 않아 인사를 받지 않으면 그 까닭을 알리고 다시 붙지 않는다", async () => {
  const { link, seen } = setup();
  link.start();
  const socket = FakeSocket.made[0]!;
  socket.open();
  socket.push({
    id: 1,
    type: "reply",
    body: { code: "bad_value", detail: "API 판이 다르다 (컨트롤러 0.9, 손님 0.5)" },
  });
  await settle();
  expect(seen.statuses.at(-1)).toEqual(["refused", "API 판이 다르다 (컨트롤러 0.9, 손님 0.5)"]);
  vi.advanceTimersByTime(10_000);
  expect(FakeSocket.made).toHaveLength(1);
});

test("인사 뒤 1초마다 핑을 보내고, 답으로 왕복 시간과 컨트롤러 시계의 차를 알린다", async () => {
  const { link, seen } = setup();
  link.start();
  const socket = FakeSocket.made[0]!;
  socket.open();
  socket.push({ id: 1, type: "reply", body: { code: "ok", result: WELCOME } });
  await settle();
  const ping = socket.sent[2]!;
  expect(ping).toMatchObject({ id: 2, type: "ping" });
  expect(ping).not.toHaveProperty("body");
  // 컨트롤러 시계가 이 기기보다 5초 앞선다
  socket.push({ id: 2, type: "reply", t: Date.now() + 5000, body: { code: "ok" } });
  expect(seen.latency).toHaveLength(1);
  const [rtt, offset] = seen.latency[0]!;
  expect(rtt).toBeGreaterThanOrEqual(0);
  expect(Math.abs(offset - 5000)).toBeLessThan(50);
  vi.advanceTimersByTime(PING_MS);
  expect(socket.sent.at(-1)).toMatchObject({ id: 3, type: "ping" });
  // 끊기면 그친다
  socket.close(1006, "");
  const sent = socket.sent.length;
  vi.advanceTimersByTime(PING_MS * 3);
  expect(socket.sent).toHaveLength(sent);
  link.stop();
});

test("페이지 주소에서 API 주소를 만든다", () => {
  expect(apiUrl({ protocol: "http:", host: "hori1.local:5700" })).toBe("ws://hori1.local:5700/api");
  expect(apiUrl({ protocol: "https:", host: "robot.example" })).toBe("wss://robot.example/api");
});
