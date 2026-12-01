// 떨 때 (0048의 2): 진짜 문제 둘에만 떤다. 팔에 문제가 생겨 섰을 때와, 허용 없이 움직이던 팔을 두고 끊겼을 때다.

import { expect, test } from "vitest";

import type { Client, Reason, State } from "@horibot/contract";

import { Alarm, UNGUARDED_LOST_MS } from "../src/hold/alarm";
import { ME, example } from "./examples";

const OFF = example<State>("24_state_off.json");
const PHONE: Client = { kind: "pendant", name: "폰", session: ME };
const APP: Client = { kind: "robot_module", name: "젠가", session: 9 };

function state(patch: Partial<State>): State {
  return { ...OFF, reason: null, ...patch };
}

function reason(kind: Reason["kind"], at_ms: number, by?: Client): Reason {
  return { kind, detail: "시험", at_ms, by };
}

function counted() {
  const seen = { buzzes: 0 };
  const alarm = new Alarm(() => {
    seen.buzzes += 1;
  });
  return { alarm, seen };
}

test("평소 조종에는 떨지 않는다", () => {
  const { alarm, seen } = counted();
  alarm.state(state({}));
  alarm.state(state({ phase: "waking", motion: "moving", control: PHONE, enable: PHONE }));
  alarm.state(
    state({
      phase: "waking",
      motion: "paused",
      control: PHONE,
      reason: reason("enable_released", 10, PHONE),
    }),
  );
  alarm.state(state({ phase: "ready", reason: reason("client_action", 20, PHONE) }));
  alarm.state(state({ phase: "ready", reason: reason("blocked", 30) }));
  alarm.state(state({ phase: "ready", reason: reason("jog_stopped", 40) }));
  expect(seen.buzzes).toBe(0);
});

test("팔에 문제가 생겨 서면 한 번 떨고, 새 문제마다 다시 떤다", () => {
  const { alarm, seen } = counted();
  alarm.state(state({ phase: "ready" }));
  const stopped = state({
    phase: "ready",
    safety: "stopped",
    reason: reason("protective_stop", 100),
  });
  alarm.state(stopped);
  alarm.state(stopped);
  expect(seen.buzzes).toBe(1);
  alarm.state(state({ phase: "ready", safety: "stopped", reason: reason("overheat", 200) }));
  expect(seen.buzzes).toBe(2);
  alarm.state(state({ phase: "ready" }));
  alarm.state(state({ phase: "ready", safety: "fault", reason: reason("fault", 300) }));
  expect(seen.buzzes).toBe(3);
});

test("페이지를 열 때 이미 있던 문제에는 떨지 않는다", () => {
  const { alarm, seen } = counted();
  const fault = state({ phase: "ready", safety: "fault", reason: reason("fault", 100) });
  alarm.state(fault);
  alarm.state(fault);
  expect(seen.buzzes).toBe(0);
});

test("허용 없이 움직이던 팔을 두고 상태가 1초 넘게 오지 않으면 한 번 떤다", () => {
  const { alarm, seen } = counted();
  const moving = state({ phase: "ready", mode: "auto", motion: "moving", control: APP });
  alarm.state(moving);
  alarm.tick(UNGUARDED_LOST_MS, 0, moving, true);
  expect(seen.buzzes).toBe(0);
  alarm.tick(UNGUARDED_LOST_MS + 100, 0, moving, true);
  alarm.tick(5000, 0, moving, true);
  expect(seen.buzzes).toBe(1);
  // 다시 붙은 뒤 또 끊기면 다시 떤다
  alarm.state(moving);
  alarm.tick(6000, 5500, moving, true);
  alarm.tick(6600, 5500, moving, true);
  expect(seen.buzzes).toBe(2);
});

test("허용을 쥔 쪽이 있거나 팔이 서 있으면 끊겨도 떨지 않는다", () => {
  const { alarm, seen } = counted();
  const held = state({ phase: "waking", motion: "moving", control: PHONE, enable: PHONE });
  alarm.state(held);
  alarm.tick(5000, 0, held, true);
  const still = state({ phase: "ready" });
  alarm.state(still);
  alarm.tick(10_000, 0, still, true);
  expect(seen.buzzes).toBe(0);
});

test("화면이 가려진 동안은 세지 않고, 다시 보인 때부터 센다", () => {
  const { alarm, seen } = counted();
  const moving = state({ phase: "ready", mode: "auto", motion: "moving", control: APP });
  alarm.state(moving);
  alarm.tick(5000, 0, moving, false);
  expect(seen.buzzes).toBe(0);
  alarm.tick(6500, 6000, moving, true);
  expect(seen.buzzes).toBe(0);
  alarm.tick(7100, 6000, moving, true);
  expect(seen.buzzes).toBe(1);
});
