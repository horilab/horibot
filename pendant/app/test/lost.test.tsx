// 끊김 띠와 "꺼도 된다" (0048의 2, 3): 끊김 띠는 마지막으로 받은 상태로 그때 팔이 어땠는지에 맞춰 쓰고, "꺼도
// 된다"는 연결이 닫혀도 흐름 칸에 남는다.

import { act, cleanup, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test } from "vitest";

import type { Client, State } from "@horibot/contract";

import { FlowCard } from "../src/features/FlowCard";
import { LostBar } from "../src/features/LostBar";
import type { Commander } from "../src/link/link";
import { update, usePendant } from "../src/store/store";
import { ME, example, welcome } from "./examples";

const OFF = example<State>("24_state_off.json");
const PHONE: Client = { kind: "pendant", name: "폰", session: ME };
const APP: Client = { kind: "robot_module", name: "젠가", session: 9 };

/** 끊긴 화면: 아무것도 보내지 못한다 */
const nobody: Commander = {
  post: () => false,
  request: () => Promise.reject(new Error("연결되어 있지 않다")),
};

/** 이 상태를 마지막으로 받고 끊겼다 */
function lostAfter(patch: Partial<State>) {
  usePendant.setState({
    link: "open",
    linkDetail: undefined,
    lost: true,
    welcome: welcome(),
    state: { ...OFF, reason: null, ...patch },
  });
}

function bar(): string {
  return screen.getByTestId("lost-bar").textContent ?? "";
}

beforeEach(() => {
  usePendant.setState({ poweredOff: undefined, holding: false, note: undefined });
});
afterEach(cleanup);

test("이 화면의 허용으로 움직이던 중에 끊기면 컨트롤러가 세운다고 쓴다", () => {
  lostAfter({ phase: "waking", motion: "moving", control: PHONE, enable: PHONE });
  render(<LostBar />);
  expect(bar()).toContain("0.2초 안에 서게 되어 있다");
});

test("허용 없이 움직이던 중에 끊기면 이 화면의 정지가 닿지 않는다고 쓴다", () => {
  lostAfter({ phase: "ready", mode: "auto", motion: "moving", control: APP });
  render(<LostBar />);
  expect(bar()).toContain("정지는 지금 닿지 않는다");
  expect(bar()).not.toContain("0.2초");
});

test("팔이 서 있었으면 다시 붙는다고만 쓴다", () => {
  lostAfter({});
  render(<LostBar />);
  expect(bar()).toContain("다시 붙는 중");
  expect(bar()).not.toContain("0.2초");
  expect(bar()).not.toContain("닿지 않는다");
});

test("판이 달라 인사를 받지 않으면 다시 붙는다고 하지 않고 새로 고치라고 쓴다", () => {
  usePendant.setState({
    link: "refused",
    linkDetail: "API 판이 다르다 (컨트롤러 0.9, 손님 0.5)",
    lost: true,
    welcome: undefined,
    state: undefined,
  });
  render(<LostBar />);
  expect(bar()).toContain("API 판이 다르다");
  expect(bar()).toContain("새로 고친다");
  expect(bar()).not.toContain("다시 붙는 중");
});

test("꺼도 된다를 받으면 연결이 닫혀도 흐름 칸에 남고, 다시 인사를 받으면 지운다", () => {
  usePendant.setState({ link: "open", lost: false, welcome: welcome(), state: OFF });
  render(
    <>
      <LostBar />
      <FlowCard commander={nobody} />
    </>,
  );
  act(() => {
    update.event({
      kind: "power_off",
      uploaded: true,
      detail: "꺼도 된다: 파이를 끈다. 서보 전원의 + 플러그를 빼고 멀티탭을 끈다",
    });
    update.link("closed");
  });
  expect(screen.getByTestId("power-off").textContent).toContain("멀티탭을 끈다");
  expect(screen.queryByTestId("lost-bar")).toBeNull();
  act(() => update.welcome(welcome()));
  expect(screen.queryByTestId("power-off")).toBeNull();
});
