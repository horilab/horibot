// 조그, 자세, 그리퍼 칸 (0048의 2, 4): 허용을 누르고 컨트롤러가 받았을 때만 움직이는 버튼이 눌리고, 이동은 누르는
// 동안 50 ms마다, 정밀은 누를 때마다 한 걸음, 한 번에 한 줄만. PC 키와 고름 바꾸기, 게임패드가 조종할 때.

import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";

import type { Command, Event, Reply, State } from "@horibot/contract";

import { GripperPanel } from "../src/features/GripperPanel";
import { JogPanel } from "../src/features/JogPanel";
import { PosePanel } from "../src/features/PosePanel";
import { JOG_PERIOD_MS, JogDriver } from "../src/jog/drive";
import { choiceKey, gripperToggle } from "../src/jog/keys";
import { useJog } from "../src/jog/useJog";
import type { Commander } from "../src/link/link";
import { FIRST_JOG, update, usePendant, type JogChoice } from "../src/store/store";
import { ME, example, welcome } from "./examples";

class FakeCommander implements Commander {
  posted: Command[] = [];
  requested: Command[] = [];
  answer: Reply = { code: "ok" };
  post(command: Command) {
    this.posted.push(command);
    return true;
  }
  request(command: Command) {
    this.requested.push(command);
    return Promise.resolve(this.answer);
  }
  jogs(): number[][] {
    return this.posted.flatMap((c) => (c.type === "jog" ? [c.body.axes] : []));
  }
}

/** 준비 상태: 이 화면이 조종하고 허용을 쥐었다 */
function readyState(): State {
  const state = example<State>("29_state_jog_pendant.json");
  const me = { kind: "pendant" as const, name: "폰", session: ME };
  return { ...state, motion: "still", control: me, enable: me, jog: { ...state.jog, near: null } };
}

function setStore(state: State, holding = true) {
  usePendant.setState({
    link: "open",
    lost: false,
    welcome: welcome(),
    state,
    stateAt: performance.now(),
    holding,
    note: undefined,
    jog: FIRST_JOG,
    pushing: undefined,
    recent: [],
  });
}

function Harness({ commander, keys = false }: { commander: Commander; keys?: boolean }) {
  const driver = useJog(commander);
  return <JogPanel driver={driver} keys={keys} />;
}

beforeEach(() => {
  vi.useFakeTimers();
  setStore(readyState());
});
afterEach(() => {
  cleanup();
  vi.useRealTimers();
  vi.restoreAllMocks();
});

test("이동: 누르는 동안 50 ms마다 그 축만 보내고, 떼면 0을 한 번 보낸다", () => {
  const commander = new FakeCommander();
  let choice: JogChoice = FIRST_JOG;
  let allowed = true;
  const driver = new JogDriver(
    commander,
    () => choice,
    () => allowed,
  );
  expect(driver.press({ row: 2, sign: 1 })).toBe(true);
  vi.advanceTimersByTime(JOG_PERIOD_MS * 2);
  expect(commander.jogs()).toEqual([
    [0, 0, 1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
  ]);
  // 다른 줄은 받지 않는다 (한 번에 한 줄)
  expect(driver.press({ row: 0, sign: -1 })).toBe(false);
  expect(driver.changeable).toBe(false);
  driver.release({ row: 2, sign: 1 });
  expect(commander.jogs().at(-1)).toEqual([0, 0, 0, 0, 0, 0]);
  expect(commander.posted.at(-1)).toMatchObject({
    type: "jog",
    body: { kind: "joint", frame: "base", speed: "slow" },
  });
  // 미는 중에 허용이 놓이면 그친다
  choice = { ...FIRST_JOG, kind: "cartesian", speed: "fast" };
  driver.press({ row: 0, sign: -1 });
  expect(commander.posted.at(-1)).toMatchObject({
    body: { kind: "cartesian", axes: [-1, 0, 0, 0, 0, 0], speed: "fast" },
  });
  allowed = false;
  vi.advanceTimersByTime(JOG_PERIOD_MS);
  expect(commander.jogs().at(-1)).toEqual([0, 0, 0, 0, 0, 0]);
  const sent = commander.posted.length;
  vi.advanceTimersByTime(JOG_PERIOD_MS * 4);
  expect(commander.posted).toHaveLength(sent);
  // 허용이 없으면 누르지 못한다
  expect(driver.press({ row: 1, sign: 1 })).toBe(false);
});

test("정밀: 누를 때마다 한 걸음을 보낸다", () => {
  const commander = new FakeCommander();
  const driver = new JogDriver(
    commander,
    () => ({ ...FIRST_JOG, mode: "step", step: "large" }),
    () => true,
  );
  driver.press({ row: 5, sign: -1 });
  driver.release({ row: 5, sign: -1 });
  driver.press({ row: 5, sign: -1 });
  vi.advanceTimersByTime(JOG_PERIOD_MS * 4);
  expect(commander.posted).toEqual([
    {
      type: "jog_step",
      body: { kind: "joint", frame: "base", axes: [0, 0, 0, 0, 0, -1], size: "large" },
    },
    {
      type: "jog_step",
      body: { kind: "joint", frame: "base", axes: [0, 0, 0, 0, 0, -1], size: "large" },
    },
  ]);
});

test("고름 키: Y 관절↔직교, X 베이스↔도구, − 이동↔정밀, [ ] 단 (끝에서 멈춘다)", () => {
  expect(choiceKey("KeyY", FIRST_JOG)).toEqual({ kind: "cartesian" });
  expect(choiceKey("KeyX", FIRST_JOG)).toEqual({ frame: "tool" });
  expect(choiceKey("Minus", FIRST_JOG)).toEqual({ mode: "step" });
  expect(choiceKey("BracketRight", FIRST_JOG)).toEqual({ speed: "normal" });
  expect(choiceKey("BracketLeft", FIRST_JOG)).toEqual({ speed: "slow" });
  const step: JogChoice = { ...FIRST_JOG, mode: "step", step: "large" };
  expect(choiceKey("BracketRight", step)).toEqual({ step: "large" });
  expect(choiceKey("BracketLeft", step)).toEqual({ step: "medium" });
  expect(choiceKey("KeyK", FIRST_JOG)).toBeUndefined();
});

test("G: 다 열려 있으면 잡고, 아니면 다 편다", () => {
  const state = readyState();
  const gripper = state.gripper!;
  expect(gripperToggle({ ...gripper, width_mm: 59 }, 60)).toEqual({
    type: "gripper_grasp",
    body: { width_mm: 0, queued: false },
  });
  expect(gripperToggle({ ...gripper, width_mm: 30 }, 60)).toEqual({
    type: "gripper_open",
    body: { queued: false },
  });
});

test("조그 칸: 허용이 받아졌을 때만 눌리고, 누른 손가락이 나가면 선다", () => {
  const commander = new FakeCommander();
  setStore(readyState(), false);
  render(<Harness commander={commander} />);
  const plus = screen.getByTestId("jog-0-plus");
  expect(plus).toHaveProperty("disabled", true);
  act(() => usePendant.setState({ holding: true }));
  expect(plus).toHaveProperty("disabled", false);
  expect(screen.getByTestId("jog-value-0").textContent).toBe("0.1°");
  fireEvent.pointerDown(plus, { pointerId: 2, pointerType: "touch" });
  expect(plus.dataset.pushed).toBe("true");
  act(() => vi.advanceTimersByTime(JOG_PERIOD_MS));
  fireEvent.pointerLeave(plus, { pointerId: 2, pointerType: "touch" });
  expect(commander.jogs()).toEqual([
    [1, 0, 0, 0, 0, 0],
    [1, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
  ]);
  expect(plus.dataset.pushed).toBe("false");
});

test("조그 칸: 허용을 놓으면 미는 것을 그친다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} />);
  fireEvent.pointerDown(screen.getByTestId("jog-3-minus"), { pointerId: 2, pointerType: "touch" });
  act(() => update.holding(false));
  expect(commander.jogs().at(-1)).toEqual([0, 0, 0, 0, 0, 0]);
  act(() => vi.advanceTimersByTime(JOG_PERIOD_MS * 3));
  expect(commander.jogs()).toHaveLength(2);
});

test("조그 칸: 고름을 바꾸면 줄과 단의 값이 바뀌고, 가까운 짝을 보인다", () => {
  const commander = new FakeCommander();
  const near = example<State>("29_state_jog_pendant.json").jog.near;
  setStore({ ...readyState(), jog: { ...readyState().jog, near } });
  render(<Harness commander={commander} />);
  expect(screen.getByTestId("jog-level").textContent).toBe("느림 5°/s");
  fireEvent.pointerDown(screen.getByTestId("jog-kind-cartesian"), { pointerId: 2 });
  fireEvent.pointerUp(screen.getByTestId("jog-kind-cartesian"), { pointerId: 2 });
  expect(screen.getByTestId("jog-0-plus").textContent).toBe("오른쪽");
  expect(screen.getByTestId("jog-level").textContent).toBe("느림 10 mm/s · 5°/s");
  expect(screen.getByTestId("jog-near").textContent).toContain("책상 24.3 mm");
  expect(screen.getByTestId("jog-near").textContent).toContain("느려짐 71%");
});

test("PC 키: 누르는 동안 그 줄로 가고, 고름 키는 미는 동안 받지 않는다", () => {
  const commander = new FakeCommander();
  render(<Harness commander={commander} keys />);
  expect(screen.getByTestId("jog-0-plus").textContent).toContain("D");
  fireEvent.keyDown(window, { code: "KeyW", key: "w" });
  fireEvent.keyDown(window, { code: "KeyW", key: "w", repeat: true });
  fireEvent.keyDown(window, { code: "KeyY", key: "y" });
  expect(usePendant.getState().jog.kind).toBe("joint");
  act(() => vi.advanceTimersByTime(JOG_PERIOD_MS));
  fireEvent.keyUp(window, { code: "KeyW", key: "w" });
  expect(commander.jogs()).toEqual([
    [0, 1, 0, 0, 0, 0],
    [0, 1, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
  ]);
  fireEvent.keyDown(window, { code: "KeyY", key: "y" });
  expect(usePendant.getState().jog.kind).toBe("cartesian");
  // 창이 포커스를 잃으면 뗀 키의 keyup이 오지 않아도 선다
  fireEvent.keyDown(window, { code: "ArrowLeft", key: "ArrowLeft" });
  act(() => {
    window.dispatchEvent(new Event("blur"));
  });
  expect(commander.jogs().at(-1)).toEqual([0, 0, 0, 0, 0, 0]);
});

test("게임패드가 조종하면 게임패드의 고름을 보이기만 한다", () => {
  const commander = new FakeCommander();
  const gamepad = { kind: "gamepad" as const, name: "게임패드" };
  const state = readyState();
  setStore({
    ...state,
    control: gamepad,
    enable: gamepad,
    jog: { ...state.jog, kind: "cartesian", speed: "normal" },
  });
  render(<Harness commander={commander} />);
  expect(screen.getByTestId("jog-kind").dataset.value).toBe("cartesian");
  expect(screen.getByTestId("jog-kind-joint")).toHaveProperty("disabled", true);
  expect(screen.getByTestId("jog-0-plus")).toHaveProperty("disabled", true);
  fireEvent.keyDown(window, { code: "KeyY", key: "y" });
  expect(usePendant.getState().jog.kind).toBe("joint");
});

test("자세 칸: 쉬는 자세 말고 가기, 적어 두기, 적어 둔 값", async () => {
  const commander = new FakeCommander();
  render(<PosePanel commander={commander} />);
  expect(screen.queryByTestId("pose-go-rest")).toBeNull();
  await act(async () => {
    fireEvent.pointerDown(screen.getByTestId("pose-go-home"), { pointerId: 2 });
    fireEvent.pointerUp(screen.getByTestId("pose-go-home"), { pointerId: 2 });
  });
  expect(commander.requested).toEqual([
    { type: "move_joint", body: { to: { kind: "named", name: "home" } } },
  ]);
  // 적어 두기는 허용 없이 누른다
  act(() => usePendant.setState({ holding: false }));
  expect(screen.getByTestId("pose-go-home")).toHaveProperty("disabled", true);
  await act(async () => {
    fireEvent.pointerDown(screen.getByTestId("pose-note"), { pointerId: 3 });
    fireEvent.pointerUp(screen.getByTestId("pose-note"), { pointerId: 3 });
  });
  expect(commander.requested.at(-1)).toEqual({ type: "note_pose" });
  const noted = example<Event>("35_event_noted.json");
  act(() => update.event(noted));
  expect(screen.getByTestId("pose-noted").textContent).toContain(
    "J1~J6 0.0 -30.0 100.0 20.0 90.0 0.0 °",
  );
});

test("그리퍼 칸: 허용을 누른 채 잡기와 펴기", async () => {
  const commander = new FakeCommander();
  render(<GripperPanel commander={commander} />);
  await act(async () => {
    fireEvent.pointerDown(screen.getByTestId("gripper-grasp"), { pointerId: 2 });
    fireEvent.pointerUp(screen.getByTestId("gripper-grasp"), { pointerId: 2 });
    fireEvent.pointerDown(screen.getByTestId("gripper-open"), { pointerId: 2 });
    fireEvent.pointerUp(screen.getByTestId("gripper-open"), { pointerId: 2 });
  });
  expect(commander.requested).toEqual([
    { type: "gripper_grasp", body: { width_mm: 0, queued: false } },
    { type: "gripper_open", body: { queued: false } },
  ]);
  act(() => usePendant.setState({ holding: false }));
  expect(screen.getByTestId("gripper-grasp")).toHaveProperty("disabled", true);
});
