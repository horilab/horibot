// PC 키 (0048의 4의 넓은 배치): 조그 한 줄의 −와 +, 고름 바꾸기, 그리퍼. Space(허용)와 Esc(정지)는 따로 받는다.
// 키는 글자 배치와 상관없이 자리(KeyboardEvent.code)로 본다: 한글 입력 상태에서도 같다.

import type { Command, GripperState } from "@horibot/contract";
import { SPEEDS, STEPS } from "@horibot/panels";

import type { JogChoice } from "../store/store";
import type { Push } from "./drive";

/** 줄마다 −, + 키 */
export const ROW_KEYS: Readonly<Record<string, Push>> = {
  KeyA: { row: 0, sign: -1 },
  KeyD: { row: 0, sign: 1 },
  KeyS: { row: 1, sign: -1 },
  KeyW: { row: 1, sign: 1 },
  KeyF: { row: 2, sign: -1 },
  KeyR: { row: 2, sign: 1 },
  KeyQ: { row: 3, sign: -1 },
  KeyE: { row: 3, sign: 1 },
  ArrowDown: { row: 4, sign: -1 },
  ArrowUp: { row: 4, sign: 1 },
  ArrowLeft: { row: 5, sign: -1 },
  ArrowRight: { row: 5, sign: 1 },
};

/** 조그 칸에 보일 줄마다 [−, +] 키 이름 */
export const ROW_KEY_NAMES: readonly (readonly [string, string])[] = [
  ["A", "D"],
  ["S", "W"],
  ["F", "R"],
  ["Q", "E"],
  ["↓", "↑"],
  ["←", "→"],
];

/** 고름을 바꾸는 키 → 바뀐 고름. 고름 키가 아니면 없다 */
export function choiceKey(code: string, choice: JogChoice): Partial<JogChoice> | undefined {
  const shift = (by: number) => {
    if (choice.mode === "move") {
      const k = Math.min(SPEEDS.length - 1, Math.max(0, SPEEDS.indexOf(choice.speed) + by));
      return { speed: SPEEDS[k] };
    }
    const k = Math.min(STEPS.length - 1, Math.max(0, STEPS.indexOf(choice.step) + by));
    return { step: STEPS[k] };
  };
  switch (code) {
    case "KeyY":
      return { kind: choice.kind === "joint" ? "cartesian" : "joint" };
    case "KeyX":
      return { frame: choice.frame === "base" ? "tool" : "base" };
    case "Minus":
    case "NumpadSubtract":
      return { mode: choice.mode === "move" ? "step" : "move" };
    case "BracketLeft":
      return shift(-1);
    case "BracketRight":
      return shift(1);
    default:
      return undefined;
  }
}

/** 그리퍼를 다 벌린 폭에서 이만큼 [mm] 안이면 열려 있다고 보고 잡는다 (게임패드의 RT와 같다, 0043) */
const OPEN_WITHIN_MM = 2;

/** 그리퍼 하나 누름 (G 키): 다 열려 있으면 잡고, 아니면 다 편다 */
export function gripperToggle(
  gripper: GripperState | null | undefined,
  maxWidth: number | null | undefined,
): Command {
  const open = gripper != null && maxWidth != null && gripper.width_mm >= maxWidth - OPEN_WITHIN_MM;
  return open
    ? { type: "gripper_grasp", body: { width_mm: 0, queued: false } }
    : { type: "gripper_open", body: { queued: false } };
}
