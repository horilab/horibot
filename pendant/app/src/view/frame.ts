// 상태 → 3D가 장마다 읽는 값 (0048의 5, 9). 상태는 초당 20번 오지만 3D는 그릴 것이 바뀐 때만 다시 그린다:
// 가만히 있는 팔을 초당 20번 그리면 폰의 배터리와 열만 쓴다.

import type { State } from "@horibot/contract";
import type { Push, SceneFrame } from "@horibot/scene";

let last: { state: State; frame: SceneFrame } | undefined;

/** 상태에서 3D가 읽는 값 (같은 상태면 같은 값을 돌려준다) */
export function frameOf(state: State | undefined): SceneFrame | undefined {
  if (!state) return undefined;
  if (last?.state === state) return last.frame;
  const frame: SceneFrame = {
    links: state.links ?? undefined,
    tcp: state.tcp ?? undefined,
    gripperWidth: state.gripper?.width_mm,
    toolAxes: state.jog.tool_axes ?? undefined,
    near: state.jog.near?.points_mm ?? undefined,
  };
  last = { state, frame };
  return frame;
}

/** 3D에 그릴 것을 글 하나로: 이 글이 바뀔 때만 다시 그린다 */
export function sceneKey(state: State | undefined): string {
  if (!state) return "";
  const jog = state.jog;
  return JSON.stringify([
    state.links,
    state.gripper?.width_mm,
    jog.near?.points_mm,
    jog.tool_axes,
    jog.kind,
    jog.frame,
    jog.input,
    state.phase,
  ]);
}

/** 3D의 화살표에서 진하게 할 줄: 이 화면이 미는 줄, 아니면 다른 기기(게임패드)가 미는 가장 큰 축 */
export function pushedRow(local: Push | undefined, state: State | undefined): Push | undefined {
  if (local) return local;
  const input = state?.jog.input;
  if (!input) return undefined;
  let best: Push | undefined;
  let size = 0.05;
  input.forEach((value, row) => {
    if (Math.abs(value) > size) {
      size = Math.abs(value);
      best = { row, sign: value > 0 ? 1 : -1 };
    }
  });
  return best;
}
