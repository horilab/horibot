// 흐름의 자리를 읽는 함수 (흐름 칸과 시험이 같이 쓴다).

import type { State } from "@horibot/contract";

/** 허용을 놓거나 신호가 끊겨 길 위에 서서 기다린다: 같은 명령이 이어서다 (0048의 8) */
export function waitingOnPath(state: State): boolean {
  return (
    state.motion === "paused" ||
    state.reason?.kind === "enable_released" ||
    state.reason?.kind === "enable_lost"
  );
}
