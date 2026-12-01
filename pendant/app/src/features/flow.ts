// 흐름의 자리와 갈 자세를 읽는 함수 (칸들과 시험이 같이 쓴다).

import type { State, Welcome } from "@horibot/contract";

/** 자세 칸에 "가기"를 둘 자세: 쉬는 자세는 쉬러 가기(흐름 칸)가 선반에 앉는 길로 간다 */
export function goablePoses(welcome: Welcome | undefined): string[] {
  return (welcome?.poses ?? []).filter((name) => name !== "rest");
}

/** 허용을 놓거나 신호가 끊겨 길 위에 서서 기다린다: 같은 명령이 이어서다 (0048의 8) */
export function waitingOnPath(state: State): boolean {
  return (
    state.motion === "paused" ||
    state.reason?.kind === "enable_released" ||
    state.reason?.kind === "enable_lost"
  );
}
