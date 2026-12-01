// 떨 때 (0048의 2): 알림은 모두 화면(상태 띠, 까닭 카드, 흐름 칸의 짧은 글, 끊김 띠, 허용 버튼 둘레의 색)이 맡고,
// 떨림은 로봇 옆에서 폰을 들고 팔을 볼 때를 위해 진짜 문제 둘에만 쓴다. 자주 떨면 정작 봐야 할 떨림도 흘려듣는다.
//
// 1. 팔에 문제가 생겨 섰다 (보호 정지, 과열, 고장): 사람이 확인해야 다시 움직인다. 페이지를 열 때 이미 있던 문제에는
//    떨지 않는다 (화면에 보인다).
// 2. 허용을 쥔 쪽 없이 팔이 움직이던 중(응용 등)에 상태가 1초 넘게 오지 않는다: 그동안 이 화면의 정지가 닿지 않는다.
//    허용을 쥔 쪽이 있으면 그쪽이 놓아 세우고, 이 화면이 쥐었으면 컨트롤러가 0.2초 안에 세우니 떨지 않는다.

import type { ReasonKind, State } from "@horibot/contract";

/** 사람이 확인해야 다시 움직이는 까닭 */
const PROBLEMS: ReadonlySet<ReasonKind> = new Set<ReasonKind>([
  "protective_stop",
  "overheat",
  "fault",
]);

/** 허용 없이 움직이던 팔을 두고 상태가 이만큼 오지 않으면 떤다 [ms] */
export const UNGUARDED_LOST_MS = 1000;

/** 허용을 쥔 쪽 없이 팔이 움직인다: 세우는 것은 정지 버튼뿐이다 */
export function unguardedMotion(state: State | undefined): boolean {
  return state?.motion === "moving" && state.enable == null;
}

export class Alarm {
  /** 마지막으로 본 문제가 생긴 때 */
  private problemAt: number | undefined;
  /** 이 페이지에서 상태를 받은 적이 있다 */
  private primed = false;
  /** 이번 끊김에 이미 떨었다 */
  private lostBuzzed = false;

  constructor(private readonly buzz: () => void) {}

  /** 상태를 받았다 */
  state(state: State): void {
    const reason = state.reason;
    if (reason && PROBLEMS.has(reason.kind) && reason.at_ms !== this.problemAt) {
      this.problemAt = reason.at_ms;
      if (this.primed) this.buzz();
    }
    this.primed = true;
    this.lostBuzzed = false;
  }

  /**
   * 0.1초마다 본다. heardAt은 마지막 상태를 받은 때와 화면이 다시 보인 때 가운데 늦은 것이다: 가려진 동안은 세지
   * 않는다 (보지 않는 화면이고, 다시 보이면 밀린 상태가 곧 온다).
   */
  tick(now: number, heardAt: number, last: State | undefined, visible: boolean): void {
    if (this.lostBuzzed || !visible || !unguardedMotion(last)) return;
    if (now - heardAt > UNGUARDED_LOST_MS) {
      this.lostBuzzed = true;
      this.buzz();
    }
  }
}
