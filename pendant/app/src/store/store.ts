// 화면의 상태 저장 (zustand, 0048의 9): 받은 상태와 이벤트, 연결과 왕복 시간, 이 화면이 허용을 누르고 있는지, 이
// 화면의 조그 고름과 보이는 칸. 값은 `update`로만 바꾼다: 연결(link), 허용 신호(hold), 조그 고름(jog)과 칸 고르기.

import { create } from "zustand";

import type {
  Event,
  JogFrame,
  JogKind,
  JogMode,
  JogSpeed,
  State,
  StepSize,
  Welcome,
} from "@horibot/contract";

import type { Push } from "../jog/drive";
import type { LinkStatus } from "../link/link";

/** 상태가 이만큼 오지 않으면 끊긴 것으로 보인다 [ms] (0048의 2) */
export const LOST_MS = 500;
/** 최근 일로 남기는 이벤트 수 */
const RECENT = 100;

export interface Recent {
  /** 받은 때 (이 기기의 시계) [ms] */
  at: number;
  event: Event;
}

export interface Note {
  /** 생긴 때 (performance.now): 상태를 받은 때와 견주어 지운다 */
  at: number;
  text: string;
}

/** 이 화면의 조그 고름 (0048의 4): 조그를 보낼 때마다 같이 간다. 게임패드가 조종하면 상태의 고름을 보이기만 한다 */
export interface JogChoice {
  kind: JogKind;
  frame: JogFrame;
  mode: JogMode;
  speed: JogSpeed;
  step: StepSize;
}

/** 처음 고름: 게임패드와 같다 (관절, 베이스 기준, 이동 느림, 정밀 작게, 0043) */
export const FIRST_JOG: JogChoice = {
  kind: "joint",
  frame: "base",
  mode: "move",
  speed: "slow",
  step: "small",
};

/** 좁은 배치의 하는 칸 (0048의 1): 조그, 자세, 그리퍼, 상태. 기록은 만드는 차례 7에서 */
export type Tab = "jog" | "poses" | "gripper" | "status";

export interface PendantStore {
  link: LinkStatus;
  /** 닫힌 까닭 (컨트롤러가 인사를 받지 않았을 때 등) */
  linkDetail?: string;
  welcome?: Welcome;
  state?: State;
  /** 마지막 상태를 받은 때 (performance.now) */
  stateAt: number;
  /** 연결이 끊겼거나 상태가 0.5초 넘게 오지 않았다 */
  lost: boolean;
  /** 최근 이벤트 (새것이 앞) */
  recent: Recent[];
  /** 받지 않은 명령의 답 (흐름 칸에 잠깐 보인다) */
  note?: Note;
  /** 이 화면이 허용 신호를 보내고 있다 */
  holding: boolean;
  /** 허용을 누르기 시작한 때 (performance.now) */
  holdingSince: number;
  /** 받은 "꺼도 된다"의 글 (끄기의 끝, 0048의 3): 연결이 닫혀도 흐름 칸에 남기고, 다시 인사를 받으면 지운다 */
  poweredOff?: string;
  /** 마지막 핑의 왕복 시간 [ms] */
  rttMs?: number;
  /** 컨트롤러 시계 - 이 기기 시계 [ms] (핑으로 어림, 오차는 왕복의 반) */
  clockOffsetMs?: number;
  jog: JogChoice;
  /** 이동 조그로 미는 방향 (조그 칸이 누른 버튼을 보인다) */
  pushing?: Push;
  /** 좁은 배치에서 보이는 하는 칸 */
  tab: Tab;
  /** 좁은 배치의 보는 칸: 3D("3d")나 카메라 이름 (0048의 1의 3) */
  seen: string;
}

export const usePendant = create<PendantStore>()(() => ({
  link: "connecting",
  stateAt: 0,
  lost: true,
  recent: [],
  holding: false,
  holdingSince: 0,
  jog: FIRST_JOG,
  tab: "jog",
  seen: "3d",
}));

/** 팔을 움직이는 버튼을 눌러도 되는가: 허용을 누르고, 컨트롤러가 받았고, 끊기지 않았다 (두 손가락 규칙, 0048의 2) */
export function armed(store: PendantStore): boolean {
  return store.holding && enableEffective(store) && !store.lost;
}

/** 이 화면의 허용이 컨트롤러에 받아졌다 (상태의 허용을 쥔 쪽이 이 연결이다) */
export function enableEffective(store: Pick<PendantStore, "state" | "welcome">): boolean {
  const session = store.state?.enable?.session;
  return session != null && session === store.welcome?.session;
}

/** 값을 바꾸는 쪽(연결, 허용 신호)이 부른다 */
export const update = {
  link(status: LinkStatus, detail?: string) {
    usePendant.setState(
      status === "open"
        ? { link: status, linkDetail: detail }
        : { link: status, linkDetail: detail, lost: true },
    );
  },
  welcome(welcome: Welcome) {
    usePendant.setState({ welcome, poweredOff: undefined });
  },
  state(state: State) {
    usePendant.setState({ state, stateAt: performance.now() });
  },
  event(event: Event) {
    usePendant.setState((store) => ({
      recent: [{ at: Date.now(), event }, ...store.recent].slice(0, RECENT),
      ...(event.kind === "power_off" ? { poweredOff: event.detail } : {}),
    }));
  },
  note(text: string) {
    usePendant.setState({ note: { at: performance.now(), text } });
  },
  holding(holding: boolean) {
    usePendant.setState(holding ? { holding, holdingSince: performance.now() } : { holding });
  },
  latency(rttMs: number, clockOffsetMs: number) {
    usePendant.setState({ rttMs, clockOffsetMs });
  },
  jog(change: Partial<JogChoice>) {
    usePendant.setState((store) => ({ jog: { ...store.jog, ...change } }));
  },
  pushing(pushing: Push | undefined) {
    usePendant.setState({ pushing });
  },
  tab(tab: Tab) {
    usePendant.setState({ tab });
  },
  /** 끊겼는지 다시 본다 (화면이 0.1초마다 부른다). 끊겼으면 참 */
  checkLost(now: number): boolean {
    const store = usePendant.getState();
    const lost = store.link !== "open" || now - store.stateAt > LOST_MS;
    if (lost !== store.lost) usePendant.setState({ lost });
    return lost;
  },
};
