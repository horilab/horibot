// 화면의 상태 저장 (zustand, 0048의 9): 받은 상태와 이벤트, 연결, 이 화면이 허용을 누르고 있는지.
// 값을 바꾸는 것은 연결(link)과 허용 신호(hold)뿐이고, 칸들은 읽기만 한다.

import { create } from "zustand";

import type { Event, State, Welcome } from "@horibot/contract";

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
}

export const usePendant = create<PendantStore>()(() => ({
  link: "connecting",
  stateAt: 0,
  lost: true,
  recent: [],
  holding: false,
  holdingSince: 0,
}));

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
  /** 끊겼는지 다시 본다 (화면이 0.1초마다 부른다). 끊겼으면 참 */
  checkLost(now: number): boolean {
    const store = usePendant.getState();
    const lost = store.link !== "open" || now - store.stateAt > LOST_MS;
    if (lost !== store.lost) usePendant.setState({ lost });
    return lost;
  },
};
