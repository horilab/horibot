// 화면 하나에 허용 신호 하나: 브라우저가 알리는 "화면이 스스로 떼는 때"(0048의 2)에 묶는다.
// 키보드(PC)는 Space를 누르는 동안이 허용이고, Esc는 정지다 (정지는 App이 받는다).

import { useEffect, useMemo } from "react";

import type { Commander } from "../link/link";
import { update, usePendant } from "../store/store";
import { EnableSignal } from "./enable";

/** 지금 허용을 눌러도 되는가: 연결이 살아 있고, 화면이 보이고, 포커스가 있다 */
export function mayHold(): boolean {
  const store = usePendant.getState();
  return (
    store.link === "open" &&
    !store.lost &&
    document.visibilityState === "visible" &&
    document.hasFocus()
  );
}

export function useEnableSignal(commander: Commander): EnableSignal {
  const signal = useMemo(
    () =>
      new EnableSignal(
        (held) => commander.post({ type: "enable", body: { held } }),
        mayHold,
        (held) => update.holding(held),
      ),
    [commander],
  );

  useEffect(() => {
    const hidden = () => {
      if (document.visibilityState !== "visible") signal.release("hidden");
    };
    const frozen = () => signal.release("hidden");
    const blur = () => signal.release("blur");
    const pagehide = () => signal.release("pagehide");
    const turned = () => signal.release("turned");
    const keyDown = (event: KeyboardEvent) => {
      if (event.code !== "Space" || typingInto(event.target)) return;
      event.preventDefault();
      if (!event.repeat) signal.press();
    };
    const keyUp = (event: KeyboardEvent) => {
      if (event.code !== "Space" || typingInto(event.target)) return;
      event.preventDefault();
      signal.release("up");
    };
    document.addEventListener("visibilitychange", hidden);
    document.addEventListener("freeze", frozen);
    window.addEventListener("blur", blur);
    window.addEventListener("pagehide", pagehide);
    window.addEventListener("keydown", keyDown);
    window.addEventListener("keyup", keyUp);
    screen.orientation?.addEventListener("change", turned);
    const unsubscribe = usePendant.subscribe((store) => {
      if (store.lost) signal.release("link");
    });
    return () => {
      document.removeEventListener("visibilitychange", hidden);
      document.removeEventListener("freeze", frozen);
      window.removeEventListener("blur", blur);
      window.removeEventListener("pagehide", pagehide);
      window.removeEventListener("keydown", keyDown);
      window.removeEventListener("keyup", keyUp);
      screen.orientation?.removeEventListener("change", turned);
      unsubscribe();
      signal.release("gone");
    };
  }, [signal]);

  return signal;
}

/** 글을 쓰는 칸에서는 Space와 글자 키가 글자다 */
export function typingInto(target: EventTarget | null): boolean {
  return (
    target instanceof HTMLElement &&
    (target.isContentEditable || target.tagName === "INPUT" || target.tagName === "TEXTAREA")
  );
}
