// 화면 하나에 조그 입력 하나 (0048의 2, 4): 조그 칸의 버튼과 PC 키가 같이 쓴다. 허용이 놓이거나 끊기면, 창이
// 포커스를 잃으면 미는 것을 그친다 (뗀 키의 keyup이 오지 않을 수 있다).

import { useEffect, useMemo } from "react";

import { send } from "../features/send";
import { typingInto } from "../hold/useEnableSignal";
import type { Commander } from "../link/link";
import { armed, update, usePendant, type PendantStore } from "../store/store";
import { JogDriver } from "./drive";
import { ROW_KEYS, choiceKey, gripperToggle } from "./keys";

/** 이 화면이 조그 고름을 바꿀 수 있는가: 게임패드가 조종하면 그 고름을 보이기만 한다 (0048의 4) */
export function choosable(store: Pick<PendantStore, "state">): boolean {
  return store.state?.control?.kind !== "gamepad";
}

export function useJog(commander: Commander): JogDriver {
  const driver = useMemo(
    () =>
      new JogDriver(
        commander,
        () => usePendant.getState().jog,
        () => armed(usePendant.getState()),
        (push) => update.pushing(push),
      ),
    [commander],
  );

  useEffect(() => {
    const keyDown = (event: KeyboardEvent) => {
      if (typingInto(event.target) || event.ctrlKey || event.metaKey || event.altKey) return;
      const push = ROW_KEYS[event.code];
      if (push) {
        event.preventDefault();
        if (!event.repeat) driver.press(push);
        return;
      }
      if (event.repeat) return;
      const store = usePendant.getState();
      if (event.code === "KeyG") {
        if (!armed(store)) return;
        event.preventDefault();
        const command = gripperToggle(
          store.state?.gripper,
          store.welcome?.limits.gripper_max_width_mm,
        );
        void send(commander, command, "그리퍼");
        return;
      }
      if (!choosable(store) || !driver.changeable) return;
      const change = choiceKey(event.code, store.jog);
      if (change) {
        event.preventDefault();
        update.jog(change);
      }
    };
    const keyUp = (event: KeyboardEvent) => {
      const push = ROW_KEYS[event.code];
      if (push) {
        event.preventDefault();
        driver.release(push);
      }
    };
    const stop = () => driver.stop();
    window.addEventListener("keydown", keyDown);
    window.addEventListener("keyup", keyUp);
    window.addEventListener("blur", stop);
    document.addEventListener("visibilitychange", stop);
    const unsubscribe = usePendant.subscribe((store) => {
      if (!armed(store)) driver.stop();
    });
    return () => {
      window.removeEventListener("keydown", keyDown);
      window.removeEventListener("keyup", keyUp);
      window.removeEventListener("blur", stop);
      document.removeEventListener("visibilitychange", stop);
      unsubscribe();
      driver.stop();
    };
  }, [driver, commander]);

  return driver;
}
