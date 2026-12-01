// 펜던트 앱 (0048): 연결, 상태 저장, 허용 신호, 조그 입력을 하나씩 두고 배치를 고른다.

import { useEffect, useMemo } from "react";

import { Alarm } from "./hold/alarm";
import { buzz } from "./hold/haptics";
import { useEnableSignal } from "./hold/useEnableSignal";
import { keepScreenOn } from "./hold/wakeLock";
import { useJog } from "./jog/useJog";
import { Link, apiUrl } from "./link/link";
import { Narrow, Wide } from "./screens/layout";
import { useWide } from "./screens/useWide";
import { update, usePendant } from "./store/store";

/** 상태를 받는 주기 [Hz] (0048의 12의 가정) */
const STATE_HZ = 20;

/** 인사에 싣는 이름: 조종권 주인과 기록에 보인다 */
function deviceName(): string {
  return matchMedia("(pointer: coarse)").matches ? "폰" : "PC";
}

export function App() {
  const link = useMemo(
    () =>
      new Link(
        { url: apiUrl(location), name: deviceName(), stateHz: STATE_HZ },
        {
          status: update.link,
          welcome: update.welcome,
          state: update.state,
          event: update.event,
          latency: update.latency,
        },
      ),
    [],
  );
  useEffect(() => {
    link.start();
    return () => link.stop();
  }, [link]);

  // 0.1초마다 끊겼는지 보고, 진짜 문제에만 떤다 (hold/alarm.ts)
  useEffect(() => {
    const alarm = new Alarm(buzz);
    const visible = () => document.visibilityState === "visible";
    let visibleAt = performance.now();
    const shown = () => {
      if (visible()) visibleAt = performance.now();
    };
    document.addEventListener("visibilitychange", shown);
    const unsubscribe = usePendant.subscribe((now, before) => {
      if (now.state && now.state !== before.state) alarm.state(now.state);
    });
    const timer = setInterval(() => {
      const now = performance.now();
      update.checkLost(now);
      const store = usePendant.getState();
      alarm.tick(now, Math.max(store.stateAt, visibleAt), store.state, visible());
    }, 100);
    return () => {
      clearInterval(timer);
      unsubscribe();
      document.removeEventListener("visibilitychange", shown);
    };
  }, []);
  useEffect(() => keepScreenOn(), []);
  useEffect(() => {
    const stop = (event: KeyboardEvent) => {
      if (event.key === "Escape") link.post({ type: "stop" });
    };
    window.addEventListener("keydown", stop);
    return () => window.removeEventListener("keydown", stop);
  }, [link]);

  const signal = useEnableSignal(link);
  const jog = useJog(link);
  const wide = useWide();
  return wide ? (
    <Wide commander={link} signal={signal} jog={jog} />
  ) : (
    <Narrow commander={link} signal={signal} jog={jog} />
  );
}
