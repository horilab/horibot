// 정지 (0048의 2의 정지 둘째 겹): 조종권 없이 누구나 누르고, 누가 조종하든 응용이 움직이든 서며 조종권이 풀린다.
// 손가락이 닿는 순간 보낸다 (떼기를 기다리지 않는다). PC는 Esc도 정지다 (App).

import type { Commander } from "../link/link";
import { usePendant } from "../store/store";

export function StopButton({ commander, wide = false }: { commander: Commander; wide?: boolean }) {
  const open = usePendant((store) => store.link === "open");
  const size = wide
    ? "h-8 w-[130px] rounded-lg text-[15px]"
    : "h-[58px] w-full rounded-[13px] text-[19px] tracking-[2px]";
  return (
    <button
      type="button"
      data-testid="stop"
      disabled={!open}
      className={`touch-none select-none bg-bad font-extrabold text-on-color disabled:opacity-40 ${size}`}
      onPointerDown={() => commander.post({ type: "stop" })}
      onKeyDown={(event) => {
        if (event.key === "Enter") commander.post({ type: "stop" });
      }}
      onContextMenu={(event) => event.preventDefault()}
    >
      정지{wide ? " (Esc)" : ""}
    </button>
  );
}
