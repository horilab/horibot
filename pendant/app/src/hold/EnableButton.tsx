// 허용 버튼 (0048의 2): 누르고 있는 동안만 팔이 움직인다. 폰은 왼손 엄지로 누른 채 오른손으로 동작을 누른다.
//
// - 브라우저가 스스로 하는 일에 걸리지 않게 짠다 (조사 1): 길게 누르기 메뉴, 글 고르기, 끌기를 막는다(길게 누르면
//   크롬이 터치를 취소한다). 터치는 누른 요소가 손가락을 붙잡아 밖으로 나가도 알리지 않으므로, 누를 때 붙잡기를
//   풀어 버튼 밖으로 나가면 뗀 것으로 본다.
// - 누른 손가락 하나만 따른다: 오른손의 다른 손가락은 상관없다.
// - 색: 테두리만이면 누르지 않음, 채움이면 컨트롤러가 받음, 주황이면 누르는데 받지 않음, 회색이면 끊김.

import { useEffect, useRef, type PointerEvent } from "react";

import { enableEffective, usePendant } from "../store/store";
import type { EnableSignal, ReleaseCause } from "./enable";

/** 누른 뒤 이만큼 지나도 컨트롤러의 상태에 이 화면의 허용이 없으면 "받지 않았다"를 보인다 [ms] */
const ACCEPT_MS = 300;

export function EnableButton({
  signal,
  className = "",
}: {
  signal: EnableSignal;
  className?: string;
}) {
  const pointer = useRef<number | undefined>(undefined);
  const holding = usePendant((store) => store.holding);
  const lost = usePendant((store) => store.lost);
  const effective = usePendant(enableEffective);
  const late = usePendant(
    (store) =>
      store.holding && !enableEffective(store) && store.stateAt - store.holdingSince > ACCEPT_MS,
  );

  // 다른 까닭으로 놓였으면(가려짐, 끊김) 누르던 손가락도 잊는다: 떼었다 다시 눌러야 한다
  useEffect(() => {
    if (!holding) pointer.current = undefined;
  }, [holding]);

  const down = (event: PointerEvent<HTMLButtonElement>) => {
    if (pointer.current !== undefined) return;
    if (event.pointerType === "mouse" && event.button !== 0) return;
    if (event.currentTarget.hasPointerCapture?.(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    if (signal.press()) pointer.current = event.pointerId;
  };
  const up = (cause: ReleaseCause) => (event: PointerEvent<HTMLButtonElement>) => {
    if (event.pointerId !== pointer.current) return;
    pointer.current = undefined;
    signal.release(cause);
  };

  const look = lost
    ? "border-line-strong text-mute"
    : holding && late
      ? "border-warn bg-panel text-warn"
      : holding
        ? `border-hold bg-hold text-on-color ${effective ? "ring-4 ring-hold/25" : "opacity-80"}`
        : "border-hold bg-panel text-hold";
  const label = holding ? (late ? "받지 않았다" : "누르는 중") : "허용";
  const sub = lost
    ? "연결이 끊겼다"
    : holding && late
      ? "까닭 카드를 본다"
      : "누르고 있는 동안만 움직인다";

  return (
    <button
      type="button"
      data-testid="enable"
      data-holding={holding}
      data-effective={effective}
      aria-pressed={holding}
      disabled={lost}
      className={`flex h-[58px] w-full touch-none select-none flex-col items-center justify-center rounded-[13px] border-2 font-extrabold leading-tight [-webkit-touch-callout:none] ${look} ${className}`}
      onPointerDown={down}
      onPointerUp={up("up")}
      onPointerCancel={up("cancel")}
      onPointerLeave={up("leave")}
      onContextMenu={(event) => event.preventDefault()}
    >
      <span className="text-[15px]">{label}</span>
      <span className="text-[11px] font-medium">{sub}</span>
    </button>
  );
}
