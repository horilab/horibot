// 길게 눌러야 되는 버튼: 확인(1초), 끄기(3초)처럼 잘못 닿아서는 안 되는 일 (0048의 3).
// 정한 시간 동안 누르고 있으면 한 번 부르고, 그 전에 떼거나 손가락이 버튼 밖으로 나가면 없던 일이다.

import { useEffect, useRef, useState, type PointerEvent, type ReactNode } from "react";

import type { ButtonVariant } from "./Button";

const VARIANTS: Record<ButtonVariant, string> = {
  plain: "border-line-strong bg-panel text-ink",
  primary: "border-go bg-go text-on-color",
  danger: "border-bad bg-bad text-on-color",
};

export interface HoldButtonProps {
  /** 다 누른 뒤 한 번 부른다 */
  onConfirm: () => void;
  /** 누르고 있어야 하는 시간 [ms] */
  holdMs?: number;
  variant?: ButtonVariant;
  disabled?: boolean;
  children: ReactNode;
}

export function HoldButton({
  onConfirm,
  holdMs = 1000,
  variant = "plain",
  disabled = false,
  children,
}: HoldButtonProps) {
  const [pressing, setPressing] = useState(false);
  const timer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);
  const pointer = useRef<number | undefined>(undefined);

  const cancel = () => {
    clearTimeout(timer.current);
    timer.current = undefined;
    pointer.current = undefined;
    setPressing(false);
  };
  useEffect(() => () => clearTimeout(timer.current), []);

  const start = (event: PointerEvent<HTMLButtonElement>) => {
    if (disabled || pointer.current !== undefined) return;
    if (event.pointerType === "mouse" && event.button !== 0) return;
    // 터치는 누른 요소가 손가락을 붙잡아 밖으로 나가도 알리지 않는다: 풀어야 나가는 것을 안다
    if (event.currentTarget.hasPointerCapture?.(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    pointer.current = event.pointerId;
    setPressing(true);
    timer.current = setTimeout(() => {
      cancel();
      onConfirm();
    }, holdMs);
  };
  const end = (event: PointerEvent<HTMLButtonElement>) => {
    if (event.pointerId === pointer.current) cancel();
  };

  return (
    <button
      type="button"
      disabled={disabled}
      aria-pressed={pressing}
      className={`relative inline-flex touch-none select-none items-center justify-center overflow-hidden rounded-lg border px-3 py-1.5 text-[13px] font-bold whitespace-nowrap disabled:opacity-40 ${VARIANTS[variant]}`}
      onPointerDown={start}
      onPointerUp={end}
      onPointerCancel={end}
      onPointerLeave={end}
      onContextMenu={(event) => event.preventDefault()}
    >
      <span
        aria-hidden
        className="absolute inset-y-0 left-0 bg-current opacity-20"
        style={{
          width: pressing ? "100%" : "0%",
          transition: pressing ? `width ${holdMs}ms linear` : "none",
        }}
      />
      <span className="relative">{children}</span>
    </button>
  );
}
