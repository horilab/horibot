// 버튼 (모양만): 색은 색 변수에서 온다 (0048의 1의 화면 모드).
//
// 허용을 누른 채 누르는 버튼은 `onTap`으로 받는다: 다른 손가락이 닿아 있으면 둘째 손가락의 탭에 click이 오지 않을
// 수 있어서(조사 1), 같은 손가락이 버튼 위에서 눌렀다 뗐을 때 부른다. 손가락이 밖으로 나가거나 취소되면 없던
// 일이다. 키보드는 Enter다 (Space는 허용이다).

import { useRef, type ButtonHTMLAttributes, type PointerEvent } from "react";

export type ButtonVariant = "plain" | "primary" | "danger";

const VARIANTS: Record<ButtonVariant, string> = {
  plain: "border-line-strong bg-panel text-ink",
  primary: "border-go bg-go text-on-color",
  danger: "border-bad bg-bad text-on-color",
};

export interface ButtonProps extends Omit<ButtonHTMLAttributes<HTMLButtonElement>, "onClick"> {
  variant?: ButtonVariant;
  /** 칸 너비를 다 쓰는 큰 버튼 */
  big?: boolean;
  /** 눌렀다 뗐다 (같은 손가락이 버튼 위에서) */
  onTap?: () => void;
}

export function Button({
  variant = "plain",
  big = false,
  className = "",
  onTap,
  disabled,
  ...rest
}: ButtonProps) {
  const pointer = useRef<number | undefined>(undefined);
  const size = big ? "w-full px-4 py-3 text-[15px]" : "px-3 py-1.5 text-[13px]";

  const down = (event: PointerEvent<HTMLButtonElement>) => {
    if (disabled || (event.pointerType === "mouse" && event.button !== 0)) return;
    // 터치는 누른 요소가 손가락을 붙잡아 밖으로 나가도 알리지 않는다: 풀어야 나가는 것을 안다
    if (event.currentTarget.hasPointerCapture?.(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    pointer.current = event.pointerId;
  };
  const up = (event: PointerEvent<HTMLButtonElement>) => {
    if (event.pointerId !== pointer.current) return;
    pointer.current = undefined;
    if (!disabled) onTap?.();
  };
  const forget = (event: PointerEvent<HTMLButtonElement>) => {
    if (event.pointerId === pointer.current) pointer.current = undefined;
  };

  return (
    <button
      type="button"
      disabled={disabled}
      className={`inline-flex touch-none select-none items-center justify-center rounded-lg border font-bold whitespace-nowrap disabled:opacity-40 ${VARIANTS[variant]} ${size} ${className}`}
      onPointerDown={down}
      onPointerUp={up}
      onPointerLeave={forget}
      onPointerCancel={forget}
      onKeyDown={(event) => {
        if (event.key === "Enter" && !disabled) onTap?.();
      }}
      onContextMenu={(event) => event.preventDefault()}
      {...rest}
    />
  );
}
