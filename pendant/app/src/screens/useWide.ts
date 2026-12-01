// 배치 고르기 (0048의 1): 기기 종류가 아니라 창 너비로 고른다.

import { useSyncExternalStore } from "react";

/** 넓은 배치로 바꾸는 창 너비 [px] (0048의 12의 가정) */
export const WIDE_PX = 900;
const WIDE = `(min-width: ${WIDE_PX}px)`;

export function useWide(): boolean {
  return useSyncExternalStore(
    (changed) => {
      const query = matchMedia(WIDE);
      query.addEventListener("change", changed);
      return () => query.removeEventListener("change", changed);
    },
    () => matchMedia(WIDE).matches,
  );
}
