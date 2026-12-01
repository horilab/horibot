// 손으로 알리기 (0048의 2): 떨 때는 alarm.ts가 고르고, 여기는 떨기만 한다. 떨림은 한 가지(길게 한 번)이고
// 게임패드의 "섰다, 화면을 본다"와 같은 길이다 (0043). 떨림은 그 페이지에서 손을 한 번 뗀 뒤에야 되고, 무음
// 모드와 iOS 사파리와 PC에서는 없다 (조사 1). 떠는 일도 화면에 늘 같이 보인다.

/** 길게 한 번 [ms] */
export const LONG_MS = 700;

export function buzz(): void {
  if (typeof navigator.vibrate === "function") navigator.vibrate(LONG_MS);
}
