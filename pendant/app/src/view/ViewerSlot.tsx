// 3D 칸의 자리 (0048의 5): 3D 코드(three, R3F, 조각)는 따로 받는다. 첫 화면의 상태 띠, 까닭 카드, 정지, 허용
// 버튼이 3D 코드(gzip 300 kB 남짓)를 기다리지 않게 한다. 받는 동안은 같은 크기의 빈 칸이다.

import { lazy, Suspense } from "react";

const Viewer = lazy(() => import("./Viewer").then((module) => ({ default: module.Viewer })));

export function ViewerSlot({
  className = "",
  arrows = false,
}: {
  className?: string;
  arrows?: boolean;
}) {
  return (
    <Suspense
      fallback={
        <div
          data-testid="viewer"
          data-model="loading"
          className={`rounded-xl bg-linear-to-b from-scene-top to-scene-bottom ${className}`}
        />
      }
    >
      <Viewer className={className} arrows={arrows} />
    </Suspense>
  );
}
