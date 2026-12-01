// 좁은 배치의 보는 칸 (0048의 1의 3, 5): 3D, 손목 카메라, 셀 카메라 가운데 하나를 오른쪽 위 단추로 바꾼다. 집 안에서는
// 3D가 처음 보인다 (밖에서 손목 카메라가 먼저 보이는 것은 만드는 차례 8). 카메라가 없으면 3D만 있다. 넓은 배치는
// 3D가 가운데, 카메라가 오른쪽에 같이 있다 (screens/layout.tsx).

import { Button } from "@horibot/panels";

import { CameraView } from "../camera/CameraView";
import { usePendant } from "../store/store";
import { ViewerSlot } from "./ViewerSlot";

/** 3D를 고른 값 (카메라는 이름) */
export const SEEN_3D = "3d";

export function ViewPanel({ className = "", arrows }: { className?: string; arrows: boolean }) {
  const cameras = usePendant((store) => store.welcome?.cameras);
  const seen = usePendant((store) => store.seen);
  const camera = cameras?.find((c) => c.name === seen);
  const choices = cameras?.length
    ? [
        { id: SEEN_3D, label: "3D", test: "3d" },
        ...cameras.map((c) => ({ id: c.name, label: c.name, test: c.kind })),
      ]
    : [];
  return (
    <div className={`relative ${className}`}>
      {camera ? (
        <CameraView camera={camera} className="h-full" />
      ) : (
        <ViewerSlot className="h-full" arrows={arrows} />
      )}
      {choices.length ? (
        <div className="absolute top-1.5 right-1.5 flex gap-1">
          {choices.map((choice) => {
            const on = (camera?.name ?? SEEN_3D) === choice.id;
            return (
              <Button
                key={choice.id}
                data-testid={`seen-${choice.test}`}
                data-on={on}
                variant={on ? "primary" : "plain"}
                className="shadow-sm"
                onTap={() => usePendant.setState({ seen: choice.id })}
              >
                {choice.label}
              </Button>
            );
          })}
        </div>
      ) : null}
    </div>
  );
}
