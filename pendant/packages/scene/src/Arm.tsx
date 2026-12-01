// 팔 (0048의 5): 모양 파일을 상태의 링크 자리에 놓는다. 화면은 기구학을 계산하지 않는다 (0044의 4).
//
// - 링크 0(베이스, 책상 클램프, 책상)은 원점에, 링크 k는 상태의 links[k - 1]에 놓는다.
// - 손가락은 링크 6의 자리에서 열림 폭 × 폭 1 mm마다 옮겨 가는 양만큼 옮긴다.
// - 관절을 다 읽지 못하면(서보 전원이 꺼졌을 때) 마지막 자세에 흐리게 둔다. 한 번도 읽지 못했으면 그리지 않는다.
// - `dim`이면(상태가 0.5초 넘게 오지 않으면, 0048의 5) 흐리게 그린다.

import { poseMatrix } from "@horibot/contract";
import { useFrame, useThree } from "@react-three/fiber";
import { useEffect, useMemo, useRef } from "react";
import { Color, type Group, Matrix4 } from "three";

import type { FrameSource } from "./frame";
import { fade, type ArmModel } from "./load";

/** 흐리게 할 때 다가가는 색과 그 몫 */
const DIM_TOWARD = new Color("#98a2ad");
const DIM_SHARE = 0.6;

export interface ArmProps {
  model: ArmModel;
  frame: FrameSource;
  /** 흐리게 그린다 (상태가 끊김) */
  dim?: boolean;
  /** 도구(그리퍼)의 모양을 그린다: 그리퍼가 달렸을 때 */
  tool?: boolean;
}

export function Arm({ model, frame, dim = false, tool = true }: ArmProps) {
  const root = useRef<Group>(null);
  const invalidate = useThree((three) => three.invalidate);
  const shapes = useMemo(() => model.shapes.filter((shape) => tool || !shape.tool), [model, tool]);
  const seen = useRef({ known: false, dimmed: false });
  const offset = useMemo(() => new Matrix4(), []);

  // 흐림이 바뀌면 한 장 더 그린다 (그리기는 바뀔 때만 한다)
  useEffect(() => invalidate(), [dim, invalidate]);

  useFrame(() => {
    const now = frame();
    const links = now?.links;
    const placed = links !== undefined && links.length === 6;
    if (placed) {
      seen.current.known = true;
      for (const shape of shapes) {
        const matrix = shape.object.matrix;
        const pose = shape.link === 0 ? undefined : links[shape.link - 1];
        if (pose) matrix.fromArray(poseMatrix(pose));
        else matrix.identity();
        const slide = shape.slide_mm_per_mm;
        if (slide) {
          const width = now?.gripperWidth ?? 0;
          matrix.multiply(
            offset.makeTranslation(slide[0] * width, slide[1] * width, slide[2] * width),
          );
        }
        shape.object.matrixWorldNeedsUpdate = true;
      }
    }
    if (root.current) root.current.visible = seen.current.known;
    const dimmed = dim || !placed;
    if (dimmed !== seen.current.dimmed) {
      seen.current.dimmed = dimmed;
      for (const shape of shapes) fade(shape.object, dimmed ? DIM_TOWARD : null, DIM_SHARE);
    }
  });

  return (
    <group ref={root} visible={false} name="arm">
      {shapes.map((shape) => (
        <primitive key={shape.name} object={shape.object} dispose={null} name={shape.name} />
      ))}
    </group>
  );
}
