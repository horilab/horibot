// 3D의 보는 방향 조작 (0048의 5, 9의 "화면 틀"은 앱이 갖는다): 손가락이나 마우스로 돌리고 벌려 확대하고(three의
// OrbitControls), 정해 둔 방향 넷으로 옮긴다. 손목 카메라 쪽은 팔을 따라가고, 화면을 누르면 거기서 손으로 돌리게
// 풀린다.

import type { ModelManifest } from "@horibot/contract";
import type { Axes, FrameSource } from "@horibot/scene";
import { useFrame, useThree } from "@react-three/fiber";
import { useEffect, useMemo, useRef } from "react";
import type { PerspectiveCamera } from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

import { cameraView, presetView, type ViewName } from "./views";

/** 보통의 세로 시야각 [°]과 손목 카메라 쪽의 시야각 (D405 컬러의 세로 시야 어림) */
const FOV = 40;
const CAMERA_FOV = 58;
/** 손목 카메라 쪽에서 광축을 따라 보는 곳까지 [mm] */
const CAMERA_LOOK_MM = 300;

export function CameraRig({
  view,
  axes,
  camera,
  source,
  onFree,
}: {
  /** 고른 방향. 없으면 손으로 돌린 자리 그대로 */
  view: ViewName | undefined;
  axes: Axes;
  camera: ModelManifest["camera"] | undefined;
  source: FrameSource;
  /** 손으로 돌리기 시작했다 (고른 방향이 풀린다) */
  onFree: () => void;
}) {
  const eye = useThree((three) => three.camera) as PerspectiveCamera;
  const dom = useThree((three) => three.gl.domElement);
  const invalidate = useThree((three) => three.invalidate);
  const controls = useMemo(() => {
    eye.up.set(0, 0, 1);
    return new OrbitControls(eye, dom);
  }, [eye, dom]);
  const free = useRef(onFree);
  useEffect(() => {
    free.current = onFree;
  }, [onFree]);
  const following = view === "camera";

  useEffect(() => {
    controls.enableDamping = false;
    controls.minDistance = 120;
    controls.maxDistance = 4000;
    const changed = () => invalidate();
    const started = () => free.current();
    controls.addEventListener("change", changed);
    controls.addEventListener("start", started);
    return () => {
      controls.removeEventListener("change", changed);
      controls.removeEventListener("start", started);
      controls.dispose();
    };
  }, [controls, invalidate]);

  // 손목 카메라 쪽에서는 손으로 돌리지 않는다: 누르면 지금 자리에서 손으로 돌리게 풀린다. 고르면 한 장 그려
  // 카메라를 옮긴다 (팔이 서 있으면 다른 까닭으로는 그리지 않는다)
  useEffect(() => {
    if (!following) return;
    controls.enabled = false;
    const press = () => free.current();
    dom.addEventListener("pointerdown", press);
    invalidate();
    return () => {
      dom.removeEventListener("pointerdown", press);
      eye.up.set(0, 0, 1);
      eye.fov = FOV;
      eye.updateProjectionMatrix();
      controls.enabled = true;
      controls.update();
      invalidate();
    };
  }, [following, controls, dom, eye, invalidate]);

  useEffect(() => {
    if (!view || view === "camera") return;
    const { position, target } = presetView(view, axes);
    eye.up.set(0, 0, 1);
    eye.fov = FOV;
    eye.updateProjectionMatrix();
    eye.position.set(...position);
    controls.target.set(...target);
    controls.update();
    invalidate();
  }, [view, axes, eye, controls, invalidate]);

  useFrame(() => {
    if (!following || !camera) return;
    const pose = cameraView(source()?.links, camera);
    if (!pose) return;
    const [x, y, z] = pose.position;
    const look: [number, number, number] = [
      x + pose.look[0] * CAMERA_LOOK_MM,
      y + pose.look[1] * CAMERA_LOOK_MM,
      z + pose.look[2] * CAMERA_LOOK_MM,
    ];
    if (eye.fov !== CAMERA_FOV) {
      eye.fov = CAMERA_FOV;
      eye.updateProjectionMatrix();
    }
    eye.position.set(x, y, z);
    eye.up.set(...pose.up);
    eye.lookAt(...look);
    controls.target.set(...look);
  });

  return null;
}
