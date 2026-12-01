// 모양 파일 읽기 (0048의 5): 받은 주소에서 모양 목록과 링크마다 GLB를 읽는다. GLB는 meshopt로 눌러 있어서 three에
// 든 GLTFLoader와 meshopt 디코더로 푼다 (Draco 디코더를 밖에서 받지 않는다).

import { isModelManifest, type ModelManifest, type ModelShape } from "@horibot/contract";
import { Color, FileLoader, type Group, Mesh, type MeshStandardMaterial } from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";

/** 읽은 모양 하나: 목록의 칸과 그 장면 (링크 좌표, mm) */
export interface ArmShape extends ModelShape {
  object: Group;
}

export interface ArmModel {
  manifest: ModelManifest;
  shapes: ArmShape[];
}

function loader(): GLTFLoader {
  return new GLTFLoader().setMeshoptDecoder(MeshoptDecoder);
}

/** 읽은 장면을 놓을 수 있게 준비한다: 자리는 조각이 장마다 행렬로 주고, 재료의 처음 색을 기억한다 (흐리게 할 때) */
export function prepare(object: Group): Group {
  object.matrixAutoUpdate = false;
  object.traverse((child) => {
    if (child instanceof Mesh) {
      const material = child.material as MeshStandardMaterial;
      material.userData.base = material.color.clone();
    }
  });
  return object;
}

/** GLB 하나를 푼다 (시험이 레포의 파일을 같은 길로 푼다) */
export async function parseShape(data: ArrayBuffer): Promise<Group> {
  const gltf = await loader().parseAsync(data, "");
  return prepare(gltf.scene);
}

/** `base`(끝이 `/`인 주소, 예: "model/")에서 모양 목록과 모양 파일을 모두 읽는다. */
export async function loadArmModel(base: string): Promise<ArmModel> {
  const files = new FileLoader().setResponseType("json");
  const manifest: unknown = await files.loadAsync(`${base}manifest.json`);
  if (!isModelManifest(manifest)) throw new Error("모양 목록의 꼴이 다르다");
  const gltf = loader();
  const shapes = await Promise.all(
    manifest.shapes.map(async (shape) => {
      const read = await gltf.loadAsync(base + shape.file);
      return { ...shape, object: prepare(read.scene) };
    }),
  );
  return { manifest, shapes };
}

/** 재료를 흐리게 하거나 되돌린다: 처음 색에서 `toward` 쪽으로 `share`만큼 간다 */
export function fade(object: Group, toward: Color | null, share: number): void {
  object.traverse((child) => {
    if (!(child instanceof Mesh)) return;
    const material = child.material as MeshStandardMaterial;
    const base = material.userData.base as Color | undefined;
    if (!base) return;
    material.color.copy(base);
    if (toward) material.color.lerp(toward, share);
  });
}
