// 모양 파일 읽기 (0048의 5): 페이지가 열린 곳의 `model/`에서 한 번만 읽고, 배치가 바뀌어도(넓은 ↔ 좁은) 다시 읽지
// 않는다. 못 읽으면 다음에 3D 칸이 다시 뜰 때 다시 읽는다. 모양 파일은 컨트롤러가 화면과 같은 판 폴더에서 낸다.

import { loadArmModel, type ArmModel } from "@horibot/scene";
import { useEffect, useState } from "react";

/** 모양 파일의 주소 (페이지 주소에 붙는다: 집 안 이름과 출입구 이름 어느 쪽으로 열어도 같다) */
export const MODEL_BASE = "model/";

let loading: Promise<ArmModel> | undefined;

export interface ModelResult {
  model?: ArmModel;
  error?: string;
}

export function useArmModel(): ModelResult {
  const [result, setResult] = useState<ModelResult>({});
  useEffect(() => {
    let alive = true;
    loading ??= loadArmModel(MODEL_BASE);
    loading.then(
      (model) => {
        if (alive) setResult({ model });
      },
      (error: unknown) => {
        loading = undefined;
        if (alive) setResult({ error: error instanceof Error ? error.message : String(error) });
      },
    );
    return () => {
      alive = false;
    };
  }, []);
  return result;
}
