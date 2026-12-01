// 카메라 칸의 도우미 (0048의 5): JPEG 한 장 그리기, 연결 열기, 늦음의 글. 시험은 그리기와 연결을 바꿔 넣는다.

/** JPEG 한 장을 캔버스에 그린다 (시험은 바꿔 넣는다) */
export type Painter = (
  jpeg: Uint8Array,
  canvas: HTMLCanvasElement,
  width: number,
  height: number,
) => Promise<void>;

/** 미리보기 연결을 연다 (시험은 가짜를 넣는다) */
export type SocketFactory = (url: string) => WebSocket;

export const paintJpeg: Painter = async (jpeg, canvas, width, height) => {
  const bitmap = await createImageBitmap(new Blob([jpeg as BlobPart], { type: "image/jpeg" }));
  try {
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    canvas.getContext("2d")?.drawImage(bitmap, 0, 0, width, height);
  } finally {
    bitmap.close();
  }
};

export const openSocket: SocketFactory = (url) => new WebSocket(url);

/** 얼마나 늦었는지 ("0.3초 전", "12초 전") */
export function ageText(ageMs: number): string {
  const seconds = Math.max(0, ageMs) / 1000;
  return seconds < 10 ? `${seconds.toFixed(1)}초 전` : `${Math.round(seconds)}초 전`;
}
