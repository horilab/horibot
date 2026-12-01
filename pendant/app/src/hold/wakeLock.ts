// 화면 켜 두기 (0048의 2): 허용 버튼을 누르는 동안 화면이 꺼지면 놓인다. 화면이 보이는 동안 켜 두고, 가려지면
// 브라우저가 풀므로 다시 보일 때 다시 청한다. HTTPS(또는 localhost)에서만 되고 절전 모드에서는 거절될 수 있다.

export function keepScreenOn(): () => void {
  let lock: WakeLockSentinel | undefined;
  let stopped = false;
  const ask = async () => {
    if (stopped || document.visibilityState !== "visible" || !("wakeLock" in navigator)) return;
    try {
      lock = await navigator.wakeLock.request("screen");
    } catch {
      lock = undefined; // 거절: 화면이 꺼지면 허용이 놓일 뿐이다
    }
  };
  const visible = () => {
    if (document.visibilityState === "visible") void ask();
  };
  document.addEventListener("visibilitychange", visible);
  void ask();
  return () => {
    stopped = true;
    document.removeEventListener("visibilitychange", visible);
    void lock?.release();
  };
}
