// 끊김 띠 (0048의 2): 상태가 0.5초 넘게 오지 않으면 보인다. 화면은 팔이 섰는지 볼 수 없으므로 "섰다"고 쓰지 않고,
// 마지막으로 받은 상태로 그때 팔이 어땠는지에 맞춰 쓴다: 이 화면의 허용으로 움직였으면 컨트롤러가 0.2초 안에
// 세운다, 허용 없이 움직였으면(응용 등) 이 화면의 정지가 닿지 않는다. 컨트롤러가 인사를 받지 않았으면(판이 다름
// 등) 그 까닭을 보이고 다시 붙지 않는다: 새로 고치면 컨트롤러가 내는 화면을 새로 받는다. "꺼도 된다"를 받은 뒤에는
// 흐름 칸이 그것을 남기고 이 띠는 띄우지 않는다.

import { unguardedMotion } from "../hold/alarm";
import { enableEffective, usePendant } from "../store/store";

export function LostBar() {
  const lost = usePendant((store) => store.lost);
  const link = usePendant((store) => store.link);
  const detail = usePendant((store) => store.linkDetail);
  const ever = usePendant((store) => store.welcome !== undefined);
  const poweredOff = usePendant((store) => store.poweredOff !== undefined);
  const mine = usePendant(enableEffective);
  const unguarded = usePendant((store) => unguardedMotion(store.state));
  if (!lost || poweredOff) return null;
  let title = "연결이 끊겼다";
  let text = "다시 붙는 중.";
  if (link === "refused") {
    title = "컨트롤러가 이 화면을 받지 않았다";
    text = `${detail ?? "까닭을 받지 못했다"}. 페이지를 새로 고친다.`;
  } else if (!ever) {
    title = "컨트롤러에 붙는 중";
    text = "켜져 있으면 곧 붙는다.";
  } else if (unguarded) {
    text = "팔이 움직이던 중이다. 이 화면의 정지는 지금 닿지 않는다. 다시 붙는 중.";
  } else if (mine) {
    text = "팔은 0.2초 안에 서게 되어 있다. 다시 붙는 중.";
  } else if (link === "closed" && detail) {
    text = `${detail}. 다시 붙는 중.`;
  }
  return (
    <div
      data-testid="lost-bar"
      role="status"
      className="bg-ink px-3.5 py-2.5 text-[13px] text-panel"
    >
      <b className="block text-[15px]">{title}</b>
      {text}
    </div>
  );
}
