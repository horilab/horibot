//! 로봇 모듈 (docs/decisions/0046-software-foundation.md, 0050-application-path.md). PC에서 돌며 응용과 컨트롤러
//! 사이에서 장면(바깥 물체)을 쥐고, 응용의 움직임을 물체와 견준다. 컨트롤러는 산업용처럼 바깥 물체를 모르고 로봇
//! 자신과 책상·벽만 본다 (0023의 1).
//!
//! - [`serve`]: 버스의 다리. 응용은 Zenoh로 이 모듈에 말하고, 이 모듈은 컨트롤러 API에 로봇 모듈 손님으로 붙는다.
//! - [`path`]: 장면을 둔 길 찾기. 여러 쓰임(정밀도 재기와 캘리브레이션 순서, 블록 날, 젠가)이 같이 쓴다 (0046의 5).
//!   명령 줄의 `path`, `check`도 이것을 쓴다.
//! - [`keep`]: 든 물체의 방향 조건 (0055의 2). 이동과 길 물음이 길을 따라 재고, 길 찾기가 무리 안에서 찾는다.

pub mod frames;
pub mod keep;
pub mod path;
pub mod scene;
pub mod serve;
