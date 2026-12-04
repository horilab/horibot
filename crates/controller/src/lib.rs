//! 로봇 컨트롤러 (docs/decisions/0023-robot-controller.md, 0024-servo-bus.md).
//!
//! 로봇 설정(settings)과 설치 설정(installation), 서보 준비의 값 적용(prepare)과 영점 재기(zero), 통신 시간
//! 재기(bus_timing), 기록(record), 관절 층과 안전 검사(joints), 맨 서보 확인(check), 실행 루프(runloop)와 시험
//! 순서(runner), 시험 순서에서 서보 게인을 바꿔 보는 시험 값(trial), 경로 계획(plan. 기구학은 horibot-kinematics
//! 크레이트), 부딪힘 검사(collision. 검사는 horibot-collision 크레이트이고 로봇 설정에서 읽는 일만 여기 있다), 실행 루프 스레드의 실시간 설정과 실행 환경 점검(rt, system), 게임패드(gamepad)와 게임패드
//! 조그(jog), 컨트롤러 서비스(service: 동작 층 arm과 이동 계획 motion을 실행 루프 스레드에서 돌리고, API 서버
//! server로 손님을 받고(tls는 그 HTTPS), recorder가 기록을 MCAP으로 쓰고, upkeep이 상태의 기록 칸과 살필 것을 쥔다, 0047, 0048)가 있다. 서보를 움직이는 명령은 joints만 낸다 (0009의 한곳 안전 검사). prepare와
//! zero는 EEPROM만 쓰고, bus_timing은 토크가 꺼진 서보에 읽은 값을 다시 쓰고 응답 지연만 잠근 채 바꿔서 서보를
//! 움직이지 않는다.

pub mod arm;
pub mod bus_timing;
pub mod check;
pub mod collision;
pub mod correction;
pub mod gamepad;
/// 열: 서보 온도와 전압의 판단 값(가운데 값 창)과 쉬는 까닭, 열 모형이 붙을 자리 (0032의 온도)
pub mod heat;
pub mod installation;
pub mod jog;
pub mod joints;
/// 기구학은 로봇 모듈과 같이 쓰려고 크레이트로 뗐다 (0046의 7). 경로는 그대로 `crate::kinematics`다
pub use horibot_kinematics as kinematics;
pub mod motion;
pub mod plan;
pub mod poses;
pub mod prepare;
pub mod record;
pub mod recorder;
pub mod rt;
pub mod runloop;
pub mod runner;
pub mod server;
pub mod service;
pub mod settings;
pub mod system;
mod timing;
pub mod tls;
pub mod trial;
pub mod upkeep;
pub mod zero;
