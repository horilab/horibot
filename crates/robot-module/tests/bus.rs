//! 로봇 모듈의 버스 (docs/decisions/0050-application-path.md의 만드는 순서 5)를 시뮬레이션 컨트롤러에 붙여, 응용 쪽
//! (`horibot_bus`로 짠 Python 시나리오)에서 버스로만 말하며 끝까지 본다. 틀은 `support`에 있다.

mod support;

use std::time::Duration;

use horibot_api::{ClientKind, Event, Phase, ToController};
use horibot_client::Robot;
use support::Rig;

/// 사람 쪽 손님(명령 줄 도구)으로 팔을 깨운다: 조종권을 받아 일어나기를 보내고, 준비가 되면 조종권을 놓는다.
async fn wake(url: &str) {
    let mut person = Robot::connect(url, ClientKind::Tool, "시험 사람")
        .await
        .unwrap();
    person.command(ToController::TakeControl).await.unwrap();
    person.command(ToController::Wake).await.unwrap();
    loop {
        match tokio::time::timeout(Duration::from_secs(60), person.next_event()).await {
            Ok(Ok(Event::PhaseChanged {
                phase: Phase::Ready,
                ..
            })) => break,
            Ok(Ok(Event::PhaseChanged {
                phase: Phase::Off,
                detail,
            })) => panic!("일어나지 못했다: {detail:?}"),
            Ok(Ok(_)) => {}
            other => panic!("일어나기를 기다리다 끊겼다: {other:?}"),
        }
    }
    person.command(ToController::ReleaseControl).await.unwrap();
    person.close().await;
}

/// 사람 쪽 손님(명령 줄 도구)을 띄울 실행기: 받는 작업이 시험 사이에도 돌아야 한다 (컨트롤러의 핑에 답한다).
fn runtime() -> tokio::runtime::Runtime {
    tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap()
}

/// 바탕 (0050의 2, 11): 판 맞추기, 로봇 정보, 셀 좌표계의 상태, 시뮬레이션 시각의 셀 시계, 컨트롤러가 끊겼다 다시
/// 뜨면 끊김과 다시 붙음 이벤트, 끊긴 동안 누른 정지 키는 다시 붙으면 잠금으로 건다 (0050의 7).
#[test]
fn the_bus_shows_the_robot_and_follows_the_controller_link() {
    let mut rig = Rig::start();
    let scenario = rig.scenario("link.py");
    let mut stopped = false;
    scenario.run(|ask| match ask {
        "컨트롤러 끊기" => {
            rig.stop_controller();
            stopped = true;
            true
        }
        "컨트롤러 띄우기" => {
            assert!(stopped);
            rig.start_controller();
            true
        }
        _ => false,
    });
    rig.stop_module().unwrap();
}

/// 장면 (0050의 5): 넣기·바꾸기·옮기기·묶음 바꾸기·빼기, 틀린 것과 임대 없는 모듈의 거절, 붙이기(컨트롤러의 든
/// 짐)와 떼기, 비우기, 장면 키와 상태의 지문.
#[test]
fn the_scene_holds_objects_and_attached_ones_carry_the_payload() {
    let mut rig = Rig::start();
    rig.scenario("scene.py").run(|_| false);
    rig.stop_module().unwrap();
}

/// 이동과 길, 그리퍼, 응용 자세 (0050의 4, 6, 8, 9): 장면에 막힌 이동은 무엇과 몇 mm·길의 어디, 길 찾기의 경유
/// 자세로 가면 끝남, 지킴이 직선의 까닭, 그리퍼 결과, 응용 자세의 이름 공간, 2026-12-06 R1의 두 거절(tower-16 →
/// 준비 자세의 곧은 길, 선반 쪽 직선). 팔은 사람 쪽 손님이 깨운다 (버스의 일어나기는 아직 없다).
#[test]
fn moves_check_the_scene_and_end_with_events() {
    let mut rig = Rig::start();
    let url = rig.controller_url();
    let runtime = runtime();
    rig.scenario("moves.py").run(|ask| match ask {
        "팔 깨우기" => {
            runtime.block_on(wake(&url));
            true
        }
        _ => false,
    });
    rig.stop_module().unwrap();
}

/// 일어나기와 쉬러 보내기 (0050의 10): 젠가의 13층 탑이 있는 장면에서, 탑에 막힌 홈 자세로는 깨우지 않고, 준비
/// 자세로 일어나 장면을 피해 간 뒤 쉬러 보내면 앉아 토크를 끈다.
#[test]
fn waking_and_resting_keep_clear_of_the_tower() {
    let mut rig = Rig::start();
    rig.scenario("rest.py").run(|_| false);
    rig.stop_module().unwrap();
}

/// 조종권과 임대, 정지, 잠금, 사람 확인 (0050의 7, 12): 다른 모듈의 명령 거절, 임대가 끊기면 1초 뒤 세우고 놓기
/// (`Robot`과 세션을 닫지 않고 죽은 응용도), 정지 키의 잠금과 사람 확인 키로 풀기, 사람 쪽이 조종권을 가져가면
/// 임대가 풀리고 잠긴다, 묻고 답한 것의 기록.
#[test]
fn the_lease_stop_lock_and_confirm_keep_the_arm_safe() {
    let mut rig = Rig::start();
    let url = rig.controller_url();
    let runtime = runtime();
    let mut person: Option<Robot> = None;
    rig.scenario("control.py").run(|ask| match ask {
        "사람이 조종권 가져가기" => {
            let robot = runtime.block_on(async {
                let robot = Robot::connect(&url, ClientKind::Tool, "시험 사람")
                    .await
                    .unwrap();
                robot.command(ToController::TakeControl).await.unwrap();
                robot
            });
            person = Some(robot);
            true
        }
        "사람이 조종권 놓기" => {
            let robot = person.take().expect("가져간 사람");
            runtime.block_on(async {
                robot.command(ToController::ReleaseControl).await.unwrap();
                robot.close().await;
            });
            true
        }
        _ => false,
    });
    rig.stop_module().unwrap();
}
