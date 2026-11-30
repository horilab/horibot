//! 컨트롤러 서비스(docs/decisions/0047-controller-service.md의 만드는 순서 3)를 시뮬레이션 서버에 붙여, 로봇 모듈과
//! 같은 클라이언트(`horibot-client`)로 하루를 돌린다: 인사 → 응용은 수동 모드에서 움직이지 못함 → 일어나기 →
//! 직선 이동 → 관절 이동 → 움직이는 중에 연결이 끊기면 보호 정지 → 사람 쪽의 확인 → 쉬러 가기 → 끄기(서비스가
//! 끝난다).

mod common;

use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::time::Duration;

use common::start_server;
use horibot_api::{
    Backend, ClientKind, Event, Frame, Mode, Motion, MoveJoint, MoveLine, Phase, ReplyCode, Safety,
    StopCause, Target, ToController,
};
use horibot_client::{Error, Finished, Robot};
use horibot_controller::collision::{self, Fingers, Model};
use horibot_controller::installation::Installation;
use horibot_controller::service::{Config, Service};
use horibot_controller::settings::{JOINT_NAMES, Settings};
use horibot_servo::sim::{SimBus, SimServo};

const PERIOD: Duration = Duration::from_millis(10);
/// 흐름 하나(일어나기, 쉬러 가기)를 기다리는 상한
const FLOW: Duration = Duration::from_secs(90);

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

/// 시뮬레이션 서보: 팔 여섯과 그리퍼를 로봇 설정의 방향과 위치 오프셋으로 단다
fn sim_servos(settings: &Settings) -> Vec<SimServo> {
    let mut joints: Vec<_> = JOINT_NAMES
        .iter()
        .map(|name| settings.joint(name).unwrap())
        .collect();
    joints.push(&settings.gripper.as_ref().unwrap().joint);
    joints
        .into_iter()
        .map(|joint| SimServo {
            id: joint.id,
            joint: joint.name.to_owned(),
            model: joint.model_number,
            direction: joint.calibration.map_or(1, |c| c.direction.number()),
            position_offset: joint.calibration.map_or(0, |c| c.position_offset),
        })
        .collect()
}

/// 이벤트를 읽다가 `found`가 맞는 것을 내면 돌려준다.
async fn wait_for<T>(robot: &mut Robot, what: &str, found: impl Fn(&Event) -> Option<T>) -> T {
    let search = async {
        loop {
            let event = robot
                .next_event()
                .await
                .unwrap_or_else(|e| panic!("{what}: {e}"));
            if let Some(value) = found(&event) {
                return value;
            }
        }
    };
    tokio::time::timeout(FLOW, search)
        .await
        .unwrap_or_else(|_| panic!("{what}: {} s 안에 오지 않았다", FLOW.as_secs()))
}

#[test]
fn the_service_runs_a_day_on_the_simulation() {
    let (_server, address) = start_server();
    let (mut settings, installation) = Settings::load_installed(
        &data().join("robot.toml"),
        &data().join("installation.toml"),
    )
    .unwrap();
    // 시뮬레이션에는 정지 마찰이 없다 (serve --sim과 같다)
    settings.run_loop.sag_breakaway = 0.0;
    let rest = *settings.pose("rest").unwrap();
    let start: Vec<(String, f64)> = JOINT_NAMES
        .iter()
        .zip(rest)
        .map(|(name, angle)| ((*name).to_owned(), angle))
        .collect();
    let bus = SimBus::connect_at(&address, PERIOD, &sim_servos(&settings), &start).unwrap();
    let dir = data().join("collision");
    let model = Model::load(&dir, &settings, Fingers::Swept).unwrap();
    let service = Service::start(Config {
        bus,
        settings,
        installation: Installation::load(&data().join("installation.toml")).unwrap(),
        model,
        collision_hash: collision::fingerprint(&dir).unwrap(),
        sim: true,
        auto: false,
        realtime: false,
        gamepad: false,
        listener: TcpListener::bind("127.0.0.1:0").unwrap(),
        period: PERIOD,
        liveness: Duration::from_secs(5),
    })
    .unwrap_or_else(|e| panic!("{e}"));
    let url = service.url();
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .unwrap();
    runtime.block_on(async {
        let mut tool = Robot::connect(&url, ClientKind::Tool, "시험 도구")
            .await
            .unwrap();
        let welcome = tool.welcome().clone();
        assert_eq!(welcome.robot, installation.robot);
        assert_eq!(welcome.tool, installation.tool);
        assert_eq!(welcome.installation_hash, installation.fingerprint);
        assert_eq!(welcome.backend, Backend::Sim);
        assert_eq!(welcome.kinematics_hash.len(), 8);
        assert_eq!(welcome.collision_hash.len(), 8);
        for pose in ["home", "rest", "rest_above"] {
            assert!(welcome.poses.iter().any(|p| p == pose), "{pose}");
        }
        let mut pendant = Robot::connect(&url, ClientKind::Pendant, "펜던트")
            .await
            .unwrap();
        pendant.subscribe(20.0).await.unwrap();
        // 꺼짐: 토크가 꺼진 채 쉬는 자세의 받침에 앉아 있다
        let off = pendant.next_state().await.unwrap();
        assert_eq!(off.state.phase, Phase::Off);
        assert!(off.state.target_deg.is_none());
        for (read, expected) in off.state.q_deg.iter().zip(rest) {
            let read = read.expect("꺼짐에서도 서보를 읽는다");
            assert!(
                (read - expected.to_degrees()).abs() < 1.0,
                "{read} {expected}"
            );
        }
        assert!(off.state.tcp.is_some());

        // 응용은 수동 모드에서 움직이지 못한다 (조종권은 비었을 때 받는다)
        let app = Robot::connect(&url, ClientKind::RobotModule, "응용")
            .await
            .unwrap();
        app.command(ToController::TakeControl).await.unwrap();
        match app.command(ToController::Wake).await {
            Err(Error::Refused { code, .. }) => assert_eq!(code, ReplyCode::BadState),
            other => panic!("수동 모드에서는 받지 않아야 한다: {other:?}"),
        }
        // 사람 쪽은 응용이 쥔 조종권을 가져간다
        tool.command(ToController::TakeControl).await.unwrap();
        match app.command(ToController::TakeControl).await {
            Err(Error::Refused { code, .. }) => assert_eq!(code, ReplyCode::NoControl),
            other => panic!("사람 쪽이 쥐었으면 받지 않아야 한다: {other:?}"),
        }
        app.close().await;

        // 일어나기: 홈 자세에서 준비
        tool.command(ToController::Wake).await.unwrap();
        wait_for(&mut tool, "일어나기", |event| match event {
            Event::PhaseChanged {
                phase: Phase::Ready,
                ..
            } => Some(()),
            Event::PhaseChanged {
                phase: Phase::Off,
                detail,
            } => panic!("일어나지 못했다: {detail:?}"),
            _ => None,
        })
        .await;

        // 직선 이동(끝점을 30 mm 올린다) → 관절 이동(홈 자세)
        let up = tool
            .command(ToController::MoveLine(MoveLine {
                to: Target::Offset {
                    frame: Frame::Base,
                    offset_mm: [0.0, 0.0, 30.0],
                },
                speed_mm_s: Some(20.0),
            }))
            .await
            .unwrap();
        let home = tool
            .command(ToController::MoveJoint(MoveJoint {
                to: Target::Named {
                    name: "home".to_owned(),
                },
                speed_percent: Some(50.0),
            }))
            .await
            .unwrap();
        assert_eq!(tool.finished(up).await.unwrap(), Finished::Done);
        assert_eq!(tool.finished(home).await.unwrap(), Finished::Done);
        // 막히는 곳은 줄에 넣지 않는다 (J2를 책상 쪽으로 눕힌다)
        let mut flat = pendant.state().unwrap().state.q_deg;
        flat[1] = Some(85.0);
        let flat: [f64; 6] = flat.map(|q| q.unwrap());
        match tool
            .command(ToController::MoveJoint(MoveJoint {
                to: Target::Joints { q_deg: flat },
                speed_percent: Some(50.0),
            }))
            .await
        {
            Err(Error::Refused { code, detail }) => {
                assert!(
                    matches!(code, ReplyCode::Blocked | ReplyCode::BadValue),
                    "{code:?} {detail}"
                );
            }
            other => panic!("막혀야 한다: {other:?}"),
        }

        // 움직이는 중에 조종하던 연결이 끊기면 서고, 보호 정지(끊김)가 된다
        let mut slow = pendant.state().unwrap().state.q_deg;
        slow[5] = slow[5].map(|q| q + 60.0);
        tool.command(ToController::MoveJoint(MoveJoint {
            to: Target::Joints {
                q_deg: slow.map(|q| q.unwrap()),
            },
            speed_percent: Some(5.0),
        }))
        .await
        .unwrap();
        tokio::time::timeout(FLOW, async {
            while pendant.next_state().await.unwrap().state.motion != Motion::Moving {}
        })
        .await
        .expect("움직이기 시작해야 한다");
        drop(tool);
        let cause = wait_for(&mut pendant, "보호 정지", |event| match event {
            Event::ProtectiveStop { cause, .. } => Some(*cause),
            _ => None,
        })
        .await;
        assert_eq!(cause, StopCause::Disconnected);
        let stopped = tokio::time::timeout(FLOW, async {
            loop {
                let state = pendant.next_state().await.unwrap();
                if state.state.safety == Safety::Stopped {
                    return state;
                }
            }
        })
        .await
        .expect("상태에 보호 정지가 보여야 한다");
        assert_eq!(stopped.state.mode, Mode::Manual);
        assert!(stopped.state.control.is_none());
        assert!(stopped.state.note.is_some());

        // 확인 전에는 움직이지 않는다. 사람 쪽이 확인하면 준비로 돌아온다
        pendant.command(ToController::TakeControl).await.unwrap();
        assert!(matches!(
            pendant.command(ToController::Rest).await,
            Err(Error::Refused {
                code: ReplyCode::BadState,
                ..
            })
        ));
        pendant.command(ToController::Recover).await.unwrap();
        // 쉬러 가기는 팔이 다 선 뒤에 받는다: 끊긴 이동의 감속이 끝나기를 기다린다
        tokio::time::timeout(FLOW, async {
            loop {
                let state = pendant.next_state().await.unwrap().state.clone();
                if state.safety == Safety::Normal && state.motion == Motion::Still {
                    return;
                }
            }
        })
        .await
        .expect("확인한 뒤 서 있어야 한다");

        // 쉬러 가기: 앉으면 토크를 끄고 꺼짐
        pendant.command(ToController::Rest).await.unwrap();
        wait_for(&mut pendant, "쉬러 가기", |event| match event {
            Event::PhaseChanged {
                phase: Phase::Off, ..
            } => Some(()),
            Event::ProtectiveStop { detail, .. } | Event::Fault { detail, .. } => {
                panic!("쉬러 가다 섰다: {detail}")
            }
            _ => None,
        })
        .await;

        // 끄기: 꺼짐에서는 바로 끄는 중이 되고, 서비스가 끝나며 연결을 닫는다
        pendant.command(ToController::Shutdown).await.unwrap();
        wait_for(&mut pendant, "끄기", |event| match event {
            Event::PhaseChanged {
                phase: Phase::ShuttingDown,
                ..
            } => Some(()),
            _ => None,
        })
        .await;
        let closed = tokio::time::timeout(FLOW, async {
            loop {
                if let Err(error) = pendant.next_event().await {
                    return error;
                }
            }
        })
        .await
        .expect("서비스가 끝나며 닫아야 한다");
        assert!(
            matches!(&closed, Error::Closed(why) if why.contains("서비스를 멈춘다")),
            "{closed:?}"
        );
    });
    let ended = service.wait().unwrap();
    assert!(ended.shutdown, "끄기를 마쳐야 한다");
    assert!(!ended.torque_on, "토크를 끄고 끝나야 한다");
    assert_eq!(ended.lost_reports, 0);
}
