//! 컨트롤러 서비스(docs/decisions/0047-controller-service.md의 만드는 순서 3, 4, 5)를 시뮬레이션 서버에 붙여, 로봇
//! 모듈과 같은 클라이언트(`horibot-client`)로 하루를 돌린다: 인사 → 응용은 수동 모드에서 움직이지 못함 → 일어나기 →
//! 직선 이동 → 관절 이동 → 움직이는 중에 연결이 끊기면 보호 정지 → 사람 쪽의 확인 → 펜던트의 조그(허용 없이는 거절,
//! 누른 채 민다, 0048의 2) → 쉬러 가기(놓으면 길 위에 서고 같은 명령으로 이어 간다) → 끄기. 끄기는
//! 컨트롤러 파이처럼 기록을 닫은 뒤 남은 기록을 올리고(가짜) 카메라 파이를 끈 뒤(가짜) "꺼도 된다"를 알리고 서비스가
//! 끝난다. 끝나면 그 하루의 기록(MCAP)을 읽고, `tools/run_metrics.py`가 같은 기록을 읽는지 본다.
//!
//! 시계는 맞지 않는 것으로 둔다 (켠 직후의 파이): 기록은 꺼짐에서 폴더를 열지 않고 기다리다가, 일어나면 바로 이름에
//! 표시를 달아 연다. 상태의 기록 칸과 살필 것(0048의 6, 8)도 이 하루로 본다.

mod common;

use std::collections::BTreeMap;
use std::fs;
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};

use common::start_server;
use horibot_api::{
    Backend, CameraOff, CameraOffResult, ClientKind, Event, Frame, Jog, JogFrame, JogKind,
    JogSpeed, Mode, Motion, MoveJoint, MoveLine, NoticeKind, PauseCause, Phase, ReasonKind,
    ReplyCode, Safety, State, StopCause, Target, ToController, Urgency,
};
use horibot_client::{Error, Finished, Robot};
use horibot_controller::collision::{self, Fingers};
use horibot_controller::installation::Installation;
use horibot_controller::recorder;
use horibot_controller::service::{
    CAMERA_OFF_LIMIT, Config, Pace, PowerOff, RecordsSetup, Service, UPLOAD_LIMIT, UpkeepSetup,
};
use horibot_controller::settings::{JOINT_NAMES, Settings};
use horibot_controller::tls;
use horibot_controller::upkeep::Probes;
use horibot_servo::sim::{SimBus, SimServo};
use serde_json::Value;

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
            p_gain: joint.p_gain(),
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

/// 상태를 읽다가 `found`가 참인 것을 돌려준다.
async fn state_until(robot: &mut Robot, what: &str, found: impl Fn(&State) -> bool) -> State {
    let search = async {
        loop {
            let at = robot
                .next_state()
                .await
                .unwrap_or_else(|e| panic!("{what}: {e}"));
            if found(&at.state) {
                return at.state.clone();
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
    let (settings, installation) = Settings::load_installed(
        &data().join("robot.toml"),
        &data().join("installation.toml"),
    )
    .unwrap();
    // 시뮬레이션 서보에 맞춘다: 출발 밀어 주기와 목표 앞당김을 끈다 (serve --sim과 같다)
    let (settings, _) = settings.simulated();
    // 서버는 서보를 흉내 내므로 관절 각 보정을 뺀 서보 각으로 시작한다
    let rest = settings
        .servo_angles(settings.pose("rest").unwrap())
        .unwrap();
    let start: Vec<(String, f64)> = JOINT_NAMES
        .iter()
        .zip(rest)
        .map(|(name, angle)| ((*name).to_owned(), angle))
        .collect();
    let bus = SimBus::connect_at(&address, PERIOD, &sim_servos(&settings), &start).unwrap();
    let dir = data().join("collision");
    let model = collision::load(&dir, &settings, Fingers::Swept).unwrap();
    let scratch = std::env::temp_dir().join(format!("horibot-serve-{}", std::process::id()));
    let _ = fs::remove_dir_all(&scratch);
    let records_root = scratch.join("records");
    // 업로드 유닛이 쓰는 파일: 두 시간 전에 시작한 올리기가 마지막 성공이다. 그 뒤 한 시간 전에 바뀐 기록 하나가
    // 아직 못 올린 것이다
    let now_s = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap()
        .as_secs();
    let last_ok = scratch.join("upload/last-ok");
    fs::create_dir_all(last_ok.parent().unwrap()).unwrap();
    fs::write(&last_ok, format!("{}\n", now_s - 7200)).unwrap();
    let old = records_root.join("run/2026-11-29_101500_run-hori1/meta.json");
    fs::create_dir_all(old.parent().unwrap()).unwrap();
    fs::File::create(&old)
        .unwrap()
        .set_modified(SystemTime::now() - Duration::from_secs(3600))
        .unwrap();
    // 끄기 뒤의 기록 올리기 (가짜): 받은 상한과, 그때 기록 파일이 닫혀 있었는지(끝의 요약이 있다)를 남긴다
    let upload: Arc<Mutex<Option<(Duration, bool)>>> = Arc::new(Mutex::new(None));
    let seen = Arc::clone(&upload);
    let root = records_root.clone();
    // 카메라 파이 끄기 (가짜): 올리기 뒤에 받은 상한을 남긴다
    let camera: Arc<Mutex<Option<(Duration, bool)>>> = Arc::new(Mutex::new(None));
    let camera_seen = Arc::clone(&camera);
    let uploaded_before = Arc::clone(&upload);
    let power_off = PowerOff {
        upload: Box::new(move |limit| {
            let folder = fs::read_dir(root.join(recorder::KIND))
                .unwrap()
                .next()
                .expect("기록 폴더가 있어야 한다")
                .unwrap()
                .path();
            let closed = read_metadata(&folder.join("001.mcap")).contains_key("summary");
            *seen.lock().unwrap() = Some((limit, closed));
            Ok(())
        }),
        cameras: vec![(
            "hori2.local".to_owned(),
            Box::new(move |limit| {
                let after_upload = uploaded_before.lock().unwrap().is_some();
                *camera_seen.lock().unwrap() = Some((limit, after_upload));
                (CameraOff::Seen, "카메라 파이(시험)가 꺼졌다".to_owned())
            }),
        )],
    };
    // 켠 직후의 파이처럼 시계가 맞지 않는다. 남은 공간은 넉넉하다
    let probes = Probes {
        clock: Arc::new(|| Some(false)),
        free_space: Arc::new(|_| Some(20_000_000_000)),
    };
    let calibration_hash = settings.correction.fingerprint().to_owned();
    // 응용 자세 파일 (컨트롤러 파이의 설정 폴더 자리): 아직 없다
    let poses_file = scratch.join("settings/poses.toml");
    let pose_hash = calibration_hash.clone();
    let service = Service::start(Config {
        bus,
        settings,
        installation: Installation::load(&data().join("installation.toml")).unwrap(),
        model,
        collision_hash: collision::fingerprint(&dir).unwrap(),
        sim: true,
        auto: false,
        realtime: false,
        pace: Pace::Real,
        gamepad: false,
        listener: TcpListener::bind("127.0.0.1:0").unwrap(),
        period: PERIOD,
        liveness: Duration::from_secs(5),
        records: Some(RecordsSetup {
            root: records_root.clone(),
            robot_toml: fs::read_to_string(data().join("robot.toml")).unwrap(),
            installation_path: data().join("installation.toml"),
            calibration_toml: fs::read_to_string(data().join("calibration.toml")).unwrap(),
            calibration_hash,
            link: format!("시뮬레이션 {address}"),
            environment: None,
        }),
        power_off: Some(power_off),
        upkeep: UpkeepSetup {
            upload_status: Some(last_ok.clone()),
            boot: None,
            probes,
            // 꺼짐에서는 이만큼 기다린다: 그 전에 일어나므로 바로 연다
            clock_wait: Duration::from_secs(600),
            scan_every: Duration::from_millis(200),
        },
        pendant: None,
        https: tls::Setup::Off,
        poses: Some(poses_file.clone()),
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
        // 기록 칸: 시계가 맞지 않아 폴더 이름을 짓지 않고 기다린다 (모은 기록은 메모리에 있다). 올리기를 보면 두 시간
        // 전의 마지막 성공과 그 뒤에 바뀐 기록 하나가 보이고, 그 기록은 살필 것에 "올리는 중"으로 오른다
        let waiting = state_until(&mut pendant, "시계를 기다리는 기록 칸", |state| {
            state.records.upload.is_some()
                && state
                    .records
                    .note
                    .as_deref()
                    .is_some_and(|note| note.starts_with("시계가 맞기를 기다린다"))
        })
        .await;
        let records = &waiting.records;
        assert!(
            !records.recording && records.folder.is_none(),
            "{records:?}"
        );
        assert_eq!(records.clock_synced, Some(false));
        assert_eq!(records.free_gb, Some(20.0));
        let upload = records.upload.as_ref().unwrap();
        assert_eq!(upload.last_ms, Some((now_s - 7200) * 1000));
        assert_eq!(upload.unsent, 1);
        let notices: Vec<(NoticeKind, Urgency)> = waiting
            .notices
            .iter()
            .map(|notice| (notice.kind, notice.urgency))
            .collect();
        assert_eq!(notices, [(NoticeKind::UnsentRecords, Urgency::Info)]);
        assert!(
            !records_root.join(recorder::KIND).exists(),
            "꺼짐에서 기다리는 동안은 폴더가 없다"
        );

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
        // 팔이 꺼짐을 벗어나면 시계를 기다리지 않고 바로 연다: 시계가 맞지 않아 이름에 표시를 단다
        let open = state_until(&mut pendant, "기록을 연다", |state| {
            state.records.recording
        })
        .await;
        let folder = open.records.folder.clone().unwrap();
        assert!(
            folder.starts_with("controller/") && folder.contains("-unsynced_serve-"),
            "{folder}"
        );
        assert!(
            open.notices
                .iter()
                .any(|n| n.kind == NoticeKind::Clock && n.urgency == Urgency::Warning),
            "{:?}",
            open.notices
        );

        // 직선 이동(끝점을 30 mm 올린다) → 관절 이동(홈 자세)
        let up = tool
            .command(ToController::MoveLine(MoveLine {
                to: Target::Offset {
                    frame: Frame::Base,
                    offset_mm: [0.0, 0.0, 30.0],
                },
                speed_mm_s: Some(20.0),
                guard: None,
            }))
            .await
            .unwrap();
        let home = tool
            .command(ToController::MoveJoint(MoveJoint {
                to: Target::Named {
                    name: "home".to_owned(),
                },
                speed_percent: Some(50.0),
                accel_percent: None,
            }))
            .await
            .unwrap();
        assert_eq!(tool.finished(up).await.unwrap(), Finished::Done);
        assert_eq!(tool.finished(home).await.unwrap(), Finished::Done);
        // 응용 자세 (0050의 6): 지금 자세(홈 자세)를 두고, 다른 손님이 목록으로 본다. 조종권이 없으면 넣지 않는다
        let held = tool.pose_set("jenga/대기", None).await.unwrap();
        assert_eq!(held.calibration_hash.as_deref(), Some(pose_hash.as_str()));
        let listed = pendant.poses(Some("jenga")).await.unwrap();
        assert_eq!(listed, std::slice::from_ref(&held));
        assert!(matches!(
            pendant.pose_set("jenga/옆", None).await,
            Err(Error::Refused {
                code: ReplyCode::NoControl,
                ..
            })
        ));
        wait_for(&mut pendant, "응용 자세 바뀜", |event| match event {
            Event::PoseChanged { name, deleted, .. } => Some((name.clone(), *deleted)),
            _ => None,
        })
        .await;
        // 막히는 곳은 줄에 넣지 않는다 (J2를 책상 쪽으로 눕힌다)
        let mut flat = pendant.state().unwrap().state.q_deg;
        flat[1] = Some(85.0);
        let flat: [f64; 6] = flat.map(|q| q.unwrap());
        match tool
            .command(ToController::MoveJoint(MoveJoint {
                to: Target::Joints { q_deg: flat },
                speed_percent: Some(50.0),
                accel_percent: None,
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
            accel_percent: None,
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
        let reason = stopped.state.reason.as_ref().expect("까닭이 실려야 한다");
        assert_eq!(reason.kind, ReasonKind::ProtectiveStop);
        assert!(reason.detail.contains("끊겼다"), "{}", reason.detail);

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

        // 펜던트의 조그 (0048의 2, 8): 수동 모드에서는 허용 없이 받지 않고 거절 이벤트가 온다
        let j6 = Jog {
            kind: JogKind::Joint,
            frame: JogFrame::Base,
            axes: [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            speed: JogSpeed::Normal,
        };
        pendant.send(ToController::Jog(j6.clone())).await.unwrap();
        let (input, why) =
            wait_for(&mut pendant, "허용 없는 조그의 거절", |event| match event {
                Event::Refused { input, detail, .. } => Some((input.clone(), detail.clone())),
                _ => None,
            })
            .await;
        assert_eq!(input, "조그");
        assert!(why.contains("허용"), "{why}");
        // 허용을 누른 채 J6을 민다: 게임패드와 같은 조그 단계를 지나 움직이고, 놓으면 선다
        let enabling = pendant.press_enable();
        let held = state_until(&mut pendant, "허용을 쥔 쪽", |state| {
            state
                .enable
                .as_ref()
                .is_some_and(|c| c.kind == ClientKind::Pendant)
        })
        .await;
        let before = held.q_deg[5].unwrap();
        let mut jogged = false;
        for _ in 0..15 {
            pendant.send(ToController::Jog(j6.clone())).await.unwrap();
            tokio::time::sleep(Duration::from_millis(50)).await;
            jogged |= pendant
                .state()
                .is_some_and(|at| at.state.motion == Motion::Jogging);
        }
        assert!(jogged, "조그 중이 되어야 한다");
        let after = state_until(&mut pendant, "조그를 그치면 선다", |state| {
            state.motion == Motion::Still
        })
        .await;
        let moved = after.q_deg[5].unwrap() - before;
        assert!(moved > 0.5, "J6이 + 쪽으로 가야 한다: {moved}°");
        assert_eq!(after.jog.input, None);

        // 쉬러 가기 (펜던트): 허용을 누른 채 보낸다. 가는 중에 놓으면 그 길 위에 서고(멈춤), 다시 누른 채 같은
        // 명령을 보내면 이어 간다
        drop(enabling);
        match pendant.command(ToController::Rest).await {
            Err(Error::Refused { code, detail }) => {
                assert_eq!(code, ReplyCode::BadState);
                assert!(detail.contains("허용"), "{detail}");
            }
            other => panic!("허용 없이는 받지 않아야 한다: {other:?}"),
        }
        let enabling = pendant.press_enable();
        state_until(&mut pendant, "허용을 다시 쥠", |state| {
            state.enable.is_some()
        })
        .await;
        pendant.command(ToController::Rest).await.unwrap();
        state_until(&mut pendant, "쉬러 가며 움직인다", |state| {
            state.motion == Motion::Moving
        })
        .await;
        drop(enabling);
        let cause = wait_for(&mut pendant, "허용을 놓아 멈춤", |event| match event {
            Event::Paused { cause, .. } => Some(*cause),
            Event::PhaseChanged {
                phase: Phase::Off, ..
            } => panic!("허용을 놓았는데 끝까지 갔다"),
            _ => None,
        })
        .await;
        assert_eq!(cause, PauseCause::Released);
        let paused = state_until(&mut pendant, "길 위에 섬", |state| {
            state.motion != Motion::Moving && state.motion != Motion::Stopping
        })
        .await;
        assert_eq!(paused.phase, Phase::Resting);
        assert_eq!(
            paused.reason.as_ref().map(|r| r.kind),
            Some(ReasonKind::EnableReleased)
        );
        let enabling = pendant.press_enable();
        state_until(&mut pendant, "허용을 다시 쥠", |state| {
            state.enable.is_some()
        })
        .await;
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
        drop(enabling);

        // 끄기: 꺼짐에서는 바로 끄는 중이 되고, 기록을 닫아 남은 기록을 올리고 카메라 파이를 끈 뒤 "꺼도 된다"를
        // 알리고, 서비스가 끝나며 연결을 닫는다
        pendant.command(ToController::Shutdown).await.unwrap();
        wait_for(&mut pendant, "끄기", |event| match event {
            Event::PhaseChanged {
                phase: Phase::ShuttingDown,
                ..
            } => Some(()),
            _ => None,
        })
        .await;
        let notice = wait_for(&mut pendant, "꺼도 된다", |event| match event {
            Event::PowerOff { .. } => Some(event.clone()),
            _ => None,
        })
        .await;
        let Event::PowerOff {
            uploaded,
            unsent,
            cameras,
            detail,
        } = notice
        else {
            unreachable!()
        };
        assert!(uploaded, "{detail}");
        // 다 올렸으니 못 올린 기록이 없고, 카메라 파이가 꺼진 것을 봤다
        assert_eq!(unsent, Some(0));
        assert_eq!(
            cameras,
            [CameraOffResult {
                host: "hori2.local".to_owned(),
                result: CameraOff::Seen
            }]
        );
        assert!(
            detail.starts_with("꺼도 된다: 카메라 파이를 껐고"),
            "{detail}"
        );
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
    assert!(
        ended.power_off,
        "꺼도 된다를 알렸으니 부르는 쪽이 컴퓨터를 끈다"
    );
    assert!(!ended.torque_on, "토크를 끄고 끝나야 한다");
    assert_eq!(ended.lost_reports, 0);
    assert_eq!(
        *upload.lock().unwrap(),
        Some((UPLOAD_LIMIT, true)),
        "기록을 닫은 뒤에 한 번 올려야 한다"
    );
    // 카메라 파이는 올린 뒤에 끄고, 상한은 1분이다 (올리기가 짧았다)
    assert_eq!(
        *camera.lock().unwrap(),
        Some((CAMERA_OFF_LIMIT, true)),
        "남은 기록을 올린 뒤에 카메라 파이를 꺼야 한다"
    );
    let records = ended.records.expect("기록을 남겨야 한다");
    assert_eq!((records.files, records.dropped), (1, 0));
    assert_eq!(records.error, None);
    let folder = records.folder.expect("기록 폴더가 있어야 한다");
    check_records(&folder, &installation);
    check_metrics(&folder);
    // 끝내기 전에 저장 스레드가 응용 자세 파일을 다 썼다
    let poses = fs::read_to_string(&poses_file).expect("응용 자세 파일이 있어야 한다");
    assert!(
        poses.contains("name = \"jenga/대기\"") && poses.contains("by = \"시험 도구\""),
        "{poses}"
    );
    fs::remove_dir_all(&scratch).unwrap();
}

/// 기록 파일의 메시지: 토픽 → (시각 [ns], JSON) (쓴 차례)
fn read_messages(path: &Path) -> BTreeMap<String, Vec<(u64, Value)>> {
    let bytes = fs::read(path).unwrap();
    let mut found: BTreeMap<String, Vec<(u64, Value)>> = BTreeMap::new();
    for message in mcap::MessageStream::new(&bytes).unwrap() {
        let message = message.unwrap();
        found
            .entry(message.channel.topic.clone())
            .or_default()
            .push((
                message.log_time,
                serde_json::from_slice(&message.data).unwrap(),
            ));
    }
    found
}

fn read_metadata(path: &Path) -> BTreeMap<String, BTreeMap<String, String>> {
    let bytes = fs::read(path).unwrap();
    let mut found = BTreeMap::new();
    for record in mcap::read::LinearReader::new(&bytes).unwrap() {
        if let mcap::records::Record::Metadata(metadata) = record.unwrap() {
            found.insert(metadata.name, metadata.metadata);
        }
    }
    found
}

/// 하루의 기록: 관절 값(꺼짐은 1초마다, 켜졌으면 박자마다), 구간, 오간 메시지, 설정.
fn check_records(folder: &Path, installation: &Installation) {
    let name = folder.file_name().unwrap().to_string_lossy().into_owned();
    // 시계가 맞지 않은 채 열어 날짜시각 뒤에 표시를 달았다
    assert!(name.contains("-unsynced_serve-"), "{name}");
    assert_eq!(
        folder.parent().unwrap().file_name().unwrap(),
        recorder::KIND
    );
    let path = folder.join("001.mcap");
    let topics = read_messages(&path);
    // 관절 값: 꺼짐에서 시작하고 (팔 서보 여섯, 실행 루프가 없다), 일어나면 그리퍼까지 박자마다 남는다
    let joints = &topics[recorder::JOINTS];
    let (_, first) = &joints[0];
    assert_eq!(first["mode"], Value::Null);
    assert_eq!(first["names"].as_array().unwrap().len(), 6, "{first}");
    let on: Vec<&Value> = joints
        .iter()
        .map(|(_, body)| body)
        .filter(|body| !body["mode"].is_null())
        .collect();
    assert!(
        on.len() > 1000,
        "토크가 켜진 동안은 박자마다 남는다: {}",
        on.len()
    );
    assert_eq!(on[0]["names"].as_array().unwrap().len(), 7);
    let times: Vec<f64> = joints
        .iter()
        .map(|(_, body)| body["t"].as_f64().unwrap())
        .collect();
    assert!(times.windows(2).all(|w| w[0] < w[1]), "단조 시계");
    // 구간: 일어나기, 직선 이동, 관절 이동, 끊겨 선 이동, 펜던트의 조그, 쉬러 가기 (막힌 이동은 줄에 서지 않았다.
    // 쉬러 가다 허용을 놓아 선 것은 같은 구간이다)
    let segments: Vec<(String, String)> = topics[recorder::SEGMENTS]
        .iter()
        .map(|(_, body)| {
            (
                body["kind"].as_str().unwrap().to_owned(),
                body["ending"].as_str().unwrap().to_owned(),
            )
        })
        .collect();
    let expected = [
        ("wake", "done"),
        ("move", "done"),
        ("move", "done"),
        ("move", "failed"),
        ("jog", "done"),
        ("rest", "done"),
    ];
    assert_eq!(
        segments,
        expected.map(|(kind, ending)| (kind.to_owned(), ending.to_owned())),
    );
    let line = &topics[recorder::SEGMENTS][1].1;
    assert_eq!(line["line"], Value::Bool(true));
    assert_eq!(line["speed_mm_s"].as_f64(), Some(20.0));
    assert_eq!(
        topics[recorder::SEGMENTS][2].1["speed_percent"].as_f64(),
        Some(50.0)
    );
    // 오간 메시지: 받은 명령 그대로, 연결 셋(도구, 펜던트, 응용)이 열리고 인사하고 닫혔다
    let received: Vec<&str> = topics[recorder::RECEIVED]
        .iter()
        .filter_map(|(_, body)| body["message"]["type"].as_str())
        .collect();
    for command in [
        "hello",
        "wake",
        "move_line",
        "move_joint",
        "recover",
        "enable",
        "jog",
        "rest",
        "shutdown",
    ] {
        assert!(received.contains(&command), "{command}: {received:?}");
    }
    let sessions = &topics[recorder::SESSIONS];
    let count = |what: &str| {
        sessions
            .iter()
            .filter(|(_, body)| body["what"] == what)
            .count()
    };
    assert_eq!((count("opened"), count("hello")), (3, 3));
    assert!(
        count("closed") >= 2,
        "도구와 응용은 서비스가 끝나기 전에 닫혔다"
    );
    assert!(!topics[recorder::REPLIES].is_empty());
    let events: Vec<&str> = topics[recorder::EVENTS]
        .iter()
        .filter_map(|(_, body)| body["kind"].as_str())
        .collect();
    for kind in [
        "phase_changed",
        "control_changed",
        "done",
        "protective_stop",
        "recovered",
        "refused",
        "paused",
    ] {
        assert!(events.contains(&kind), "{kind}: {events:?}");
    }
    assert!(!topics[recorder::NOTES].is_empty(), "고른 길을 남긴다");
    // 메시지의 시각은 시뮬레이션 시각이다 (API 메시지와 같다)
    let (last_ns, _) = joints.last().unwrap();
    assert!(*last_ns > 0 && *last_ns < 3_600_000_000_000, "{last_ns}");
    // 설정과 지문, 실행 루프, 그 파일 동안의 박자 시간
    let metadata = read_metadata(&path);
    assert_eq!(metadata["service"]["backend"], "sim");
    assert!(metadata["service"]["link"].starts_with("시뮬레이션"));
    assert_eq!(metadata["service"]["clock"], "unsynced");
    assert!(metadata["service"].contains_key("started"));
    let settings = &metadata["settings"];
    assert!(settings["robot_toml"].contains("[run_loop]"));
    assert_eq!(settings["installation_hash"], installation.fingerprint);
    assert_eq!(settings["installation_toml"], installation.text);
    assert_eq!(metadata["loop"]["thread"], "보통 스레드");
    let summary = &metadata["summary"];
    assert_eq!(summary["end"], "서비스가 끝났다");
    assert_eq!(summary["dropped_records"], "0");
    assert!(summary["ticks"].parse::<u64>().unwrap() > 1000);
}

/// `tools/run_metrics.py`가 서비스 기록의 구간을 읽어 지표를 낸다 (Python mcap으로 같은 파일을 읽는다).
fn check_metrics(folder: &Path) {
    let out = folder.with_extension("json");
    let run = Command::new(common::python())
        .arg("tools/run_metrics.py")
        .arg(folder)
        .arg("--json")
        .arg(&out)
        .current_dir(common::repo())
        .output()
        .expect("run_metrics.py를 띄우지 못했다");
    let text = String::from_utf8_lossy(&run.stdout);
    assert!(
        run.status.success(),
        "{text}\n{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let found: Value = serde_json::from_str(&fs::read_to_string(&out).unwrap()).unwrap();
    let name = folder.file_name().unwrap().to_string_lossy().into_owned();
    let joints = &found[&name]["joints"];
    for joint in JOINT_NAMES {
        assert!(joints[joint].is_object(), "{joint}: {found}");
    }
    // 일어나기, 홈 자세로 가는 관절 이동, 쉬러 가기에서 J2가 움직였다: 구간이 단계 이름이 되어 움직이기마다 넘침을
    // 보고, 모든 움직이기의 뒤처짐에 든다
    assert!(
        joints["j2"]["lag_all_max_deg"].as_f64().unwrap() > 0.0,
        "{joints}"
    );
    let steps: Vec<&str> = joints["j2"]["overshoots"]
        .as_array()
        .unwrap()
        .iter()
        .map(|found| found["step"].as_str().unwrap())
        .collect();
    for kind in ["-wake", "-move", "-rest"] {
        assert!(
            steps.iter().any(|step| step.ends_with(kind)),
            "{kind}: {steps:?}"
        );
    }
    assert!(text.contains(&format!("== {name}")), "{text}");
}
