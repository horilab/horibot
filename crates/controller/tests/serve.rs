//! 컨트롤러 서비스(docs/decisions/0047-controller-service.md의 만드는 순서 3, 4, 5)를 시뮬레이션 서버에 붙여, 로봇
//! 모듈과 같은 클라이언트(`horibot-client`)로 하루를 돌린다: 인사 → 응용은 수동 모드에서 움직이지 못함 → 일어나기 →
//! 직선 이동 → 관절 이동 → 움직이는 중에 연결이 끊기면 보호 정지 → 사람 쪽의 확인 → 쉬러 가기 → 끄기. 끄기는
//! 컨트롤러 파이처럼 기록을 닫은 뒤 남은 기록을 올리고(가짜) "꺼도 된다"를 알린 뒤 서비스가 끝난다. 끝나면 그
//! 하루의 기록(MCAP)을 읽고, `tools/run_metrics.py`가 같은 기록을 읽는지 본다.

mod common;

use std::collections::BTreeMap;
use std::fs;
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use common::start_server;
use horibot_api::{
    Backend, ClientKind, Event, Frame, Mode, Motion, MoveJoint, MoveLine, Phase, ReplyCode, Safety,
    StopCause, Target, ToController,
};
use horibot_client::{Error, Finished, Robot};
use horibot_controller::collision::{self, Fingers, Model};
use horibot_controller::installation::Installation;
use horibot_controller::recorder;
use horibot_controller::service::{Config, PowerOff, RecordsSetup, Service, UPLOAD_LIMIT};
use horibot_controller::settings::{JOINT_NAMES, Settings};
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
    let records_root = std::env::temp_dir().join(format!("horibot-serve-{}", std::process::id()));
    let _ = fs::remove_dir_all(&records_root);
    // 끄기 뒤의 기록 올리기 (가짜): 받은 상한과, 그때 기록 파일이 닫혀 있었는지(끝의 요약이 있다)를 남긴다
    let upload: Arc<Mutex<Option<(Duration, bool)>>> = Arc::new(Mutex::new(None));
    let seen = Arc::clone(&upload);
    let root = records_root.clone();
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
    };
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
        records: Some(RecordsSetup {
            root: records_root.clone(),
            robot_toml: fs::read_to_string(data().join("robot.toml")).unwrap(),
            installation_path: data().join("installation.toml"),
            link: format!("시뮬레이션 {address}"),
            environment: None,
        }),
        power_off: Some(power_off),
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

        // 끄기: 꺼짐에서는 바로 끄는 중이 되고, 기록을 닫아 남은 기록을 올린 뒤 "꺼도 된다"를 알리고, 서비스가
        // 끝나며 연결을 닫는다
        pendant.command(ToController::Shutdown).await.unwrap();
        wait_for(&mut pendant, "끄기", |event| match event {
            Event::PhaseChanged {
                phase: Phase::ShuttingDown,
                ..
            } => Some(()),
            _ => None,
        })
        .await;
        let (uploaded, detail) = wait_for(&mut pendant, "꺼도 된다", |event| match event {
            Event::PowerOff { uploaded, detail } => Some((*uploaded, detail.clone())),
            _ => None,
        })
        .await;
        assert!(uploaded, "{detail}");
        assert!(detail.starts_with("꺼도 된다"), "{detail}");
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
    let records = ended.records.expect("기록을 남겨야 한다");
    assert_eq!((records.files, records.dropped), (1, 0));
    assert_eq!(records.error, None);
    check_records(&records.folder, &installation);
    check_metrics(&records.folder);
    fs::remove_dir_all(&records_root).unwrap();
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
    assert!(name.contains("_serve-"), "{name}");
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
    // 구간: 일어나기, 직선 이동, 관절 이동, 끊겨 선 이동, 쉬러 가기 (막힌 이동은 줄에 서지 않았다)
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
