//! 동작 층(docs/decisions/0047-controller-service.md)을 레포의 로봇 설정, 설치 설정, 부딪힘 검사의 형상으로 본다.
//!
//! - 길 고르기: 쉬러 가는 길과 일어나는 길의 후보(지금 순서 파일 셋의 길) 가운데 자세마다 맞는 길을 고른다
//!   (0044의 만들 때: 순서 파일 시험의 쉬러 가기 자세들을 길 고르기 시험으로 옮긴다).
//! - 시뮬레이션 서버에서 일어나기 → 직선 이동 → 관절 이동 → 쉬러 가기를 끝까지 돌린다.

mod common;

use std::path::{Path, PathBuf};
use std::time::Duration;

use common::start_server;
use horibot_api::{
    Client, ClientKind, Event, Frame, MoveJoint, MoveLine, Phase, ReplyCode, Target, ToController,
};
use horibot_controller::arm::{Arm, Parts, Request, rest_routes, wake_routes};
use horibot_controller::collision::{self, Fingers, Model};
use horibot_controller::installation::Installation;
use horibot_controller::motion::{Context, Job, Worker, plan};
use horibot_controller::settings::{JOINT_NAMES, Settings};
use horibot_servo::sim::{SimBus, SimServo};

const DT: f64 = 0.01;

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

/// 레포의 로봇 설정에 설치 설정을 단 것
fn settings() -> Settings {
    Settings::load_installed(
        &data().join("robot.toml"),
        &data().join("installation.toml"),
    )
    .unwrap_or_else(|e| panic!("{e}"))
    .0
}

fn model(settings: &Settings) -> Model {
    collision::load(&data().join("collision"), settings, Fingers::Swept)
        .unwrap_or_else(|e| panic!("{e}"))
}

fn pose(settings: &Settings, name: &str) -> [f64; 6] {
    *settings.pose(name).unwrap_or_else(|| panic!("자세 {name}"))
}

fn deg(q: [f64; 6]) -> [f64; 6] {
    q.map(f64::to_radians)
}

/// 선반에 앉은 채 J1과 손목이 돌아간 자리 (2026-11-28 실물에서 읽은 각, from-shelf-to-rest.toml). 읽은 J4는 15.9°로
/// 소프트 한계(20° ~ 340°) 밖의 멈춤에 기대 있었고, 토크를 켜면 서보가 한계까지 스스로 간다 (0024): 길은 그 자리에서
/// 고른다
const TURNED_ON_SHELF: [f64; 6] = [-12.7, 50.8, 153.7, 20.0, 16.4, 92.4];
/// 홈 자세에서 손목을 더 돌린 자리 (떨림·처짐 재기, to-rest-via-home.toml)
const WRIST_TURNED: [f64; 6] = [0.0, 15.0, 110.0, 165.0, 110.0, 0.0];

/// 쉬러 가는 길: 홈 자세에서는 곧게, 손목을 더 돌린 자리에서는 홈 자세를 거쳐, 선반에서 돌아간 자리에서는 J2만 세워
/// 뜬 뒤 간다. 일어나는 길: 쉬는 자세에서는 쉬는 자세 위를 거쳐, 선반에서 돌아간 자리에서는 J2만 세워 뜬 뒤 간다
/// (곧게 가면 아래팔이 선반을 긁거나 손목을 돌리다 위팔을 스친다).
#[test]
fn the_wake_and_rest_routes_fit_each_pose() {
    let settings = settings();
    let context = Context::from_settings(&settings, Some(model(&settings)), DT).unwrap();
    let (rest, above, home) = (
        pose(&settings, "rest"),
        pose(&settings, "rest_above"),
        pose(&settings, "home"),
    );
    let chosen = |start: [f64; 6], routes| {
        let planned = plan(
            &context,
            &Job {
                id: 1,
                start,
                routes,
            },
        )
        .unwrap_or_else(|e| panic!("{:?}에서 막혔다: {e:?}", start.map(f64::to_degrees)));
        println!(
            "{:?}: 길 {} ({})",
            start.map(|v| (v.to_degrees() * 10.0).round() / 10.0),
            planned.route + 1,
            planned.nearest
        );
        planned.route
    };
    let to_rest = |start: [f64; 6]| chosen(start, rest_routes(&start, &rest, &above, &home));
    let to_home = |start: [f64; 6]| chosen(start, wake_routes(&start, &above, &home));
    assert_eq!(to_rest(home), 0, "홈 자세에서는 쉬는 자세 위로 곧게");
    assert_eq!(
        to_rest(deg(WRIST_TURNED)),
        1,
        "손목을 더 돌렸으면 홈 자세를 거쳐"
    );
    assert_eq!(
        to_rest(deg(TURNED_ON_SHELF)),
        2,
        "선반에서 돌아갔으면 J2만 세워 뜬 뒤"
    );
    assert_eq!(to_home(rest), 1, "쉬는 자세에서는 쉬는 자세 위를 거쳐");
    assert_eq!(
        to_home(deg(TURNED_ON_SHELF)),
        2,
        "선반에서 돌아갔으면 J2만 세워 뜬 뒤"
    );
}

/// 시뮬레이션 서보: 로봇 설정의 방향과 위치 오프셋으로 단다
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

struct Sim {
    arm: Arm<SimBus>,
    t: f64,
    replies: Vec<(u64, u64, horibot_api::Reply)>,
    events: Vec<Event>,
    notes: Vec<String>,
}

impl Sim {
    fn tick(&mut self) {
        self.t += DT;
        self.arm.tick(self.t, DT, None);
        self.collect();
    }

    fn collect(&mut self) {
        let outputs = self.arm.take_outputs();
        self.replies.extend(outputs.replies);
        self.events.extend(outputs.events);
        self.notes.extend(outputs.notes);
    }

    fn send(&mut self, client: &Client, id: u64, command: ToController) {
        self.arm.command(Request {
            client: client.clone(),
            id: Some(id),
            command,
        });
        self.collect();
    }

    fn until(&mut self, limit: usize, what: &str, done: impl Fn(&Self) -> bool) {
        for _ in 0..limit {
            if done(self) {
                return;
            }
            self.tick();
        }
        assert!(
            done(self),
            "{what}: {limit}박자 안에 되지 않았다. 이벤트 {:?}, 안내 {:?}",
            self.events,
            self.notes
        );
    }

    fn answered(&self, id: u64) -> Option<ReplyCode> {
        self.replies
            .iter()
            .find(|(_, known, _)| *known == id)
            .map(|(_, _, reply)| reply.code)
    }

    fn done(&self, id: u64) -> bool {
        self.events
            .iter()
            .any(|e| matches!(e, Event::Done { command } if command.id == id))
    }
}

#[test]
fn the_arm_wakes_moves_and_rests_on_the_simulation() {
    let (_server, address) = start_server();
    let settings = settings();
    // 서버는 서보를 흉내 내므로 관절 각 보정을 뺀 서보 각으로 시작한다
    let rest = settings.servo_angles(&pose(&settings, "rest")).unwrap();
    let start: Vec<(String, f64)> = JOINT_NAMES
        .iter()
        .zip(rest)
        .map(|(name, angle)| ((*name).to_owned(), angle))
        .collect();
    let bus = SimBus::connect_at(
        &address,
        Duration::from_secs_f64(DT),
        &sim_servos(&settings),
        &start,
    )
    .unwrap();
    let context = Context::from_settings(&settings, Some(model(&settings)), DT).unwrap();
    let parts = Parts {
        installation: Installation::load(&data().join("installation.toml")).unwrap(),
        worker: Worker::inline(context),
        jog: None,
        auto: false,
        sim: true,
        settings: settings.clone(),
    };
    let arm = Arm::new(bus, parts, 0.0).unwrap_or_else(|e| panic!("{e}"));
    let mut sim = Sim {
        arm,
        t: 0.0,
        replies: Vec::new(),
        events: Vec::new(),
        notes: Vec::new(),
    };
    sim.collect();
    assert_eq!(sim.arm.phase(), Phase::Off);
    let who = Client {
        kind: ClientKind::Test,
        name: "시험".to_owned(),
        session: Some(1),
    };
    sim.send(&who, 1, ToController::TakeControl);
    sim.send(&who, 2, ToController::Wake);
    assert_eq!(sim.answered(2), Some(ReplyCode::Ok), "{:?}", sim.replies);
    sim.until(4000, "일어나기", |sim| sim.arm.phase() == Phase::Ready);
    assert!(
        sim.notes
            .iter()
            .any(|note| note.starts_with("일어나기: 길 2")),
        "쉬는 자세에서는 쉬는 자세 위를 거쳐 일어난다: {:?}",
        sim.notes
    );
    let home = pose(&settings, "home");
    for (k, (target, expected)) in sim.arm.view().targets.iter().zip(home).enumerate() {
        assert!((target - expected).abs() < 1e-9, "{k}");
    }
    // 끝점을 베이스 기준으로 30 mm 올렸다가 홈 자세로 돌아온다
    sim.send(
        &who,
        3,
        ToController::MoveLine(MoveLine {
            to: Target::Offset {
                frame: Frame::Base,
                offset_mm: [0.0, 0.0, 30.0],
            },
            speed_mm_s: Some(20.0),
        }),
    );
    sim.send(
        &who,
        4,
        ToController::MoveJoint(MoveJoint {
            to: Target::Named {
                name: "home".to_owned(),
            },
            speed_percent: Some(50.0),
        }),
    );
    sim.until(3000, "직선 이동과 관절 이동", |sim| {
        sim.done(3) && sim.done(4)
    });
    assert_eq!(sim.answered(3), Some(ReplyCode::Ok));
    assert_eq!(sim.answered(4), Some(ReplyCode::Ok));
    sim.send(&who, 5, ToController::Rest);
    sim.until(6000, "쉬러 가기", |sim| sim.arm.phase() == Phase::Off);
    assert_eq!(sim.answered(5), Some(ReplyCode::Ok));
    let phases: Vec<Phase> = sim
        .events
        .iter()
        .filter_map(|event| match event {
            Event::PhaseChanged { phase, .. } => Some(*phase),
            _ => None,
        })
        .collect();
    assert_eq!(
        phases,
        [Phase::Waking, Phase::Ready, Phase::Resting, Phase::Off],
        "{:?}",
        sim.notes
    );
    assert!(
        !sim.events.iter().any(|e| matches!(
            e,
            Event::Failed { .. } | Event::ProtectiveStop { .. } | Event::Fault { .. }
        )),
        "{:?}",
        sim.events
    );
}
