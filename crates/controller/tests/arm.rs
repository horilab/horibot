//! 동작 층(docs/decisions/0047-controller-service.md)을 레포의 로봇 설정, 설치 설정, 부딪힘 검사의 형상으로 본다.
//!
//! - 길 고르기: 쉬러 가는 길과 일어나는 길의 후보(지금 순서 파일 셋의 길) 가운데 자세마다 맞는 길을 고른다
//!   (0044의 만들 때: 순서 파일 시험의 쉬러 가기 자세들을 길 고르기 시험으로 옮긴다).
//! - 시뮬레이션 서버에서 일어나기 → 직선 이동 → 관절 이동 → 쉬러 가기를 끝까지 돌린다.
//! - 뜨겁고 보호 정지 중인 팔을 사람 쪽이 조그로 빼낸 뒤 쉬러 보낸다 (가짜 서보: 온도를 정해 둔다).

mod common;

use std::path::{Path, PathBuf};
use std::time::Duration;

use common::start_server;
use horibot_api::{
    Client, ClientKind, Event, Frame, Jog, JogFrame, JogKind, JogSpeed, Motion, MoveJoint,
    MoveLine, Phase, ReasonKind, ReplyCode, Safety, Target, ToController,
};
use horibot_controller::arm::{Arm, Parts, Request, rest_routes, wake_routes};
use horibot_controller::collision::{self, Fingers, Model};
use horibot_controller::heat::Level;
use horibot_controller::installation::Installation;
use horibot_controller::jog::{Guard, JogKit};
use horibot_controller::motion::{Context, Job, Worker, plan};
use horibot_controller::plan::{MotionLimits, Planner};
use horibot_controller::poses::AppPoses;
use horibot_controller::settings::{JOINT_NAMES, Joint, Settings};
use horibot_servo::feetech::ServoBus;
use horibot_servo::feetech::fake::{FakeServo, open_fake_bus};
use horibot_servo::feetech::registers as reg;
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
                human: false,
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
    let to_rest = |start: [f64; 6]| chosen(start, rest_routes(&start, &rest, &above, &home, false));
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

/// 블렌드 (0033): 레포의 로봇 설정과 부딪힘 형상으로 경유 자세 묶음을 블렌드하면 안쪽 경유 자세에서 서지 않고
/// (서는 자세는 끝 자세뿐), 경유 자세마다 서는 것보다 빨리 끝나며, 검사한 길(꼭짓점)이 가는 길을 덮는다. 정밀하게
/// 서기를 같이 쓰면 마지막 자세의 다가가는 자리에서 서고 거기서 곧게 다가간다.
#[test]
fn blended_waypoints_pass_without_stopping_on_the_real_model() {
    use horibot_controller::motion::{Goal, Leg};
    use horibot_controller::plan::Share;
    let settings = settings();
    let context = Context::from_settings(&settings, Some(model(&settings)), DT).unwrap();
    let home = pose(&settings, "home");
    let goals = [
        deg([-30.0, 20.0, 110.0, 165.0, 100.0, 0.0]),
        deg([-30.0, 30.0, 120.0, 150.0, 80.0, 20.0]),
        deg([0.0, 30.0, 120.0, 150.0, 80.0, 20.0]),
    ];
    let share = Share::uniform(1.0);
    let planned = |legs: Vec<Leg>| {
        plan(
            &context,
            &Job {
                id: 1,
                start: home,
                routes: vec![legs],
                human: false,
            },
        )
        .unwrap_or_else(|e| panic!("{e:?}"))
    };
    let duration = |planned: &horibot_controller::motion::Planned| -> f64 {
        planned
            .legs
            .iter()
            .map(|leg| leg.points.last().unwrap().0)
            .sum()
    };
    let stopping = planned(
        goals
            .iter()
            .map(|q| Leg::Joint {
                goal: Goal::Joints(*q),
                share,
            })
            .collect(),
    );
    let blended = planned(vec![Leg::Blend {
        goals: goals.to_vec(),
        share,
        blend: 20.0,
        precise: false,
    }]);
    assert_eq!(blended.stops, vec![goals[2]], "서는 자세는 끝 자세뿐");
    assert_eq!(blended.end, goals[2]);
    assert_eq!(blended.path.first(), Some(&home));
    assert_eq!(blended.path.last(), Some(&goals[2]));
    assert!(
        blended.path.len() > goals.len() + 1,
        "{:?}",
        blended.path.len()
    );
    let (stop_s, blend_s) = (duration(&stopping), duration(&blended));
    println!("경유 자세마다 서면 {stop_s:.2} s, 블렌드 20 mm {blend_s:.2} s");
    assert!(blend_s < stop_s - 0.3, "{blend_s} {stop_s}");
    let precise = planned(vec![Leg::Blend {
        goals: goals.to_vec(),
        share,
        blend: 20.0,
        precise: true,
    }]);
    assert_eq!(
        precise.stops.len(),
        2,
        "다가가는 자리와 끝 자세: {:?}",
        precise.stops
    );
    assert_eq!(precise.stops[1], goals[2]);
    let mut below = precise.stops[0].iter().zip(&goals[2]).take(5);
    assert!(below.all(|(at, goal)| (at - (goal - 4f64.to_radians())).abs() < 1e-9));
}

/// 젠가 날의 준비 자세 (0050의 10): 설계 코드에서 고른 자세가 레포의 부딪힘 형상으로도 길을 낸다. 쉬러 갈 때는
/// 준비 자세를 거치고(대기 자세에서도), 쉬는 자세 위와 쉬러 가다 선 자리에서는 곧게 간다. 일어날 때는 쉬는 자세 위를
/// 거쳐 준비 자세로 간다. 선반에서 손목이 돌아간 자리(J4 20°)에서는 준비 자세(J4 329°)까지 손목을 크게 돌리다
/// 위팔이 D405 받침에 닿아 길이 막힌다: 홈 자세를 거치면 물체(젠가 탑) 자리로 들어가므로 거치지 않고, 사람이 조그로
/// 손목을 돌린 뒤 보낸다.
#[test]
fn the_rest_route_goes_through_the_jenga_ready_pose() {
    const READY: [f64; 6] = [-35.0, 20.0, 140.0, 329.0, 0.0, 0.0];
    const WAIT: [f64; 6] = [-90.0, 5.0, 0.0, 200.0, 90.0, 0.0];
    let settings = settings();
    let context = Context::from_settings(&settings, Some(model(&settings)), DT).unwrap();
    let (rest, above, ready) = (
        pose(&settings, "rest"),
        pose(&settings, "rest_above"),
        deg(READY),
    );
    let chosen = |start: [f64; 6], routes: Vec<Vec<_>>| {
        let planned = plan(
            &context,
            &Job {
                id: 1,
                start,
                routes,
                human: false,
            },
        )
        .unwrap_or_else(|e| panic!("{:?}에서 막혔다: {e:?}", start.map(f64::to_degrees)));
        planned.route
    };
    let routes = |start: [f64; 6]| rest_routes(&start, &rest, &above, &ready, true);
    for (start, what) in [(ready, "준비 자세"), (deg(WAIT), "대기 자세")] {
        let candidates = routes(start);
        assert_eq!(chosen(start, candidates.clone()), 0, "{what}에서");
        assert_eq!(candidates[0].len(), 3, "{what}에서 준비 자세를 거쳐");
    }
    let candidates = routes(above);
    assert_eq!(candidates.len(), 1, "쉬는 자세 위에서는 곧게만");
    assert_eq!(chosen(above, candidates), 0);
    let mut between = above;
    between[1] = (above[1] + rest[1]) / 2.0;
    between[4] = (above[4] + rest[4]) / 2.0;
    assert_eq!(routes(between).len(), 1, "쉬러 가다 선 자리에서도 곧게");
    let shelf = deg(TURNED_ON_SHELF);
    assert!(
        plan(
            &context,
            &Job {
                id: 1,
                start: shelf,
                routes: routes(shelf),
                human: false,
            },
        )
        .is_err(),
        "선반에서 손목이 돌아간 자리에서는 막힌다 (홈 자세를 거치지 않는다)"
    );
    assert_eq!(
        chosen(rest, wake_routes(&rest, &above, &ready)),
        1,
        "일어날 때는 쉬는 자세 위를 거쳐"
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
            p_gain: joint.p_gain(),
        })
        .collect()
}

struct Sim<B: ServoBus = SimBus> {
    arm: Arm<B>,
    t: f64,
    replies: Vec<(u64, u64, horibot_api::Reply)>,
    events: Vec<Event>,
    notes: Vec<String>,
}

impl<B: ServoBus> Sim<B> {
    /// 번호 없이 보낸다 (조그 같은 흐름 입력)
    fn flow(&mut self, client: &Client, command: ToController) {
        self.arm.command(Request {
            client: client.clone(),
            id: None,
            command,
        });
        self.collect();
    }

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
            .any(|e| matches!(e, Event::Done { command, .. } if command.id == id))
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
        poses: AppPoses::memory(),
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
            guard: None,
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
            accel_percent: None,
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

/// 뜨겁고 보호 정지 중인 팔 (0047의 멈춤과 고장): 조종권을 쥔 사람 쪽은 확인 전에도 조그로 팔을 빼내고 쉬러 보낸다.
/// 멈춘 까닭은 따지지 않는다: 여기서는 토크가 켜진 채 다시 뜬 컨트롤러가 이어받은 팔(까닭: 그 밖)이 뜨겁다. 뜨겁지
/// 않은 동안과 응용의 조그는 받지 않는다. 한계와 부딪힘 지킴이는 보통 조그와 같은 조그 단계다.
#[test]
fn a_person_jogs_a_hot_stopped_arm_out_and_sends_it_to_rest() {
    let settings = settings();
    let hot = settings.run_loop.temperature_rest as i32 + 2;
    let home = pose(&settings, "home");
    let servo_home = settings.servo_angles(&home).unwrap();
    // 홈 자세에서 토크가 켜진 채 버티는 뜨거운 서보
    let fake = |joint: &Joint, angle: f64| {
        let calibration = joint.calibration.expect("영점");
        let raw = calibration.raw_at(angle).round() as i32;
        let mut fake = FakeServo::with(joint.id, joint.model_number, raw);
        fake.set(reg::POSITION_OFFSET, calibration.position_offset);
        fake.set(reg::GOAL_POSITION, raw);
        fake.set(reg::TORQUE_ENABLE, reg::TORQUE_ON);
        fake.set_voltage(121);
        fake.set(reg::PRESENT_TEMPERATURE, hot);
        fake
    };
    let mut fakes: Vec<FakeServo> = JOINT_NAMES
        .iter()
        .zip(servo_home)
        .map(|(name, angle)| fake(settings.joint(name).unwrap(), angle))
        .collect();
    fakes.push(fake(&settings.gripper.as_ref().unwrap().joint, 0.0));
    let context = Context::from_settings(&settings, Some(model(&settings)), DT).unwrap();
    let limits = MotionLimits::arm(&settings, true).unwrap();
    let acceleration = std::array::from_fn(|k| limits.acceleration[k]);
    let kit = JogKit {
        settings: settings.jog,
        kinematics: settings.kinematics.clone(),
        rest: pose(&settings, "rest"),
        rest_above: pose(&settings, "rest_above"),
        home,
        seat_within: 5f64.to_radians(),
        home_speed: 0.5,
        limits,
        guard: Guard::inline(model(&settings), acceleration),
    };
    let planner = Planner::inline(DT);
    let parts = Parts {
        installation: Installation::load(&data().join("installation.toml")).unwrap(),
        worker: Worker::inline(context),
        jog: Some((kit, planner)),
        auto: false,
        // 가짜 서보의 EEPROM은 로봇 설정의 값이 아니다 (견주지 않는다)
        sim: true,
        poses: AppPoses::memory(),
        settings: settings.clone(),
    };
    let arm = Arm::new(open_fake_bus(fakes), parts, 0.0).unwrap_or_else(|e| panic!("{e}"));
    let mut sim = Sim {
        arm,
        t: 0.0,
        replies: Vec::new(),
        events: Vec::new(),
        notes: Vec::new(),
    };
    sim.collect();
    assert_eq!(sim.arm.phase(), Phase::Ready, "{:?}", sim.events);
    assert_eq!(sim.arm.safety(), Safety::Stopped);
    let who = Client {
        kind: ClientKind::Test,
        name: "시험".to_owned(),
        session: Some(1),
    };
    let app = Client {
        kind: ClientKind::RobotModule,
        name: "응용".to_owned(),
        session: Some(2),
    };
    let jog = |j1: f64| {
        ToController::Jog(Jog {
            kind: JogKind::Joint,
            frame: JogFrame::Base,
            axes: [j1, 0.0, 0.0, 0.0, 0.0, 0.0],
            speed: JogSpeed::Slow,
        })
    };
    sim.send(&who, 1, ToController::TakeControl);
    assert_eq!(sim.answered(1), Some(ReplyCode::Ok));
    // 판단 창이 차기 전(아직 뜨거운 줄 모른다)의 보호 정지: 확인이 먼저라 조그를 받지 않는다
    assert!(!sim.arm.hot_stop());
    sim.send(&who, 2, jog(1.0));
    assert_eq!(sim.answered(2), Some(ReplyCode::BadState));
    sim.until(300, "뜨거운 줄 앎", |sim| sim.arm.hot_stop());
    sim.tick();
    let view = sim.arm.view();
    assert_eq!(view.heat, Level::Rest);
    assert_eq!(
        view.reason.as_ref().map(|reason| reason.kind),
        Some(ReasonKind::Overheat)
    );
    // 응용의 조그는 받지 않는다
    sim.send(&app, 3, jog(1.0));
    assert_eq!(sim.answered(3), Some(ReplyCode::BadState));
    // 사람 쪽의 조그: J1을 + 쪽으로 민다 (50 ms마다 보낸다)
    let before = sim.arm.view().targets;
    for k in 0..150 {
        if k % 5 == 0 {
            sim.flow(&who, jog(1.0));
        }
        sim.tick();
    }
    assert_eq!(sim.arm.view().motion, Motion::Jogging, "{:?}", sim.events);
    let after = sim.arm.view().targets;
    assert!(
        (after[0] - before[0]).to_degrees() > 1.0,
        "J1이 움직인다: {:.2}° → {:.2}°",
        before[0].to_degrees(),
        after[0].to_degrees()
    );
    assert!(sim.arm.hot_stop(), "뜨거운 채, 확인 전이다");
    // 놓으면 선다
    sim.flow(&who, jog(0.0));
    sim.until(300, "조그가 섬", |sim| sim.arm.still());
    // 쉬러 보낸다: 뜨거운 채로 앉아 토크를 끈다
    sim.send(&who, 4, ToController::Rest);
    sim.until(6000, "쉬러 가기", |sim| sim.arm.phase() == Phase::Off);
    assert_eq!(sim.answered(4), Some(ReplyCode::Ok), "{:?}", sim.replies);
    assert!(
        !sim.events
            .iter()
            .any(|e| matches!(e, Event::Fault { .. } | Event::Failed { .. })),
        "{:?}",
        sim.events
    );
}
