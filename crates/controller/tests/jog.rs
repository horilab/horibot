//! 게임패드 조그 (docs/decisions/0043)를 시뮬레이션에서 본다: 조그 순서(data/scripts/jog.toml)를 사람 대신 정해 둔
//! 게임패드 입력으로 끝까지 돌린다. LT를 쥐고 J1을 밀고, 직교 조그(빠름)로 바꿔 도구를 책상 쪽으로 밀면 지킴이가
//! 느리게 하며 톡톡 떨다가 여유 앞에서 세우고, 홈 버튼으로 홈 자세에 가고, +로 끝내면 남은 움직이기를 다시 보고
//! 쉬는 자세에 앉아 토크를 끈다. 정밀 조그(툭 밀 때마다 한 걸음)와 RT의 그리퍼도 본다.

mod common;

use std::path::{Path, PathBuf};

use common::start_server;
use horibot_controller::check::Console;
use horibot_controller::collision::{self, Fingers, Model, WINDOW_MM};
use horibot_controller::gamepad::{Buzz, PadState, button};
use horibot_controller::jog::{Command, Guard, JogKit, PadJog, approach_window, assess};
use horibot_controller::joints::{Caps, Joints, Servo};
use horibot_controller::plan::MotionLimits;
use horibot_controller::runloop::RunLoop;
use horibot_controller::runner::{Runner, Script, Status};
use horibot_controller::settings::Settings;
use horibot_servo::sim::{SimBus, SimServo};

const DT: f64 = 0.01;

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

/// 레포의 로봇 설정에 설치 설정(도구 끝점, 사람이 서는 쪽, 안전 평면)을 단 것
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

fn script(settings: &Settings) -> Script {
    let text = std::fs::read_to_string(data().join("scripts/jog.toml")).unwrap();
    Script::parse(&text, settings).unwrap_or_else(|e| panic!("{e}"))
}

/// 정해 둔 게임패드 입력으로 조그하는 사람: 조그 단계가 시작된 뒤 흐른 시간으로 입력을 고른다. 멈춤에서는 바로
/// 누른다.
struct Player {
    plan: fn(f64) -> PadState,
    now: f64,
    jog_started: Option<f64>,
    said: Vec<(f64, String)>,
    buzzes: Vec<(f64, Buzz)>,
    waiting: bool,
    /// 게임패드가 끊긴 동안 (조그 단계가 시작된 뒤 시각 [s], 처음과 끝)
    lost: Option<(f64, f64)>,
}

impl Player {
    fn new(plan: fn(f64) -> PadState) -> Self {
        Self {
            plan,
            now: 0.0,
            jog_started: None,
            said: Vec::new(),
            buzzes: Vec::new(),
            waiting: false,
            lost: None,
        }
    }

    fn is_lost(&self) -> bool {
        match (self.lost, self.jog_started) {
            (Some((from, to)), Some(start)) => (from..to).contains(&(self.now - start)),
            _ => false,
        }
    }

    fn said(&self, part: &str) -> Option<f64> {
        self.said
            .iter()
            .find(|(_, text)| text.contains(part))
            .map(|(t, _)| *t)
    }
}

impl Console for Player {
    fn say(&mut self, text: &str) {
        if self.jog_started.is_none() && text.contains("-jog] 조그 (") {
            self.jog_started = Some(self.now);
        }
        self.said.push((self.now, text.to_owned()));
    }
    fn ask(&mut self, _question: &str) -> String {
        String::new()
    }
    fn begin_wait(&mut self, prompt: &str) {
        self.said.push((self.now, prompt.to_owned()));
        self.waiting = true;
    }
    fn enter_pressed(&mut self) -> bool {
        std::mem::take(&mut self.waiting)
    }
    fn status(&mut self, _text: &str) {}
    fn stop_requested(&mut self) -> Option<String> {
        self.is_lost().then(|| {
            "게임패드가 끊겼다 (꺼졌거나 잠들었거나 동글이 빠졌다). 그 자리에 섰다".to_owned()
        })
    }
    fn pad(&mut self) -> Option<PadState> {
        // 끊긴 동안 읽히는 것은 모두 뗀 상태다 (읽기 스레드가 지운다)
        if self.is_lost() {
            return Some(PadState::default());
        }
        Some(
            self.jog_started
                .map_or_else(PadState::default, |start| (self.plan)(self.now - start)),
        )
    }
    fn buzz(&mut self, buzz: Buzz) {
        self.buzzes.push((self.now, buzz));
    }
    fn pad_lost(&mut self) -> bool {
        self.is_lost()
    }
}

fn press(buttons: u32, lt: f64) -> PadState {
    PadState {
        buttons,
        lt,
        ..PadState::default()
    }
}

fn held(f: impl Fn(&mut PadState)) -> PadState {
    let mut pad = press(0, 1.0);
    f(&mut pad);
    pad
}

/// 조그 단계가 시작된 뒤 `t` 초의 입력.
fn plan(t: f64) -> PadState {
    match t {
        t if t < 0.4 => PadState::default(),
        // 관절 조그, 이동 느림(5°/s): LT를 쥐고(스틱 가운데) 왼 스틱 오른쪽 끝으로 J1 +. LT를 쥘 때 스틱이 기울어
        // 있으면 가운데로 돌아올 때까지 움직이지 않는다
        t if t < 0.5 => held(|_| {}),
        t if t < 2.5 => held(|pad| pad.left[0] = 1.0),
        t if t < 3.0 => PadState::default(),
        // LT를 뗀 채 Y로 직교 조그, RB 두 번으로 빠름(60 mm/s)
        t if t < 3.1 => press(button::Y, 0.0),
        t if t < 3.2 => PadState::default(),
        t if t < 3.3 => press(button::RB, 0.0),
        t if t < 3.4 => PadState::default(),
        t if t < 3.5 => press(button::RB, 0.0),
        t if t < 3.6 => PadState::default(),
        // LT를 쥐고 (스틱 가운데), 오른 스틱 아래 끝으로 도구를 책상 쪽으로 민다
        t if t < 3.7 => held(|_| {}),
        t if t < 14.0 => held(|pad| pad.right[1] = -1.0),
        t if t < 14.5 => PadState::default(),
        // LT를 쥔 채 홈 버튼, 홈 자세에 닿을 때까지 LT를 쥐고 있는다
        t if t < 14.6 => held(|_| {}),
        t if t < 14.7 => held(|pad| pad.buttons = button::HOME),
        t if t < 24.0 => held(|_| {}),
        // LT를 뗀 채 +로 조그를 끝낸다
        t if t < 24.5 => PadState::default(),
        t if t < 24.6 => press(button::PLUS, 0.0),
        _ => PadState::default(),
    }
}

/// 관절 조그도 홈 자세에서는 직교 조그(베이스 기준)의 같은 키와 같은 쪽으로 간다 (0043: 두 조그를 따로 외우지
/// 않는다). 왼 스틱 가로(J1)와 오른 스틱 세로(J3)는 도구 끝이 가는 쪽을, 오른 스틱 가로(J6)와 십자 키(J4, J5)는
/// 도는 쪽을 견준다. 왼 스틱 ↑(J2)는 위팔을 들어 도구 끝이 위로 간다: 2026-11-29 첫 시뮬레이션 조그에서 직교의
/// "멀리"와 맞춘 쪽(위팔이 사람 쪽으로 숙으며 도구가 내려간다)을 사용자가 위아래가 반대라고 했다.
#[test]
fn joint_keys_move_like_the_cartesian_keys_at_home() {
    let settings = settings();
    let kinematics = &settings.kinematics;
    let home = *settings.pose("home").unwrap();
    let flange = kinematics.forward(&home);
    let tool = kinematics.tool();
    let r: [f64; 3] =
        std::array::from_fn(|i| (0..3).map(|k| flange.rotation[i][k] * tool[k]).sum());
    let jacobian = kinematics.jacobian(&home);
    let mut joint = PadJog::new(settings.jog);
    let mut cartesian = PadJog::new(settings.jog);
    cartesian.update(&press(button::Y, 0.0), false, &flange.rotation);
    cartesian.update(&PadState::default(), false, &flange.rotation);
    for jog in [&mut joint, &mut cartesian] {
        jog.update(&held(|_| {}), false, &flange.rotation);
    }
    /// (이름, 미는 입력, 도는 키인가)
    type Key = (&'static str, fn(&mut PadState), bool);
    let keys: [Key; 6] = [
        ("왼 스틱 오른쪽 (J1)", |p| p.left[0] = 1.0, false),
        ("왼 스틱 위 (J2)", |p| p.left[1] = 1.0, false),
        ("오른 스틱 위 (J3)", |p| p.right[1] = 1.0, false),
        ("십자 키 위 (J4)", |p| p.dpad[1] = 1, true),
        ("십자 키 오른쪽 (J5)", |p| p.dpad[0] = 1, true),
        ("오른 스틱 오른쪽 (J6)", |p| p.right[0] = 1.0, true),
    ];
    let mut wrong = Vec::new();
    for (name, push, turns) in keys {
        let Command::Joint(qd) = joint.update(&held(push), false, &flange.rotation).command else {
            panic!("{name}: 관절 조그가 아니다");
        };
        let Command::Tool(want) = cartesian
            .update(&held(push), false, &flange.rotation)
            .command
        else {
            panic!("{name}: 직교 조그가 아니다");
        };
        // 관절 속도 → 플랜지 속도 → 도구 끝점 속도 (v + ω × r)
        let twist: [f64; 6] =
            std::array::from_fn(|row| (0..6).map(|k| jacobian[row][k] * qd[k]).sum());
        let w = [twist[3], twist[4], twist[5]];
        let turn = [
            w[1] * r[2] - w[2] * r[1],
            w[2] * r[0] - w[0] * r[2],
            w[0] * r[1] - w[1] * r[0],
        ];
        let (got, wanted): ([f64; 3], [f64; 3]) = if turns {
            (w, [want[3], want[4], want[5]])
        } else if name.contains("J2") {
            // 위팔을 든다: 도구 끝이 위로
            (std::array::from_fn(|k| twist[k] + turn[k]), [0.0, 0.0, 1.0])
        } else {
            (
                std::array::from_fn(|k| twist[k] + turn[k]),
                [want[0], want[1], want[2]],
            )
        };
        let dot: f64 = got.iter().zip(&wanted).map(|(a, b)| a * b).sum();
        if dot <= 0.0 {
            wrong.push(format!("{name}: 관절 {got:?}, 직교 {wanted:?}"));
        }
    }
    assert!(wrong.is_empty(), "반대쪽으로 간다:\n{}", wrong.join("\n"));
}

/// 조그 순서는 쉬는 자세에서 떠나 홈 자세에서 조그하고, 조그 단계까지만 시작할 때 부딪힘 검사를 한다.
#[test]
fn the_jog_script_checks_only_up_to_the_jog_step() {
    let settings = settings();
    let script = script(&settings);
    let rest = *settings.pose("rest").unwrap();
    let summary = script
        .check_collisions(&model(&settings), &rest)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(summary.contains("움직이기 2개를 지난다"), "{summary}");
    assert!(summary.contains("3번째 단계의 조그까지"), "{summary}");
}

/// 지킴이: 멈춘 채면 막지 않는다. 홈 자세에서 도구를 책상 쪽(-z)으로 미는 관절 속도는, 책상에 가까워지면 다가가는
/// 것으로 보고 느리게 하고, 여유 앞에서는 세운다. 반대쪽(위)으로는 세우지 않는다 (다른 짝이 다가오면 느려질 수는
/// 있다: 도구를 올리면 팔꿈치가 접혀 위팔과 그리퍼가 가까워진다).
#[test]
fn the_guard_slows_and_stops_before_the_desk() {
    let settings = settings();
    let model_for_self = model(&settings);
    let home_for_self = *settings.pose("home").unwrap();
    // 팔 자기 부품끼리는 8 mm 안에서만 다가감을 본다: 홈 자세의 이웃 부품(아래팔 ↔ 손목 2 몸통 10 mm 같은 것)이
    // 있어도 팔꿈치와 손목을 보통 빠르기로 움직이면 느려지지 않는다 (2026-11-29 시뮬레이션 조그에서 267번 떨었다)
    for k in 2..6 {
        for sign in [1.0, -1.0] {
            let mut qd = [0.0; 6];
            qd[k] = sign * 8f64.to_radians();
            let watch = assess(
                &model_for_self,
                &home_for_self,
                &qd,
                &[settings.run_loop.max_acceleration; 6],
                WINDOW_MM,
                1,
            );
            assert!(
                !watch.approaching && watch.scale == 1.0 && watch.stop.is_none(),
                "J{} {sign}: {watch:?}",
                k + 1
            );
            // 조그 칸에도 늘 붙어 있는 손목 안의 짝을 보이지 않는다
            assert!(watch.near.is_none(), "J{} {sign}: {watch:?}", k + 1);
        }
    }
    let model = model(&settings);
    let kinematics = &settings.kinematics;
    let accel = &[settings.run_loop.max_acceleration; 6];
    let home = *settings.pose("home").unwrap();
    let still = assess(&model, &home, &[0.0; 6], accel, WINDOW_MM, 1);
    assert!(still.stop.is_none() && still.scale == 1.0, "{still:?}");
    assert!(
        still.near.is_none(),
        "홈 자세에서는 창 안에 든 짝이 없다: {still:?}"
    );
    // 도구 끝점을 30 mm/s로 아래로: 관절 속도
    let down = |q: &[f64; 6], sign: f64| {
        let twist = [0.0, 0.0, -0.03 * sign, 0.0, 0.0, 0.0];
        kinematics.joint_velocity(q, &kinematics.flange_twist(q, &twist), 1e-6)
    };
    let mut q = home;
    let mut slowed = false;
    let mut stopped = None;
    for step in 0..2000 {
        let qd = down(&q, 1.0);
        let watch = assess(&model, &q, &qd, accel, WINDOW_MM, step);
        if watch.approaching && watch.scale < 1.0 {
            slowed = true;
        }
        if watch.stop.is_some() {
            stopped = Some(watch);
            break;
        }
        for k in 0..6 {
            q[k] += qd[k] * watch.scale * DT;
        }
    }
    let stopped = stopped.expect("책상 앞에서 선다");
    assert!(slowed, "서기 전에 느려진다");
    let gap = model.nearest(&q, WINDOW_MM).distance;
    assert!(gap > model.margin(), "선 자리가 여유 밖이다: {gap} mm");
    assert!(
        stopped
            .stop
            .as_deref()
            .is_some_and(|why| why.contains("책상")),
        "{stopped:?}"
    );
    // 조그 칸의 가까운 짝: 움직이는 부품이 앞, 안전 평면은 그 이름, 느려지는 몫이 같이 간다
    let near = stopped
        .near
        .as_ref()
        .expect("책상 앞에서는 가까운 짝이 보인다");
    assert_eq!(near.other, "책상", "{near:?}");
    assert!(
        near.distance > model.margin() && near.distance < WINDOW_MM,
        "{near:?}"
    );
    assert_eq!(near.scale, stopped.scale);
    // 3D가 잇는 두 점: 부품 위의 점이 책상 면(z 0)에서 그 거리만큼 위에 있다
    let [on_part, on_desk] = near.points.expect("두 점");
    assert!(on_desk[2].abs() < 1e-3, "{near:?}");
    assert!((on_part[2] - near.distance).abs() < 0.05, "{near:?}");
    // 그 자리에서 위로는 세우지 않는다
    let up = assess(&model, &q, &down(&q, -1.0), accel, WINDOW_MM, 9999);
    assert!(up.stop.is_none(), "{up:?}");
    // 창은 도구 끝 빠르기에 비례한다: 30 mm/s에서 30 mm, 60 mm/s에서 60 mm, 멈춰 있으면 30 mm
    let window = |speed: f64| approach_window(kinematics, &home, &down(&home, speed / 0.03));
    assert!((window(0.03) - 30.0).abs() < 0.1, "{}", window(0.03));
    assert!((window(0.06) - 60.0).abs() < 0.1, "{}", window(0.06));
    assert_eq!(approach_window(kinematics, &home, &[0.0; 6]), WINDOW_MM);
}

/// 조그 순서를 시뮬레이션에서 끝까지 돌린 결과.
struct Played {
    status: Status,
    /// 조그 단계가 시작된 뒤 시각 [s]과 목표
    poses: Vec<(f64, [f64; 6])>,
    /// 순서가 기록에 남긴 줄
    events: Vec<String>,
    released: bool,
}

/// 조그 순서를 시뮬레이션에서 `player`의 입력으로 끝까지 돌린다.
fn play_on_simulation(player: &mut Player) -> Played {
    let (_server, address) = start_server();
    let settings = settings();
    let mut script = script(&settings);
    script.cap_holds(2.0);
    let mut joints: Vec<_> = script
        .joints
        .iter()
        .map(|name| settings.joint(name).unwrap())
        .collect();
    // 조그 순서는 그리퍼 서보도 켠다 (RT로 쥐고 편다): 실행 명령처럼
    assert!(script.uses_gripper());
    let gripper = settings.gripper.as_ref().unwrap();
    joints.push(&gripper.joint);
    let sim: Vec<SimServo> = joints
        .iter()
        .map(|joint| SimServo {
            id: joint.id,
            joint: joint.name.to_owned(),
            model: joint.model_number,
            direction: joint.calibration.map_or(1, |c| c.direction.number()),
            position_offset: joint.calibration.map_or(0, |c| c.position_offset),
            p_gain: joint.p_gain(),
        })
        .collect();
    // 서버는 서보를 흉내 내므로 관절 각 보정을 뺀 서보 각으로 시작한다 (실행 명령과 같다)
    let mut angles = script.start.as_ref().unwrap().angles.clone();
    if let Ok(q) = <[f64; 6]>::try_from(angles.as_slice()) {
        angles = settings.servo_angles(&q).unwrap().to_vec();
    }
    let start: Vec<(String, f64)> = script
        .joints
        .iter()
        .zip(angles)
        .map(|(name, angle)| ((*name).to_owned(), angle))
        .collect();
    let bus = SimBus::connect_at(
        &address,
        std::time::Duration::from_secs_f64(DT),
        &sim,
        &start,
    )
    .unwrap();
    let servos: Vec<Servo> = joints
        .iter()
        .map(|joint| {
            let mut servo = Servo::from_joint(joint).unwrap();
            servo.eeprom.clear();
            servo
        })
        .collect();
    let joints = Joints::open(bus, servos, Caps::for_loop(&settings.run_loop)).unwrap();
    let mut run = RunLoop::start(joints, settings.run_loop, Some(gripper)).unwrap();
    run.set_correction(settings.correction.clone(), settings.design())
        .unwrap();
    run.set_kinematics(settings.kinematics.clone()).unwrap();
    let home_speed = script.speed;
    let mut runner = Runner::new(script, &settings.run_loop, DT);
    let limits = MotionLimits::arm(&settings, true).unwrap();
    let acceleration = std::array::from_fn(|k| limits.acceleration[k]);
    runner.set_jog(JogKit {
        settings: settings.jog,
        kinematics: settings.kinematics.clone(),
        rest: *settings.pose("rest").unwrap(),
        rest_above: *settings.pose("rest_above").unwrap(),
        home: *settings.pose("home").unwrap(),
        seat_within: 5f64.to_radians(),
        home_speed,
        limits,
        guard: Guard::inline(model(&settings), acceleration),
    });
    let mut poses: Vec<(f64, [f64; 6])> = Vec::new();
    let mut events = Vec::new();
    let mut tick = 0_u32;
    let status = loop {
        let now = f64::from(tick) * DT;
        player.now = now;
        run.tick(DT);
        let status = runner.tick(&mut run, player, now);
        events.extend(runner.take_events());
        if let Some(start) = player.jog_started {
            poses.push((now - start, std::array::from_fn(|k| run.targets()[k])));
        }
        if status != Status::Running {
            break status;
        }
        tick += 1;
        assert!(tick < 20_000, "끝나지 않는다: {:?}", player.said);
    };
    Played {
        status,
        poses,
        events,
        released: runner.released(),
    }
}

/// 조그 한 판을 시뮬레이션에서 끝까지 돌린다.
#[test]
fn a_jog_session_runs_on_the_simulation() {
    let settings = settings();
    let model_for_check = model(&settings);
    let mut player = Player::new(plan);
    let Played {
        status,
        poses,
        events,
        released,
    } = play_on_simulation(&mut player);
    let said: Vec<&str> = player.said.iter().map(|(_, text)| text.as_str()).collect();
    assert_eq!(status, Status::Done, "{said:#?}");
    assert!(released, "토크를 끄고 끝난다");
    // 버튼과 떨림은 기록에만 남는다
    for part in [
        "LT 쥠",
        "스틱 밂",
        "스틱 놓음",
        "버튼 Y",
        "버튼 홈",
        "버튼 +",
        "떨림 톡",
        "떨림 짧게 3번",
    ] {
        assert!(
            events.iter().any(|text| text.contains(part)),
            "기록에 {part}가 없다: {events:#?}"
        );
    }
    assert!(!said.iter().any(|text| text.contains("버튼 Y")));
    // 관절 조그(이동 느림 5°/s)로 J1이 2초 동안 + 쪽으로 갔다 (가속과 감속이 저크 한계로 붙어 오가는 몫이 같아
    // 10°쯤, 지킴이의 계산 몫만큼 덜 갈 수 있다)
    let at = |t: f64| poses.iter().find(|(time, _)| *time >= t).unwrap().1;
    let turned = (at(3.0)[0] - at(0.5)[0]).to_degrees();
    assert!((9.0..=10.5).contains(&turned), "J1이 {turned}° 갔다");
    // 직교 조그로 책상 쪽으로 밀면 느려지며 톡톡 떨다가 세웠다
    let stopped = player
        .said("부딪힐 것 같아 조그를 세웠다")
        .unwrap_or_else(|| panic!("지킴이가 세운다: {said:#?}"));
    if std::env::var("JOG_DEBUG").is_ok() {
        let start = player.jog_started.unwrap();
        for (t, buzz) in &player.buzzes {
            eprintln!("buzz {:.2} {buzz:?}", t - start);
        }
        for (t, text) in &player.said {
            eprintln!("said {:.2} {text}", t - start);
        }
        for (t, q) in poses.iter().step_by(10) {
            if (3.5..15.0).contains(t) {
                let n = model_for_check.nearest(q, WINDOW_MM);
                let tcp = settings.kinematics.tool_pose(q).position;
                eprintln!(
                    "pose {t:.2} d {:.1} tcp z {:.1} | {}",
                    n.distance,
                    tcp[2] * 1e3,
                    n.contact
                        .map_or_else(String::new, |_| model_for_check.describe(&n))
                );
            }
        }
    }
    let ticked = player
        .buzzes
        .iter()
        .filter(|(t, buzz)| *buzz == Buzz::Tick && *t < stopped)
        .count();
    assert!(ticked >= 2, "느려지는 동안 톡톡 떨었다: {}번", ticked);
    assert!(
        player
            .buzzes
            .iter()
            .any(|(t, buzz)| *buzz == Buzz::End && (*t - stopped).abs() < 1e-9),
        "세울 때 길게 한 번 떤다"
    );
    // 조그하는 동안 모든 자세가 여유 밖이다
    let closest = poses
        .iter()
        .step_by(5)
        .map(|(_, q)| model_for_check.nearest(q, WINDOW_MM).distance)
        .fold(f32::INFINITY, f32::min);
    assert!(
        closest > model_for_check.margin(),
        "가장 가까운 것 {closest} mm"
    );
    // 홈 버튼으로 홈 자세에 닿았고, +로 끝내 남은 움직이기를 다시 봤다
    assert!(player.said("홈 자세에 닿았다").is_some(), "{said:#?}");
    assert!(
        player
            .said("남은 움직이기가 부딪힘 검사를 지난다")
            .is_some(),
        "{said:#?}"
    );
    // 직교 조그로 바꾸고 빠르기를 올릴 때 순번만큼 떨었다: 직교 1, 보통 2, 빠름 3
    let counts: Vec<u8> = player
        .buzzes
        .iter()
        .filter_map(|(_, buzz)| match buzz {
            Buzz::Count(n) => Some(*n),
            _ => None,
        })
        .collect();
    assert_eq!(&counts[..3], [1, 2, 3], "{counts:?}");
}

/// 정밀 조그와 그리퍼: −로 정밀(작게)로 바꿔 왼 스틱을 두 번 툭 밀고(J1 두 걸음, 밀고 있는 동안은 한 걸음),
/// 십자 키 위를 한 번(J4 한 걸음), 직교로 바꾸고 RB로 중간 걸음을 골라 오른 스틱 위를 툭(도구 끝 위로 한 걸음).
/// LT를 쥔 채 RT를 두 번 눌러 그리퍼를 움직이고, +로 끝낸다.
fn plan_steps(t: f64) -> PadState {
    match t {
        t if t < 0.4 => PadState::default(),
        t if t < 0.5 => press(button::MINUS, 0.0),
        t if t < 0.6 => PadState::default(),
        t if t < 0.7 => held(|_| {}),
        t if t < 1.5 => held(|pad| pad.left[0] = 1.0),
        t if t < 1.6 => held(|_| {}),
        t if t < 1.7 => held(|pad| pad.left[0] = 0.8),
        t if t < 2.5 => held(|_| {}),
        t if t < 2.6 => held(|pad| pad.dpad[1] = 1),
        t if t < 3.5 => held(|_| {}),
        t if t < 3.6 => PadState::default(),
        t if t < 3.7 => press(button::Y, 0.0),
        t if t < 3.8 => PadState::default(),
        t if t < 3.9 => press(button::RB, 0.0),
        t if t < 4.0 => PadState::default(),
        t if t < 4.1 => held(|_| {}),
        t if t < 4.2 => held(|pad| pad.right[1] = 1.0),
        t if t < 5.5 => held(|_| {}),
        // 그리퍼: LT를 쥔 채 RT 두 번 (쥐었다가 편다, 처음이 닫혀 있으면 폈다가 쥔다)
        t if t < 5.6 => held(|pad| pad.rt = 1.0),
        t if t < 9.0 => held(|_| {}),
        t if t < 9.1 => held(|pad| pad.rt = 1.0),
        t if t < 12.5 => held(|_| {}),
        t if t < 13.0 => PadState::default(),
        t if t < 13.1 => press(button::PLUS, 0.0),
        _ => PadState::default(),
    }
}

/// 정밀 조그: 툭 밀 때마다 정한 걸음만큼 가서 서고(목표는 걸음만큼 정확히), 걸음마다 톡 떤다. 직교 걸음은 도구 끝이
/// 그 쪽으로만 간다. RT는 그리퍼를 쥐고 편다 (시뮬레이션에는 쥘 것이 없어 빈손으로 닫힌다).
#[test]
fn a_step_jog_session_runs_on_the_simulation() {
    let settings = settings();
    let mut player = Player::new(plan_steps);
    let Played {
        status,
        poses,
        events,
        released,
    } = play_on_simulation(&mut player);
    let said: Vec<&str> = player.said.iter().map(|(_, text)| text.as_str()).collect();
    assert_eq!(status, Status::Done, "{said:#?}");
    assert!(released);
    let at = |t: f64| poses.iter().find(|(time, _)| *time >= t).unwrap().1;
    let [_, _, small] = settings.jog.steps[0];
    let [medium, _, _] = settings.jog.steps[1];
    // J1: 두 걸음 (밀고 있던 0.8초 동안은 한 걸음뿐)
    let j1 = |t: f64| at(t)[0] - at(0.6)[0];
    assert!((j1(1.5) - small).abs() < 1e-9, "{}°", j1(1.5).to_degrees());
    assert!(
        (j1(2.5) - 2.0 * small).abs() < 1e-9,
        "{}°",
        j1(2.5).to_degrees()
    );
    // J4: 십자 키 위 한 번
    let j4 = at(3.5)[3] - at(2.5)[3];
    assert!((j4 - small).abs() < 1e-9, "{}°", j4.to_degrees());
    // 직교 중간 걸음: 도구 끝이 위로 2 mm, 옆으로는 가지 않는다
    let tcp = |t: f64| settings.kinematics.tool_pose(&at(t)).position;
    let (before, after) = (tcp(4.0), tcp(5.5));
    let moved: Vec<f64> = (0..3).map(|k| (after[k] - before[k]) * 1e3).collect();
    assert!(
        moved[0].abs() < 1e-6 && moved[1].abs() < 1e-6 && (moved[2] - medium * 1e3).abs() < 1e-6,
        "{moved:?} mm"
    );
    // 걸음마다 톡: 넷
    let ticks = player
        .buzzes
        .iter()
        .filter(|(_, buzz)| *buzz == Buzz::Tick)
        .count();
    assert_eq!(ticks, 4, "{events:#?}");
    // −로 정밀 2번, Y로 직교 1번, RB로 중간 2번
    let counts: Vec<u8> = player
        .buzzes
        .iter()
        .filter_map(|(_, buzz)| match buzz {
            Buzz::Count(n) => Some(*n),
            _ => None,
        })
        .collect();
    assert_eq!(&counts[..3], [2, 1, 2], "{counts:?}");
    for part in [
        "걸음 J1 +0.1°",
        "걸음 J4 +0.1°",
        "걸음 끝점 z +2.0 mm",
        "그리퍼를 쥔다",
        "그리퍼를 편다",
        "그리퍼: 빈손으로 닫혔다",
        "그리퍼: 폈다",
    ] {
        assert!(
            events.iter().any(|text| text.contains(part)),
            "기록에 {part}가 없다: {events:#?}"
        );
    }
}

/// LT를 쥐고 J1을 밀다가 1초에 게임패드가 끊기고 2초에 다시 붙는다 (2026-11-29 동글이 혼자 끊겼다가 다시 잡혔다).
/// 다시 붙은 뒤에도 LT와 스틱을 그대로 쥐고 있다가, 스틱을 가운데로 돌렸다가 다시 민다.
fn plan_lost(t: f64) -> PadState {
    match t {
        t if t < 0.4 => PadState::default(),
        t if t < 0.5 => held(|_| {}),
        t if t < 3.0 => held(|pad| pad.left[0] = 1.0),
        t if t < 3.2 => held(|_| {}),
        t if t < 4.2 => held(|pad| pad.left[0] = 1.0),
        t if t < 4.5 => PadState::default(),
        t if t < 4.6 => press(button::PLUS, 0.0),
        _ => PadState::default(),
    }
}

/// 조그 중에 게임패드가 끊기면 팔은 서고 순서는 끝나지 않는다. 다시 붙으면 A를 눌러야 이어 가고, LT와 스틱을 쥔
/// 채였어도 스틱을 가운데로 돌린 뒤에야 움직인다.
#[test]
fn a_lost_gamepad_pauses_the_jog_until_it_is_back() {
    let mut player = Player::new(plan_lost);
    player.lost = Some((1.0, 2.0));
    let Played {
        status,
        poses,
        events,
        released,
    } = play_on_simulation(&mut player);
    let said: Vec<&str> = player.said.iter().map(|(_, text)| text.as_str()).collect();
    assert_eq!(status, Status::Done, "{said:#?}");
    assert!(released);
    for part in [
        "다시 붙기를 기다린다",
        "A를 누르면 조그를 이어 간다",
        "조그를 이어 간다 (LT를 다시 쥔다)",
    ] {
        assert!(said.iter().any(|text| text.contains(part)), "{said:#?}");
        assert!(events.iter().any(|text| text.contains(part)), "{events:#?}");
    }
    let at = |t: f64| poses.iter().find(|(time, _)| *time >= t).unwrap().1[0];
    // 끊기기 전에는 움직였다
    assert!((at(1.0) - at(0.5)).to_degrees() > 0.3);
    // 끊긴 뒤 감속해 서고(0.5초 안), 다시 붙어 이어 간 뒤에도 스틱을 가운데로 돌릴 때까지 서 있다
    let still = (at(3.1) - at(1.5)).to_degrees().abs();
    assert!(still < 0.01, "{still}°");
    // 스틱을 가운데로 돌렸다가 다시 밀면 움직인다
    assert!((at(4.4) - at(3.2)).to_degrees() > 1.0);
}
