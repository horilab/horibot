//! 같은 이동의 궤적을 박자마다 적는다: 실행 루프와 계획을 고치기 전후에 돌려 출력을 견주면, 같은 이동이 박자마다
//! 같은지 본다 (docs/decisions/0032-run-loop.md의 만드는 순서 6). 가짜 서보 여섯과 레포의 로봇 설정을 쓴다.
//!
//! - 서보 안 상한: 토크를 켤 때 서보마다 쓴 속도·가속 상한
//! - 관절 이동 계획: 무작위 목표 40개를 빠르기 100 %, 50 %, 25 %로
//! - 직선 이동 계획: 무작위 직선 30개
//! - 실행 루프: 관절 이동, 정지, 멈춤과 이어서, 빠르기 바꾸기, 관절 조그(소프트 한계 앞에서 서기 포함), 직교 조그,
//!   직선 이동, 앞당김 끄기. 박자마다 모드, 목표, 서보 목표, 앞당김, 읽은 서보 상태를 해시에 넣는다
//!
//! 해시는 f64의 비트를 그대로 넣는다 (FNV-1a). `DUMP_TICKS=1`이면 실행 루프의 박자마다 값도 적는다.
//!
//! ```text
//! cargo run --release -p horibot-controller --example trajectory_dump > before.txt
//! ```

use horibot_controller::installation::Installation;
use horibot_controller::joints::{Caps, Joints, Servo};
use horibot_controller::kinematics::Pose;
use horibot_controller::plan::{MotionLimits, Share, ToolLimits, move_joints, move_line};
use horibot_controller::runloop::{Mode, RunLoop, Trajectory};
use horibot_controller::settings::{Calibration, Direction, Settings};
use horibot_servo::feetech::Bus;
use horibot_servo::feetech::fake::{FakePort, FakeServo, open_fake_bus};
use horibot_servo::feetech::registers as reg;

const PERIOD: f64 = 0.01;
/// 굽힌 작업 자세 [rad]
const WORKING: [f64; 6] = [0.3, 0.4, 0.9, 0.6, 0.7, -0.5];
/// 관절의 소프트 한계 [rad]: 양쪽 160°
const LIMIT: f64 = 160.0 * std::f64::consts::PI / 180.0;

/// FNV-1a 64
#[derive(Clone, Copy)]
struct Hash(u64);

impl Hash {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    fn bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    fn f64(&mut self, value: f64) {
        self.bytes(&value.to_bits().to_le_bytes());
    }

    fn i64(&mut self, value: i64) {
        self.bytes(&value.to_le_bytes());
    }
}

struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.next()
    }
}

/// 여섯 관절의 관절 이동 한계 (로봇 설정)
fn limits(settings: &Settings) -> MotionLimits {
    MotionLimits::arm(settings, false).expect("로봇 설정에 관절 여섯이 있다")
}

/// 빠르기 몫을 곱한 한계
fn scaled(limits: &MotionLimits, speed: f64) -> MotionLimits {
    limits.scaled(Share::uniform(speed))
}

fn trajectory_hash(trajectory: &Trajectory) -> Hash {
    let mut hash = Hash::new();
    for (time, angles) in &trajectory.points {
        hash.f64(*time);
        angles.iter().for_each(|a| hash.f64(*a));
    }
    hash
}

/// 여섯 관절의 실행 루프 (가짜 서보, 값 적용을 한 것처럼 EEPROM을 구워 둔다). 관절은 로봇 설정의 것이고, 영점은
/// 서보 값 2048, 소프트 한계는 양쪽 160°다.
fn run_loop(settings: &Settings) -> RunLoop<Bus<FakePort>> {
    let servos: Vec<Servo> = settings
        .joints
        .iter()
        .map(|joint| {
            let mut joint = joint.clone();
            joint.lower = -LIMIT;
            joint.upper = LIMIT;
            joint.pin = 0.0;
            joint.calibration = Some(Calibration {
                pin: 0.0,
                zero_raw: 2048,
                direction: Direction::Same,
                position_offset: 0,
            });
            Servo::from_joint(&joint).expect("영점을 줬다")
        })
        .collect();
    let fakes = servos.iter().map(|servo| {
        let mut fake = FakeServo::with(servo.id, servo.model_number, 2048);
        for &(register, value) in &servo.eeprom {
            fake.set(register, value);
        }
        let burned = fake.flash.len();
        fake.flash.copy_from_slice(&fake.memory[..burned]);
        fake
    });
    let joints = Joints::open(
        open_fake_bus(fakes),
        servos,
        Caps::for_loop(&settings.run_loop),
    )
    .expect("가짜 서보가 열린다");
    let mut run = RunLoop::start(joints, settings.run_loop, None).expect("실행 루프가 선다");
    run.set_kinematics(settings.kinematics.clone())
        .expect("관절 여섯");
    run
}

/// 실행 루프의 박자를 돌며 해시에 넣는다.
struct Session {
    run: RunLoop<Bus<FakePort>>,
    hash: Hash,
    ticks: usize,
    verbose: bool,
}

impl Session {
    fn tick(&mut self) {
        let mode = format!("{:?}", self.run.tick(PERIOD));
        self.ticks += 1;
        let mut hash = self.hash;
        hash.bytes(mode.as_bytes());
        for v in self.run.targets() {
            hash.f64(*v);
        }
        for v in self.run.servo_targets() {
            hash.f64(*v);
        }
        for v in self.run.leads() {
            hash.f64(*v);
        }
        for (id, state) in self.run.states() {
            hash.i64(i64::from(*id));
            hash.i64(i64::from(state.goal_position));
            hash.i64(i64::from(state.position));
        }
        for raw in self.run.intended() {
            hash.i64(i64::from(raw.unwrap_or(i32::MIN)));
        }
        self.hash = hash;
        if self.verbose {
            println!(
                "  tick {} {mode} targets {:?} leads {:?} goals {:?}",
                self.ticks,
                self.run.targets(),
                self.run.leads(),
                self.run
                    .states()
                    .iter()
                    .map(|(_, s)| s.goal_position)
                    .collect::<Vec<_>>()
            );
        }
    }

    fn until_holding(&mut self) {
        for _ in 0..20_000 {
            self.tick();
            if self.run.mode() == &Mode::Holding {
                return;
            }
        }
        panic!("붙잡기로 돌아오지 않았다: {:?}", self.run.mode());
    }

    fn ticks(&mut self, count: usize) {
        for _ in 0..count {
            self.tick();
        }
    }

    fn phase(&mut self, name: &str, start_ticks: usize) {
        println!(
            "session {name}: ticks {} hash {:016x} mode {:?} targets {:?}",
            self.ticks - start_ticks,
            self.hash.0,
            self.run.mode(),
            self.run.targets()
        );
    }

    fn move_to(&mut self, goal: &[f64; 6], limits: &MotionLimits) {
        let trajectory = move_joints(self.run.targets(), goal, limits, PERIOD).expect("관절 이동");
        self.run.submit(trajectory).expect("궤적을 받는다");
    }
}

fn main() {
    let installation = Installation::parse(include_str!("../../../data/installation.toml"))
        .expect("레포의 설치 설정을 읽는다");
    let settings = Settings::parse(include_str!("../../../data/robot.toml"))
        .expect("레포의 로봇 설정을 읽는다")
        .install(&installation);
    let kinematics = &settings.kinematics;
    let motion = limits(&settings);
    let tool = ToolLimits::from_settings(&settings.run_loop);
    let mut total = Hash::new();

    // 서보 안 상한
    let mut run = run_loop(&settings);
    for joint in &settings.joints {
        let values = run
            .read_servo(joint.id, &[reg::GOAL_SPEED, reg::ACCELERATION])
            .expect("읽는다");
        println!("caps {} {:?}", joint.name, values);
        for (_, value) in values {
            total.i64(i64::from(value));
        }
    }
    drop(run);

    // 관절 이동 계획
    let mut rng = Lcg(7);
    for k in 0..40 {
        let goal: [f64; 6] = std::array::from_fn(|i| WORKING[i] + rng.range(-1.0, 1.0));
        for speed in [1.0, 0.5, 0.25] {
            let trajectory =
                move_joints(&WORKING, &goal, &scaled(&motion, speed), PERIOD).expect("관절 이동");
            let hash = trajectory_hash(&trajectory);
            total.i64(hash.0 as i64);
            println!(
                "joint {k} speed {speed}: points {} end {:?} hash {:016x}",
                trajectory.points.len(),
                trajectory.points.last().map(|(t, _)| *t),
                hash.0
            );
        }
    }

    // 직선 이동 계획
    let mut rng = Lcg(11);
    let soft = [(-LIMIT, LIMIT); 6];
    let mut lines = 0;
    let mut tries = 0;
    while lines < 30 && tries < 1000 {
        tries += 1;
        let start: [f64; 6] = std::array::from_fn(|i| WORKING[i] + rng.range(-0.3, 0.3));
        let from = kinematics.forward(&start);
        let direction = [
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
        ];
        let size = direction.iter().map(|v| v * v).sum::<f64>().sqrt();
        let length = rng.range(0.03, 0.15);
        let mut turned = start;
        turned[3] += rng.range(-0.3, 0.3);
        turned[4] += rng.range(-0.2, 0.2);
        turned[5] += rng.range(-0.3, 0.3);
        let target = Pose {
            rotation: kinematics.forward(&turned).rotation,
            position: std::array::from_fn(|i| from.position[i] + direction[i] / size * length),
        };
        match move_line(kinematics, &target, &start, &soft, &motion, &tool, PERIOD) {
            Ok(trajectory) => {
                let hash = trajectory_hash(&trajectory);
                total.i64(hash.0 as i64);
                println!(
                    "line {lines}: points {} end {:?} hash {:016x}",
                    trajectory.points.len(),
                    trajectory.points.last().map(|(t, _)| *t),
                    hash.0
                );
                lines += 1;
            }
            Err(error) => println!("line refused: {error}"),
        }
    }

    // 실행 루프
    let verbose = std::env::var("DUMP_TICKS").is_ok_and(|v| v == "1");
    let mut session = Session {
        run: run_loop(&settings),
        hash: Hash::new(),
        ticks: 0,
        verbose,
    };
    let goal_a = [0.9, 0.1, 1.3, -0.4, 1.2, 0.6];
    let goal_b = [-0.4, 0.7, 0.5, 1.1, 0.2, -1.2];
    let goal_c = [0.5, 0.3, 1.1, 0.2, 0.9, 0.4];

    let at = session.ticks;
    session.move_to(&WORKING, &motion);
    session.until_holding();
    session.phase("to_working", at);

    let at = session.ticks;
    session.move_to(&goal_a, &motion);
    session.ticks(80);
    session.run.stop();
    session.until_holding();
    session.phase("stop", at);

    let at = session.ticks;
    session.move_to(&goal_b, &scaled(&motion, 0.5));
    session.ticks(60);
    session.run.pause().expect("멈춘다");
    session.ticks(100);
    session.run.continue_motion().expect("이어 간다");
    session.until_holding();
    session.phase("pause", at);

    let at = session.ticks;
    session.move_to(&goal_c, &motion);
    session.ticks(50);
    session.run.set_speed(0.3).expect("빠르기");
    session.ticks(100);
    session.run.set_speed(1.0).expect("빠르기");
    session.until_holding();
    session.phase("speed", at);

    let at = session.ticks;
    for n in 0..300 {
        let way = if (n / 100) % 2 == 0 { 0.3 } else { -0.3 };
        session
            .run
            .jog(&[way, -way, way, -way, way, -way])
            .expect("관절 조그");
        session.tick();
    }
    session.until_holding();
    session.phase("jog", at);

    let at = session.ticks;
    for _ in 0..700 {
        session
            .run
            .jog(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .expect("관절 조그");
        session.tick();
    }
    session.run.jog(&[0.0; 6]).expect("조그 뗌");
    session.until_holding();
    session.phase("jog_limit", at);

    let at = session.ticks;
    session.move_to(&WORKING, &motion);
    session.until_holding();
    for n in 0..300 {
        let way = if (n / 100) % 2 == 0 { 0.02 } else { -0.02 };
        session
            .run
            .jog_cartesian(&[way, 0.0, way, 0.0, 0.05, 0.0])
            .expect("직교 조그");
        session.tick();
    }
    session.until_holding();
    session.phase("cartesian", at);

    let at = session.ticks;
    session.move_to(&WORKING, &motion);
    session.until_holding();
    let current: [f64; 6] = session.run.targets().try_into().expect("관절 여섯");
    let from = kinematics.forward(&current);
    let target = Pose {
        rotation: from.rotation,
        position: [
            from.position[0] + 0.03,
            from.position[1] - 0.02,
            from.position[2] + 0.02,
        ],
    };
    let line =
        move_line(kinematics, &target, &current, &soft, &motion, &tool, PERIOD).expect("직선 이동");
    session.run.submit(line).expect("궤적을 받는다");
    session.until_holding();
    session.phase("line", at);

    let at = session.ticks;
    session.run.set_lead(0.0);
    session.move_to(&goal_a, &motion);
    session.until_holding();
    session.run.set_lead(0.1);
    session.move_to(&WORKING, &scaled(&motion, 0.25));
    session.until_holding();
    session.phase("lead", at);

    total.i64(session.hash.0 as i64);
    println!("total {:016x}", total.0);
}
