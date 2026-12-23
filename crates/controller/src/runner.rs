//! 실행 명령의 시험 순서 (docs/decisions/0034): 첫 동력 시험처럼 사람이 지켜보는 짧은 시험을 실제 실행 루프로
//! 돌린다. 순서는 TOML 파일 하나다:
//!
//! ```toml
//! name = "어깨 버티기"
//! joints = ["j1", "j2"]     # 켤 관절 (로봇 설정에 영점이 있어야 한다)
//! speed_percent = 50        # 관절마다 속도·가속·저크 한계에 곱한다 (기본 100, 0032의 관절마다 이동 한계)
//! start = "rest"            # 시작 자세: 로봇 설정의 이름 붙은 자세나 { j1 = -55.0, j2 = 52.0 }처럼 모든 관절의 각 [°]
//! start_tolerance_deg = 12  # 토크를 켠 자리가 시작 자세에서 이만큼 넘게 다르면 움직이지 않는다 (기본 5)
//! cooling = true            # 쉬는 자세로 가는 순서: 서보가 뜨거워도 돈다 (아래 설명)
//!
//! [[steps]]
//! pause = "위팔 끝에 추를 걸었으면"   # Enter를 기다리며 버틴다
//! [[steps]]
//! move = { j2 = 90.0 }      # 관절 각 [°]. 적지 않은 관절은 그 자리. "home"처럼 이름 붙은 자세도 된다
//! speed_percent = 25        # 이 움직이기만의 빠르기 (move 단계에만. 적지 않으면 순서의 speed_percent)
//! [[steps]]
//! grip = 0.0                # 그리퍼를 이 열림 폭 [mm]으로. 가다 막혀 서면 잡은 것이다 (그리퍼를 같이 켠다)
//! [[steps]]
//! hold_s = 600              # 버틴다. 온도가 알림 기준에 닿으면 일찍 끝낸다
//! [[steps]]
//! cool_c = 40               # 가장 뜨거운 서보가 이 온도 [°C] 아래로 식을 때까지 버틴다: 아래 설명
//! [[steps]]
//! trial = ["j1:p_gain=16", "sag_gain_per_s=2"]  # 시험 값을 바꾼다 (실행 명령의 --trial과 같은 꼴, 0042): 앞의
//!                           # trial 단계에서 쓴 값은 먼저 되돌린다. 빈 목록은 처음 값으로. 순서가 끝나면 되돌린다
//! [[steps]]
//! move = { j2 = 0.0 }
//! hot_return = true         # 뜨거울 때 돌아갈 곳 (move 단계 하나에만): 아래 설명
//! [[steps]]
//! jog = true                # 사람이 게임패드로 조그한다 (여섯 관절을 다 켠다. +를 누르면 다음 단계로, 0043)
//! [[steps]]
//! pause = "팔을 받쳤으면 (다음에 토크를 끈다)"
//! [[steps]]
//! release = true            # 모든 관절과 그리퍼의 토크를 끈다 (마지막 단계만)
//! ```
//!
//! 조그 단계(0043): 게임패드의 지금 상태를 박자마다 조그 명령으로 바꿔 넣는다 ([`crate::jog`]). 실행 명령은 움직이기
//! 전에 부딪힘 검사를 조그 단계까지만 하고, 사람이 +를 누르면 남은 움직이기를 지금 자세에서 다시 본다. 막히면 조그에
//! 남아 길게 두 번 떨고 까닭을 알린다. 조그 단계에는 게임패드와 부딪힘 검사가 있어야 한다 ([`Runner::set_jog`]).
//!
//! 움직이거나 버티는 동안 Enter를 누르면 감속해 서고 순서를 끝낸다. 고장이 나면 순서를 끝낸다 (서보는 마지막
//! 목표를 잡고 있다). 움직이기는 목표에 닿아야 끝난다: 서보가 뜨거워 쉬느라 목표 전에 서면 순서를 끝낸다.
//! 목표는 읽을 때 실행 루프와 같은 검사로 거른다 (소프트 한계와 같은 각은 받는다).
//!
//! 움직이기는 관절 공간의 곧은 길이다([`move_joints`]). 궤적은 [`Planner`]가 계산한다: 실행 명령에서는 따로 된
//! 계산 스레드가 계산하고, 실행 루프는 결과가 올 때까지(한두 박자) 버틴다. 시작 자세를 적으면 토크를 켠 자리가 그
//! 자세인지 먼저 본다: 순서가 지나는 길은 그 자세에서 시작한 길이라, 다른 자리에서 시작하면 미리 따져 본 길과
//! 달라진다 (0034).
//!
//! 순서는 실행 루프가 온도와 전압을 판단할 수 있을 때(판단 창이 찬 뒤, 토크를 켜고 약 1초) 시작한다
//! ([`RunLoop::settled`]). 그동안 팔은 토크를 켠 자리에서 버틴다.
//!
//! 실행 명령은 움직이기 전에 순서의 모든 움직이기를 부딪힘 검사로 거른다 ([`Script::check_collisions`], 0041):
//! 지금 팔의 자세(읽은 관절 각)에서 시작해 단계마다 곧은 길을 검사하고, 막히면 어느 단계 어느 짝인지 알리고 시작하지
//! 않는다. 쉬는 자세는 쉬는 자세 위(rest_above)를 거쳐 떠나고 앉는다 (곧게 가면 아래팔이 선반을 긁는다).
//!
//! 뜨거울 때 돌아갈 곳(`hot_return`, 0034): 그 단계 앞에서 서보 온도가 알림 기준에 닿으면, 하던 움직이기는 끝까지
//! 가고(버티기는 바로 끝낸다) 남은 단계를 건너뛰어 그 단계로 간다. 그다음은 순서대로다 (예: 짐을 사람이 받아 빼고
//! 쉬는 자세로). 첫 움직이기를 마친 뒤에만 돌아가고(시작 자세에서 곧게 가는 길은 쉬는 자세 위를 거치지 않는다),
//! 그 뒤 그 앞의 단계 어디서든 그 자리로 곧게 가는 길도 움직이기 전에 부딪힘 검사로 거른다. 이 표시가 있는 순서는
//! 서보가 이미 알림 기준에 닿아 있으면 시작하지 않는다. 적지 않으면 버티기만 일찍 끝내고 다음 단계로 간다 (쉬는
//! 자세로 가는 순서처럼 뜨거워도 돌아야 하는 순서). 실행 루프는 쉬는 기준에서 따로 선다 (마지막 보호).
//!
//! 식히기(`cool_c`): 긴 재기 판은 묶음 사이에 쉬는 자세로 가서 서보를 식힌다 (2026-11-29 43분 판에서 J3이 36°C에서
//! 48°C까지 올라 알림 기준을 넘었다, 0042). 가장 뜨거운 서보(실행 루프가 판단에 쓰는 가운데 값)가 그 온도 아래면 바로
//! 넘어가고, 아니면 기다린다. 팔이 쉬는 자세에 앉아 있으면(여섯 관절이 모두 앉는 폭 안, [`Runner::set_rest`]) 토크를
//! 끄고 식힌다: 켜 둔 채 쉬면 반쯤 늦게 식는다 (2026-12-04, 0032의 온도). 다 식으면 일어날 때와 같은 점검으로 다시
//! 켜고, 끈 동안 늘어진 만큼 끄기 전 자리로 돌아간다 (다음 단계의 길은 그 자리에서 봤다). 앉아 있지 않으면 토크를 켠
//! 채 버틴다. 더 식지 않으면 그 온도에서 이어 간다: 켜 둔 채는 [`COOL_PLATEAU_S`](버티는 서보는 정한 온도보다 높은
//! 데서 더 식지 않을 수 있다), 끈 채는 [`COOL_OFF_PLATEAU_S`]. 식히기 단계에서는 뜨거울 때 돌아갈 곳으로 건너뛰지 않는다.
//!
//! 쉬는 자세로 가는 순서(`cooling = true`): 실행 루프는 서보가 쉬는 기준에 닿으면 서서 쉬고 새 움직이기를 받지
//! 않는다. 그러나 짐이 큰 자세에서 서서 버티면 식지 않고 더 오른다 (2026-12-04). 이 표시가 있는 순서는 그럴 때도
//! 움직이기를 보내고, 가는 동안 뜨거워져도 세우지 않는다. 여섯 관절을 켜고, 움직이기·멈춤·토크 끄기만 있고, 마지막
//! 움직이기가 쉬는 자세인 순서에만 적는다.

use std::collections::BTreeMap;

use horibot_servo::feetech::ServoBus;
use serde::Deserialize;

use crate::check::Console;
use crate::collision::Model;
use crate::gamepad::Buzz;
use crate::jog::{JogKit, JogOutcome, JogSession, JogStatus};
use crate::joints::Servo;
#[cfg(doc)]
use crate::plan::move_joints;
use crate::plan::{MotionLimits, Planner, Share};
use crate::runloop::{Grip, Mode, RunLoop};
use crate::settings::{JOINT_NAMES, Joint, Lead, LoopSettings, Settings};
use crate::trial::{Applied, Trials};

/// 시작 자세에서 받는 차이의 기본값 [°]
const START_TOLERANCE_DEG: f64 = 5.0;
/// 그리퍼가 이 시간 안에 서지 않으면 순서를 끝낸다 [s] (다 벌린 폭 60 mm를 20 mm/s로 3초)
const GRIP_TIMEOUT: f64 = 10.0;
/// 식히기 단계에서 가장 뜨거운 서보가 이 시간 [s] 동안 더 식지 않으면 그 온도에서 이어 간다
const COOL_PLATEAU_S: f64 = 120.0;
/// 식히는 동안 온도를 알리는 간격 [s]
const COOL_REPORT_S: f64 = 30.0;
/// 토크를 끄고 식힐 때 이 시간 [s] 동안 더 식지 않으면 이어 간다. 끄면 방 온도까지 시간 상수 40 ~ 55분으로
/// 식는다(2026-12-04 기록): 1°C 내리는 데 10분이 넘으면 방 온도에서 5°C 안쪽이라 더 기다려도 얻는 것이 적다
const COOL_OFF_PLATEAU_S: f64 = 600.0;
/// 토크를 다시 켠 자리가 끄기 전 목표에서 이만큼 [°] 넘게 다르면 그 자리로 돌아간다 (서보 값 한 칸 0.088°)
const RETURN_MIN_DEG: f64 = 0.1;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct ScriptFile {
    name: String,
    joints: Vec<String>,
    speed_percent: Option<f64>,
    start: Option<PoseFile>,
    start_tolerance_deg: Option<f64>,
    /// 각을 적은 움직이기가 모두 서보 각이다 (단계마다 `servo = true`와 같다): 관절 각 보정을 넣기 전에 실물에서
    /// 맞춘 순서가 서보를 전과 같은 각으로 보낸다 (0049의 5)
    servo: Option<bool>,
    /// 쉬는 자세로 가는 순서다: 서보가 뜨거워도 돈다 (아래 설명)
    cooling: Option<bool>,
    #[serde(default)]
    steps: Vec<StepFile>,
}

/// 자세: 로봇 설정의 이름 붙은 자세, 또는 관절마다의 각 [°].
#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum PoseFile {
    Name(String),
    Angles(BTreeMap<String, f64>),
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct StepFile {
    pause: Option<String>,
    #[serde(rename = "move")]
    move_to: Option<PoseFile>,
    speed_percent: Option<f64>,
    hold_s: Option<f64>,
    cool_c: Option<f64>,
    grip: Option<f64>,
    release: Option<bool>,
    hot_return: Option<bool>,
    trial: Option<Vec<String>>,
    jog: Option<bool>,
    /// 이 움직이기의 각은 서보 각이다 (실물에서 가르친 자세, 0049의 5): 관절 각 보정으로 실제 관절 각으로 바꾼다.
    /// 여섯 관절을 다 적는다
    servo: Option<bool>,
}

/// 단계 하나.
#[derive(Debug, Clone, PartialEq)]
pub enum Step {
    /// 안내를 보이고 Enter를 기다린다 (그동안 버틴다)
    Pause(String),
    /// 관절 이동: (순서의 관절 번호, 목표 [rad])와 관절마다 이동 한계에 곱하는 몫 (0~1. 단계에 적지 않으면 순서의
    /// 빠르기)
    Move {
        targets: Vec<(usize, f64)>,
        speed: f64,
    },
    /// 버틴다 [s]
    Hold(f64),
    /// 가장 뜨거운 서보가 이 온도 [°C] 아래로 식을 때까지 기다린다 (쉬는 자세에 앉아 있으면 토크를 끄고. 더 식지
    /// 않으면 이어 간다)
    Cool(f64),
    /// 그리퍼를 열림 폭 [mm]으로 움직이고 설 때까지 기다린다
    Grip(f64),
    /// 모든 관절의 토크를 끈다
    Release,
    /// 시험 값을 바꾼다 (0042: 한 판에 설정 여럿을 잰다). 앞의 trial 단계에서 쓴 값은 먼저 되돌리고 이 값을 쓴다:
    /// 값마다 그 단계 앞의 값(실행 명령의 `--trial`을 줬으면 그 값)에서 바꾼 것이다. 빈 목록은 그 값으로 되돌린다.
    /// 순서가 끝나면 되돌린다
    Trial(Trials),
    /// 사람이 게임패드로 조그한다. +를 누르면 남은 움직이기를 지금 자세에서 부딪힘 검사로 다시 보고 넘어간다 (0043)
    Jog,
}

/// 시작 자세: 토크를 켠 자리가 이 자세에서 받는 차이 안이어야 움직인다.
#[derive(Debug, Clone, PartialEq)]
pub struct Start {
    /// 관절마다 (순서의 관절 순서) 각 [rad]
    pub angles: Vec<f64>,
    /// 받는 차이 [rad]
    pub tolerance: f64,
}

/// 읽고 검사한 시험 순서.
#[derive(Debug, Clone, PartialEq)]
pub struct Script {
    pub name: String,
    /// 켤 관절 (관절 번호 순, 실행 루프의 관절 순서와 같다)
    pub joints: Vec<&'static str>,
    /// 그 관절들의 이동 한계 (관절마다, 0032의 관절마다 이동 한계)
    pub motion: MotionLimits,
    /// 관절마다 이동 한계에 곱하는 몫 (0~1): 빠르기를 적지 않은 움직이기의 빠르기
    pub speed: f64,
    pub start: Option<Start>,
    pub steps: Vec<Step>,
    /// 뜨거울 때 돌아갈 단계 (움직이기 단계의 번호, 0부터)
    pub hot_return: Option<usize>,
    /// 쉬는 자세로 가는 순서 (`cooling = true`): 움직이기를 서보가 뜨거워도 보내고, 가는 동안 뜨거워도 세우지 않는다
    pub cooling: bool,
    /// 그리퍼 서보를 같이 켠다: 그리퍼 단계가 있거나, 조그 단계가 있고 로봇 설정에 닫은 자리를 잰 그리퍼가 있다
    /// (조그는 RT로 쥐고 편다, 0043)
    gripper: bool,
}

/// 자세를 순서의 관절마다 (관절 번호, 각 [rad])로 푼다. 이름 붙은 자세는 순서의 모든 관절을 정한다. 소프트
/// 한계 밖이면 문제로 모은다.
fn resolve(
    pose: &PoseFile,
    joints: &[&Joint],
    settings: &Settings,
    at: &str,
    problems: &mut Vec<String>,
) -> Vec<(usize, f64)> {
    let named: Vec<(&str, f64)> = match pose {
        PoseFile::Name(name) => match settings.pose(name) {
            None => {
                problems.push(format!("{at}: 로봇 설정에 없는 자세다: {name}"));
                return Vec::new();
            }
            Some(angles) => joints
                .iter()
                .filter_map(|joint| {
                    let index = JOINT_NAMES.iter().position(|known| *known == joint.name)?;
                    Some((joint.name, angles[index].to_degrees()))
                })
                .collect(),
        },
        PoseFile::Angles(map) => {
            if map.is_empty() {
                problems.push(format!("{at}: 관절이 없다"));
            }
            map.iter()
                .map(|(name, &degrees)| (name.as_str(), degrees))
                .collect()
        }
    };
    let mut found = Vec::new();
    for (name, degrees) in named {
        match joints.iter().position(|joint| joint.name == name) {
            None => problems.push(format!("{at}: {name}은 joints에 없다")),
            Some(index) => {
                let joint = joints[index];
                let angle = degrees.to_radians();
                let reaches = Servo::from_joint(joint).is_ok_and(|servo| servo.reaches(angle));
                if reaches {
                    found.push((index, angle));
                } else {
                    problems.push(format!(
                        "{at}: {name} {degrees}°는 소프트 한계({:.1}°~{:.1}°) 밖이다",
                        joint.lower.to_degrees(),
                        joint.upper.to_degrees()
                    ));
                }
            }
        }
    }
    found
}

/// 막힌 길을 사람이 읽을 글로: 어느 길의 몇 % 자리, 그 자세, 가까운 짝.
fn blocked_text(model: &Model, what: &str, blocked: &crate::collision::Blocked) -> String {
    let angles: Vec<String> = JOINT_NAMES
        .iter()
        .zip(blocked.q)
        .map(|(name, a)| format!("{name} {:.1}°", a.to_degrees()))
        .collect();
    format!(
        "부딪힘 검사: {what}에서 막힌다. 길의 {:.0}% 자리({})에서 {} (여유 {} mm)",
        blocked.fraction * 100.0,
        angles.join(", "),
        model.describe(&blocked.nearest),
        model.margin()
    )
}

impl Script {
    /// 실행 루프에 그리퍼 서보를 같이 켠다: 그리퍼 단계가 있거나, 조그 단계가 있고 로봇 설정에 닫은 자리를 잰 그리퍼가
    /// 있다 (조그는 RT로 쥐고 편다, 0043). 참이면 로봇 설정에 그리퍼가 있다. 그리퍼를 쓰지 않는 순서의 토크 끄기는
    /// 실행 루프 밖의 그리퍼에도 끄라고 보낸다 ([`Script::releases`], `RunLoop::release_also`).
    pub fn uses_gripper(&self) -> bool {
        self.gripper
    }

    /// 서보 값을 바꿔 보는 단계가 있다: 실행 루프는 균형 자세의 게인을 꺼 둔다 (`RunLoop::set_balance`).
    pub fn tries_values(&self) -> bool {
        self.steps.iter().any(|step| matches!(step, Step::Trial(_)))
    }

    /// 마지막 단계가 토크 끄기다.
    pub fn releases(&self) -> bool {
        self.steps.last() == Some(&Step::Release)
    }

    /// 시험 순서를 읽고 로봇 설정과 맞춰 본다. 관절은 영점이 있어야 하고, 목표는 소프트 한계 안이어야 하고(실행
    /// 루프와 같은 검사: [`Servo::reaches`]), 토크 끄기는 마지막 단계여야 한다. 잘못된 곳은 모두 모아 알린다.
    pub fn parse(text: &str, settings: &Settings) -> Result<Self, String> {
        let file: ScriptFile =
            toml::from_str(text).map_err(|e| format!("시험 순서를 읽지 못했다: {e}"))?;
        let mut problems = Vec::new();
        let mut joints: Vec<&crate::settings::Joint> = Vec::new();
        for name in &file.joints {
            match settings.joint(name) {
                None => problems.push(format!("로봇 설정에 없는 관절이다: {name}")),
                Some(joint) if joint.calibration.is_none() => problems.push(format!(
                    "{name}: 영점을 재지 않아 움직이지 않는다 (zero로 잰다)"
                )),
                Some(joint) if joints.iter().any(|known| known.name == joint.name) => {
                    problems.push(format!("관절을 두 번 적었다: {name}"))
                }
                Some(joint) => joints.push(joint),
            }
        }
        if file.joints.is_empty() {
            problems.push("joints에 켤 관절이 없다".to_owned());
        }
        joints.sort_by_key(|joint| joint.id);
        let speed = file.speed_percent.unwrap_or(100.0);
        if !(speed.is_finite() && speed > 0.0 && speed <= 100.0) {
            problems.push(format!("speed_percent는 0보다 크고 100 이하다: {speed}"));
        }
        let tolerance = file.start_tolerance_deg.unwrap_or(START_TOLERANCE_DEG);
        if file.start_tolerance_deg.is_some() && file.start.is_none() {
            problems.push("start_tolerance_deg는 start가 있을 때만 적는다".to_owned());
        }
        if !(tolerance.is_finite() && tolerance > 0.0 && tolerance <= 30.0) {
            problems.push(format!(
                "start_tolerance_deg는 0보다 크고 30 이하다: {tolerance}"
            ));
        }
        let start = file.start.as_ref().map(|pose| {
            let found = resolve(pose, &joints, settings, "start", &mut problems);
            let mut angles = vec![f64::NAN; joints.len()];
            for (index, angle) in found {
                angles[index] = angle;
            }
            if let Some(missing) = angles.iter().position(|angle| angle.is_nan())
                && !joints.is_empty()
            {
                problems.push(format!(
                    "start: 켜는 관절의 각을 모두 적는다 ({}이 없다)",
                    joints[missing].name
                ));
            }
            Start {
                angles,
                tolerance: tolerance.to_radians(),
            }
        });
        let mut steps = Vec::new();
        let mut hot_return = None;
        // 마지막 움직이기의 자세 (쉬는 자세로 가는 순서는 쉬는 자세로 끝난다)
        let mut last_move = None;
        let last = file.steps.len().saturating_sub(1);
        let names: Vec<&'static str> = joints.iter().map(|joint| joint.name).collect();
        for (n, step) in file.steps.iter().enumerate() {
            let at = format!("{}번째 단계", n + 1);
            let kinds = usize::from(step.pause.is_some())
                + usize::from(step.move_to.is_some())
                + usize::from(step.hold_s.is_some())
                + usize::from(step.cool_c.is_some())
                + usize::from(step.grip.is_some())
                + usize::from(step.release.is_some())
                + usize::from(step.trial.is_some())
                + usize::from(step.jog.is_some());
            if kinds != 1 {
                problems.push(format!(
                    "{at}: pause, move, hold_s, cool_c, grip, release, trial, jog 가운데 하나만 적는다"
                ));
                continue;
            }
            if let Some(flag) = step.jog {
                if !flag {
                    problems.push(format!("{at}: jog는 true만 적는다"));
                } else if joints.len() != JOINT_NAMES.len() {
                    problems.push(format!(
                        "{at}: 조그는 팔 관절 여섯을 다 켠다 (joints에 j1 ~ j6)"
                    ));
                }
                steps.push(Step::Jog);
                continue;
            }
            if let Some(args) = &step.trial {
                match Trials::parse(args, &names, settings) {
                    // 순서는 처음에 한계를 정해 계획한다 (trial.rs의 설명)
                    Ok(trials) if trials.changes_motion() => problems.push(format!(
                        "{at}: 이동 한계와 앞당김은 실행 명령의 --trial로만 준다 (순서는 처음에 한계를 정해 계획한다)"
                    )),
                    Ok(trials) => steps.push(Step::Trial(trials)),
                    Err(e) => problems.push(format!("{at}: {e}")),
                }
                continue;
            }
            if let Some(flag) = step.hot_return {
                if step.move_to.is_none() {
                    problems.push(format!("{at}: hot_return은 move 단계에만 적는다"));
                } else if !flag {
                    problems.push(format!("{at}: hot_return은 true만 적는다"));
                } else if hot_return.replace(n).is_some() {
                    problems.push(format!("{at}: hot_return은 한 단계에만 적는다"));
                }
            }
            if let Some(flag) = step.servo {
                if step.move_to.is_none() {
                    problems.push(format!("{at}: servo는 move 단계에만 적는다"));
                } else if !flag {
                    problems.push(format!("{at}: servo는 true만 적는다"));
                }
            }
            if let Some(percent) = step.speed_percent {
                if step.move_to.is_none() {
                    problems.push(format!("{at}: speed_percent는 move 단계에만 적는다"));
                } else if !(percent.is_finite() && percent > 0.0 && percent <= 100.0) {
                    problems.push(format!(
                        "{at}: speed_percent는 0보다 크고 100 이하다: {percent}"
                    ));
                }
            }
            if let Some(text) = &step.pause {
                steps.push(Step::Pause(text.clone()));
            } else if let Some(pose) = &step.move_to {
                last_move = Some(pose);
                let mut targets = resolve(pose, &joints, settings, &at, &mut problems);
                let servo_angles = step.servo == Some(true)
                    || (file.servo == Some(true) && matches!(pose, PoseFile::Angles(_)));
                if servo_angles {
                    // 서보 각 → 실제 관절 각: 버팀 토크에 여섯 관절이 다 있어야 한다
                    let mut q = [f64::NAN; 6];
                    for &(index, angle) in &targets {
                        if let Some(k) = JOINT_NAMES.iter().position(|n| *n == joints[index].name) {
                            q[k] = angle;
                        }
                    }
                    if q.iter().any(|v| v.is_nan()) || joints.len() != JOINT_NAMES.len() {
                        problems.push(format!(
                            "{at}: servo = true는 여섯 관절을 다 적는 움직이기에만 쓴다"
                        ));
                    } else {
                        let actual = settings.correction.actual(&settings.design(), &q, None);
                        for (index, angle) in &mut targets {
                            if let Some(k) =
                                JOINT_NAMES.iter().position(|n| *n == joints[*index].name)
                            {
                                *angle = actual[k];
                            }
                        }
                    }
                }
                let percent = step.speed_percent.unwrap_or(speed);
                steps.push(Step::Move {
                    targets,
                    speed: percent / 100.0,
                });
            } else if let Some(seconds) = step.hold_s {
                if !(seconds.is_finite() && seconds > 0.0) {
                    problems.push(format!("{at}: hold_s는 0보다 크다: {seconds}"));
                }
                steps.push(Step::Hold(seconds));
            } else if let Some(limit) = step.cool_c {
                let warn = settings.run_loop.temperature_warn;
                if !(limit.is_finite() && limit > 0.0 && limit < warn) {
                    problems.push(format!(
                        "{at}: cool_c는 0보다 크고 알림 기준 {warn}°C보다 낮다: {limit}"
                    ));
                }
                steps.push(Step::Cool(limit));
            } else if let Some(width) = step.grip {
                match &settings.gripper {
                    None => problems.push(format!("{at}: 로봇 설정에 그리퍼가 없다")),
                    Some(gripper) if gripper.joint.calibration.is_none() => problems.push(format!(
                        "{at}: 그리퍼의 닫은 자리를 재지 않아 움직이지 않는다 (zero로 잰다)"
                    )),
                    Some(gripper)
                        if !(width.is_finite() && (0.0..=gripper.max_width).contains(&width)) =>
                    {
                        problems.push(format!(
                            "{at}: grip은 열림 폭 0~{} mm다: {width}",
                            gripper.max_width
                        ))
                    }
                    Some(_) => {}
                }
                steps.push(Step::Grip(width));
            } else if step.release == Some(true) {
                if n != last {
                    problems.push(format!(
                        "{at}: release는 마지막 단계여야 한다 (토크를 끈 뒤에는 움직이지 않는다)"
                    ));
                }
                steps.push(Step::Release);
            } else {
                problems.push(format!("{at}: release는 true만 적는다"));
            }
        }
        if hot_return.is_some() && steps.contains(&Step::Jog) {
            problems.push(
                "hot_return과 jog는 한 순서에 같이 적지 않는다 (조그를 끝낸 자세에서 돌아가는 길은 미리 볼 수 없다)"
                    .to_owned(),
            );
        }
        match file.cooling {
            None => {}
            Some(false) => problems.push("cooling은 true만 적는다".to_owned()),
            Some(true) => {
                if joints.len() != JOINT_NAMES.len() {
                    problems.push(
                        "cooling = true는 팔 관절 여섯을 다 켠다 (joints에 j1 ~ j6)".to_owned(),
                    );
                }
                if hot_return.is_some() {
                    problems.push(
                        "cooling과 hot_return은 한 순서에 같이 적지 않는다 (뜨거워도 쉬러 가는 순서다)"
                            .to_owned(),
                    );
                }
                if steps
                    .iter()
                    .any(|step| !matches!(step, Step::Move { .. } | Step::Pause(_) | Step::Release))
                {
                    problems.push(
                        "cooling = true인 순서에는 move, pause, release만 적는다 (쉬는 자세로 가기만 한다)"
                            .to_owned(),
                    );
                }
                if !matches!(last_move, Some(PoseFile::Name(name)) if name == "rest") {
                    problems.push(
                        "cooling = true인 순서는 마지막 move가 쉬는 자세(\"rest\")다".to_owned(),
                    );
                }
            }
        }
        if !problems.is_empty() {
            return Err(problems.join("\n"));
        }
        let calibrated = settings
            .gripper
            .as_ref()
            .is_some_and(|gripper| gripper.joint.calibration.is_some());
        let gripper = steps.iter().any(|step| matches!(step, Step::Grip(_)))
            || (steps.contains(&Step::Jog) && calibrated);
        // 순서는 응용처럼 관절마다 한계로 간다 (이동 확인 판, 0032의 관절마다 이동 한계)
        let names: Vec<&'static str> = joints.iter().map(|joint| joint.name).collect();
        let motion = MotionLimits::for_joints(settings, &names, false)?;
        Ok(Self {
            name: file.name,
            joints: names,
            motion,
            speed: speed / 100.0,
            start,
            steps,
            hot_return,
            cooling: file.cooling == Some(true),
            gripper,
        })
    }

    /// 순서의 움직이기를 부딪힘 검사로 거른다 (0041). `start`는 지금 팔의 관절 각 [rad] (J1 ~ J6)이다. 단계마다
    /// 순서의 관절만 목표로 바뀌고 나머지 관절은 그 자리다. 뜨거울 때 돌아갈 곳(`hot_return`)이 있으면, 그 앞의
    /// 단계마다 그 단계를 시작하는 자리에서 돌아갈 곳으로 곧게 가는 길도 본다. 통과하면 사람이 볼 요약을, 막히면
    /// 어느 단계 어느 짝인지 알리는 글을 낸다.
    pub fn check_collisions(&self, model: &Model, start: &[f64; 6]) -> Result<String, String> {
        let mut q = *start;
        if let Some(found) = model.first_within(&q, model.margin()) {
            return Err(format!(
                "부딪힘 검사: 지금 자세가 이미 여유({} mm) 안이다: {}",
                model.margin(),
                model.describe(&found)
            ));
        }
        let mut moves = 0;
        let mut samples = 0;
        let mut closest: Option<(String, crate::collision::Nearest)> = None;
        // 뜨거울 때 돌아가는 길의 출발점: (단계 번호, 그 단계를 시작하는 자리)
        // 돌아가기는 첫 움직이기를 마친 뒤에만 한다 (쉬는 자세에서 곧게 가면 아래팔이 선반을 긁는다, 0037)
        let mut departures: Vec<(usize, [f64; 6])> = Vec::new();
        let mut left = false;
        let mut jog_at = None;
        for (n, step) in self.steps.iter().enumerate() {
            if left
                && self.hot_return.is_some_and(|target| n < target)
                && departures.last().is_none_or(|(_, last)| *last != q)
            {
                departures.push((n, q));
            }
            // 조그 뒤의 움직이기는 조그를 끝낸 자세에서 시작한다: +를 누를 때 다시 본다 (0043의 2)
            if *step == Step::Jog {
                jog_at = Some(n);
                break;
            }
            let Step::Move { targets, .. } = step else {
                continue;
            };
            left = true;
            let next = self.moved(&q, targets)?;
            let what = format!("{}번째 단계(움직이기)", n + 1);
            let report = model
                .check_move(&q, &next)
                .map_err(|blocked| blocked_text(model, &what, &blocked))?;
            moves += 1;
            samples += report.samples;
            if closest
                .as_ref()
                .is_none_or(|(_, c)| report.nearest.distance < c.distance)
            {
                closest = Some((format!("{}번째 단계", n + 1), report.nearest));
            }
            q = next;
        }
        let mut returns = 0;
        if let Some(target) = self.hot_return
            && let Some(Step::Move { targets, .. }) = self.steps.get(target)
        {
            for (n, from) in departures {
                let to = self.moved(&from, targets)?;
                let what = format!(
                    "{}번째 단계에서 뜨거울 때 돌아갈 곳({}번째 단계)으로 가는 길",
                    n + 1,
                    target + 1
                );
                let report = model
                    .check_move(&from, &to)
                    .map_err(|blocked| blocked_text(model, &what, &blocked))?;
                returns += 1;
                samples += report.samples;
                if closest
                    .as_ref()
                    .is_none_or(|(_, c)| report.nearest.distance < c.distance)
                {
                    closest = Some((what, report.nearest));
                }
            }
        }
        let near = match closest {
            None => String::new(),
            Some((where_, c)) => format!(", 가장 가까운 것은 {where_}의 {}", model.describe(&c)),
        };
        let back = if self.hot_return.is_some() {
            format!(", 뜨거울 때 돌아가는 길 {returns}개")
        } else {
            String::new()
        };
        let until = jog_at.map_or_else(String::new, |n| {
            format!(
                " ({}번째 단계의 조그까지. 그 뒤는 조그를 끝낼 때 본다)",
                n + 1
            )
        });
        Ok(format!(
            "부딪힘 검사: 움직이기 {moves}개를 지난다{back}{until} (자세 {samples}개 검사, 여유 {} mm{near})",
            model.margin()
        ))
    }

    /// 조그 단계(`jog_index`) 뒤의 움직이기가 지나는 자세들: 지금 자세 `q`(J1 ~ J6)에서 시작해 움직이기마다 목표를
    /// 적용한 자세 (조그를 끝낼 때 부딪힘 검사로 다시 본다, 0043의 2). 다음 조그 단계까지만 본다.
    pub fn poses_after(&self, jog_index: usize, q: &[f64; 6]) -> Result<Vec<[f64; 6]>, String> {
        let mut poses = vec![*q];
        let mut at = *q;
        for step in self.steps.iter().skip(jog_index + 1) {
            match step {
                Step::Jog => break,
                Step::Move { targets, .. } => {
                    at = self.moved(&at, targets)?;
                    poses.push(at);
                }
                _ => {}
            }
        }
        Ok(poses)
    }

    /// 자세 `q`(J1 ~ J6)에서 움직이기의 목표를 적용한 자세. 순서에 없는 관절은 그 자리다.
    fn moved(&self, q: &[f64; 6], targets: &[(usize, f64)]) -> Result<[f64; 6], String> {
        let mut next = *q;
        for &(index, angle) in targets {
            let name = self.joints[index];
            let k = JOINT_NAMES
                .iter()
                .position(|known| *known == name)
                .ok_or_else(|| format!("{name}은 팔의 관절이 아니다"))?;
            next[k] = angle;
        }
        Ok(next)
    }

    /// 버티기를 `max_s`초까지로 줄이고 줄인 버티기 수를 낸다 (실행 명령의 --hold-max: 시뮬레이션은 온도를
    /// 흉내 내지 않아 오래 버텨도 새로 볼 것이 없다).
    pub fn cap_holds(&mut self, max_s: f64) -> usize {
        let mut shortened = 0;
        for step in &mut self.steps {
            if let Step::Hold(seconds) = step
                && *seconds > max_s
            {
                *seconds = max_s;
                shortened += 1;
            }
        }
        shortened
    }

    /// 움직이기마다 빠르기를 `factor`배로(실행 루프의 한계까지) 올리고 올린 움직이기 수를 낸다. 긴 순서를
    /// 시뮬레이션 시험에서 빨리 돌린다: 길과 단계는 그대로이고 기다리는 시간만 준다 (느린 움직임 재기는 45분이다).
    pub fn speed_up(&mut self, factor: f64) -> usize {
        let mut faster = 0;
        for step in &mut self.steps {
            if let Step::Move { speed, .. } = step {
                let raised = (*speed * factor).min(1.0);
                if raised > *speed {
                    *speed = raised;
                    faster += 1;
                }
            }
        }
        faster
    }

    /// 사람이 볼 순서: 단계마다 한 줄.
    pub fn describe(&self) -> String {
        let mut lines = vec![format!(
            "시험 순서 \"{}\": 관절 {}, 속도 {:.0}%",
            self.name,
            self.joints.join(", "),
            self.speed * 100.0
        )];
        if let Some(start) = &self.start {
            let parts: Vec<String> = self
                .joints
                .iter()
                .zip(&start.angles)
                .map(|(name, angle)| format!("{name} {:.1}°", angle.to_degrees()))
                .collect();
            lines.push(format!(
                "  시작 자세: {} (±{:.0}°)",
                parts.join(", "),
                start.tolerance.to_degrees()
            ));
        }
        if self.cooling {
            lines.push(
                "  쉬러 가는 순서: 서보가 뜨거워 선 뒤에도 돌고, 가는 동안 뜨거워도 서지 않는다"
                    .to_owned(),
            );
        }
        for (n, step) in self.steps.iter().enumerate() {
            let text = match step {
                Step::Pause(text) => format!("멈춤: {text} (누르면 다음)"),
                Step::Move { targets, speed } => {
                    let parts: Vec<String> = targets
                        .iter()
                        .map(|&(index, angle)| {
                            format!("{} {:.1}°", self.joints[index], angle.to_degrees())
                        })
                        .collect();
                    let pace = if (speed - self.speed).abs() > 1e-9 {
                        format!(" (속도 {:.0}%)", speed * 100.0)
                    } else {
                        String::new()
                    };
                    let back = if self.hot_return == Some(n) {
                        " (뜨거우면 여기로 돌아온다)"
                    } else {
                        ""
                    };
                    format!("움직이기: {}{pace}{back}", parts.join(", "))
                }
                Step::Hold(seconds) => {
                    format!("버티기: {seconds} s (온도가 알림 기준에 닿으면 일찍 끝낸다)")
                }
                Step::Cool(limit) => format!(
                    "식히기: 가장 뜨거운 서보가 {limit}°C 아래로 식을 때까지 기다린다 (쉬는 자세에 앉아 있으면 \
                     토크를 끄고. 켠 채 {COOL_PLATEAU_S:.0} s, 끈 채 {COOL_OFF_PLATEAU_S:.0} s 동안 더 식지 않으면 \
                     이어 간다)"
                ),
                Step::Grip(width) => {
                    format!("그리퍼: 열림 폭 {width} mm로 (가다 막혀 서면 잡은 것)")
                }
                Step::Release => {
                    "토크 끄기: 모든 관절과 그리퍼 (로봇 설정에 그리퍼가 있으면)".to_owned()
                }
                Step::Trial(trials) if trials.is_empty() => "시험 값: 처음 값으로".to_owned(),
                Step::Trial(trials) => trials.describe(),
                Step::Jog => {
                    "조그: 게임패드로 움직인다 (+를 누르면 남은 움직이기를 다시 검사하고 넘어간다)"
                        .to_owned()
                }
            };
            lines.push(format!("  {}. {text}", n + 1));
        }
        lines.join("\n") + "\n"
    }
}

/// 순서의 진행.
#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    Running,
    /// 모든 단계를 마쳤다
    Done,
    /// 사람이 멈췄거나 고장이 나 순서를 끝냈다
    Stopped(String),
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Begin,
    Waiting,
    /// 움직이기의 궤적을 계산하는 중 (팔은 버틴다)
    Planning,
    Moving,
    Holding {
        until: f64,
    },
    /// 식히는 중: 지금까지 가장 낮았던 온도 [°C]와 그때 [s], 다음에 온도를 알릴 때 [s], 토크를 끄고 식힌다
    Cooling {
        lowest: i32,
        since: f64,
        report: f64,
        off: bool,
    },
    Gripping {
        until: f64,
    },
    /// 사람이 조그한다
    Jogging,
    /// +를 눌러 남은 움직이기를 지금 자세에서 다시 보는 중 (팔은 선다)
    JogChecking {
        id: u64,
    },
    /// 조그 중에 게임패드가 끊겼다: 팔을 세우고 다시 붙기를 기다린다 (Enter는 끝)
    JogPadLost,
    /// 게임패드가 다시 붙었다: A(또는 Enter)를 누르면 조그를 이어 간다
    JogPadBack,
}

/// trial 단계 앞의 실행 루프 값: 처짐 보정 이득, 관절마다 목표 앞당김, 출발 밀어 주기 (순서가 끝나면 되돌린다).
#[derive(Debug, Clone)]
struct LoopValues {
    sag_gain: f64,
    lead: Vec<Lead>,
    breakaway: f64,
}

impl LoopValues {
    fn of<B: ServoBus>(run: &RunLoop<B>) -> Self {
        Self {
            sag_gain: run.sag_gain(),
            lead: run.lead().to_vec(),
            breakaway: run.sag_breakaway(),
        }
    }

    fn set<B: ServoBus>(&self, run: &mut RunLoop<B>) {
        run.set_sag_gain(self.sag_gain);
        run.restore_lead(&self.lead);
        run.set_sag_breakaway(self.breakaway);
    }
}

/// 시험 순서를 실행 루프에 건다. 박자마다 [`RunLoop::tick`] 뒤에 [`Runner::tick`]을 부른다.
pub struct Runner {
    script: Script,
    planner: Planner,
    temperature_warn: f64,
    index: usize,
    phase: Phase,
    /// 지금 움직이기 단계의 목표 [rad] (실행 루프의 관절 순서)
    goal: Vec<f64>,
    events: Vec<String>,
    released: bool,
    /// 시작 자세를 봤다 (첫 박자에 한 번)
    checked_start: bool,
    /// 뜨거워 돌아갈 곳으로 건너뛰었다 (한 번만)
    returned: bool,
    /// 첫 움직이기를 마쳤다: 그 전에는 돌아가지 않는다 (시작 자세에서 곧게 가는 길은 검사하지 않았다)
    left_start: bool,
    /// trial 단계에서 쓴 시험 값과 그 앞의 실행 루프 값 (끝날 때 되돌린다)
    trial_applied: Option<(Applied, LoopValues)>,
    /// 조그 단계에 쓰는 것 (실행 명령이 넘긴다)
    jog_kit: Option<JogKit>,
    /// 지금 하는 조그 단계
    session: Option<JogSession>,
    /// 쉬는 자세 [rad]와 앉았다고 보는 폭 [rad]: 식히기 단계가 팔이 선반에 앉았는지 본다 ([`Runner::set_rest`])
    rest: Option<([f64; 6], f64)>,
}

impl Runner {
    /// 조그 단계에 쓰는 것을 넘긴다 (게임패드, 도구 끝점, 부딪힘 지킴이. 0043). 순서에 조그 단계가 있으면 꼭
    /// 넘긴다: 없으면 조그 단계에서 순서를 끝낸다.
    pub fn set_jog(&mut self, kit: JogKit) {
        self.jog_kit = Some(kit);
    }

    /// 순서에 조그 단계가 있다.
    pub fn has_jog(&self) -> bool {
        self.script.steps.contains(&Step::Jog)
    }

    /// 지금 조그 상태 (조그 단계가 아니면 없다).
    pub fn jog_status(&self) -> Option<JogStatus> {
        self.session.as_ref().map(JogSession::status)
    }
    /// 궤적을 맡긴 자리에서 계산한다 (시험과 시뮬레이션: 박자 수가 늘 같다). `period`는 실행 루프의 박자 길이 [s]다.
    pub fn new(script: Script, settings: &LoopSettings, period: f64) -> Self {
        Self::with_planner(script, settings, Planner::inline(period))
    }

    /// 궤적을 따로 된 계산 스레드에서 계산한다 (실행 명령). 실행 루프 스레드가 아닌 곳에서 부른다
    /// ([`Planner::spawn`]).
    pub fn with_planner_thread(
        script: Script,
        settings: &LoopSettings,
        period: f64,
    ) -> Result<Self, String> {
        Ok(Self::with_planner(
            script,
            settings,
            Planner::spawn(period)?,
        ))
    }

    fn with_planner(script: Script, settings: &LoopSettings, planner: Planner) -> Self {
        Self {
            script,
            planner,
            temperature_warn: settings.temperature_warn,
            index: 0,
            phase: Phase::Begin,
            goal: Vec::new(),
            events: Vec::new(),
            released: false,
            checked_start: false,
            returned: false,
            left_start: false,
            trial_applied: None,
            jog_kit: None,
            session: None,
            rest: None,
        }
    }

    /// 쉬는 자세와 앉았다고 보는 폭을 넘긴다 (로봇 설정의 `rest`와 [`Settings::seat_within`]). 넘기면 식히기 단계가
    /// 팔이 선반에 앉았을 때 토크를 끄고 식힌다. 넘기지 않으면 늘 토크를 켠 채 식힌다.
    pub fn set_rest(&mut self, rest: [f64; 6], within: f64) {
        self.rest = Some((rest, within));
    }

    /// 여섯 관절을 켠 순서에서 읽은 관절 각이 모두 쉬는 자세의 앉는 폭 안이다: 아래팔이 선반에, 손목이 쉬는 자리에
    /// 있어 토크를 꺼도 떨어지지 않는다.
    fn seated<B: ServoBus>(&self, run: &RunLoop<B>) -> bool {
        let Some((rest, within)) = self.rest else {
            return false;
        };
        let q = run.measured();
        self.script.joints.len() == JOINT_NAMES.len()
            && q.len() == rest.len()
            && q.iter()
                .zip(&rest)
                .all(|(now, want)| now.is_some_and(|angle| (angle - want).abs() <= within))
    }

    /// 앉아 있으면 토크를 끄고 식히기로 바꾼다. 바꿨으면 참이다. 끄기 전 목표를 남긴다: 다시 켠 뒤 그 자리로
    /// 돌아간다 (다음 단계의 길은 그 자리에서 부딪힘 검사로 봤다).
    fn cool_off_if_seated<B: ServoBus>(&mut self, run: &mut RunLoop<B>) -> Result<bool, String> {
        if !self.seated(run) {
            return Ok(false);
        }
        let before = run.targets().to_vec();
        run.cool_off()?;
        self.goal = before;
        Ok(true)
    }

    /// 토크를 끄고 식히기를 끝낸다: 토크를 다시 켜고, 끄기 전 자리에서 움직였으면 그 자리로 돌아간다. 돌아가는
    /// 움직이기를 맡겼으면 참이다 (식히기 단계의 계산과 움직이기로 이어 간다). 끈 동안 어느 관절이 시작 자세에서
    /// 받는 차이([`START_TOLERANCE_DEG`])보다 크게 움직였으면 돌아가지 않고 순서를 끝낸다: 사람이 팔을 옮겼을 수
    /// 있고, 그 자리에서 가는 길은 보지 않았다.
    fn cool_on_and_return<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
    ) -> Result<bool, String> {
        run.cool_on()
            .map_err(|e| format!("[{}] 토크를 다시 켜지 못했다: {e}", self.label()))?;
        let (index, drift) = run
            .targets()
            .iter()
            .zip(&self.goal)
            .map(|(now, before)| (now - before).abs())
            .enumerate()
            .fold(
                (0, 0.0_f64),
                |most, (k, d)| if d > most.1 { (k, d) } else { most },
            );
        let joint = self.script.joints.get(index).copied().unwrap_or("?");
        if drift > START_TOLERANCE_DEG.to_radians() {
            return Err(format!(
                "[{}] 토크를 끈 동안 {joint}가 {:.1}° 움직여(받는 차이 {START_TOLERANCE_DEG}°) 끄기 전 자리로 \
                 돌아가지 않고 순서를 끝낸다 (팔은 그 자리에서 버틴다)",
                self.label(),
                drift.to_degrees()
            ));
        }
        if drift <= RETURN_MIN_DEG.to_radians() {
            let text = format!("[{}] 토크를 다시 켰다", self.label());
            self.note(console, text);
            return Ok(false);
        }
        let goal = self.goal.clone();
        let share = Share::uniform(self.script.speed);
        self.planner
            .request(run.targets(), &goal, &self.script.motion, share)
            .map_err(|e| format!("[{}] 끄기 전 자리로 돌아가지 못했다: {e}", self.label()))?;
        let text = format!(
            "[{}] 토크를 다시 켰다. 끄기 전 자리로 돌아간다 (가장 많이 움직인 {joint} {:.1}°)",
            self.label(),
            drift.to_degrees()
        );
        self.note(console, text);
        self.phase = Phase::Planning;
        Ok(true)
    }

    /// trial 단계의 시험 값으로 바꾼다: 앞의 trial 단계에서 쓴 것을 먼저 되돌리고 쓴다. 쓰다 실패하면 그 단계에서 쓴
    /// 것은 [`Trials::apply`]가 되돌린다.
    fn change_trials<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        trials: &Trials,
    ) -> Result<(), String> {
        if let Some((applied, base)) = &self.trial_applied {
            applied.restore(run)?;
            base.set(run);
        }
        let base = self
            .trial_applied
            .as_ref()
            .map_or_else(|| LoopValues::of(run), |(_, base)| base.clone());
        let applied = trials.apply(run)?;
        if let Some(gain) = trials.sag_gain {
            run.set_sag_gain(gain);
        }
        trials.set_loop(run);
        self.trial_applied = Some((applied, base));
        Ok(())
    }

    /// trial 단계에서 쓴 시험 값을 그 앞의 값으로 되돌린다 (순서가 끝난 뒤 실행 명령이 부른다). 쓴 적이 없으면 없다.
    pub fn restore_trials<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
    ) -> Option<Result<(), String>> {
        let (applied, base) = self.trial_applied.take()?;
        base.set(run);
        Some(applied.restore(run))
    }

    /// 서보 온도가 알림 기준에 닿았고 뜨거울 때 돌아갈 곳이 아직 앞에 있으면 그 단계로 건너뛴다. 건너뛰었으면
    /// 참이다 (한 번만 건너뛴다).
    fn return_if_hot<B: ServoBus>(&mut self, run: &RunLoop<B>, console: &mut dyn Console) -> bool {
        let Some(target) = self.script.hot_return else {
            return false;
        };
        if self.returned || !self.left_start || self.index >= target {
            return false;
        }
        let hottest = run.hottest().map_or(0, |(_, temperature)| temperature);
        if f64::from(hottest) < self.temperature_warn {
            return false;
        }
        let text = format!(
            "[{}] 온도 {hottest}°C가 알림 기준 {}°C에 닿아, 남은 단계를 건너뛰고 {}번째 단계로 돌아간다",
            self.label(),
            self.temperature_warn,
            target + 1
        );
        self.note(console, text);
        self.returned = true;
        self.index = target;
        self.phase = Phase::Begin;
        true
    }

    /// 순서가 모든 관절의 토크를 껐다 (끈 뒤에는 박자를 돌리지 않아 읽은 상태로는 알 수 없다).
    pub fn released(&self) -> bool {
        self.released
    }

    /// 돌리는 순서.
    pub fn script(&self) -> &Script {
        &self.script
    }

    /// 지금 단계 (기록의 step 칸): `3-hold`처럼 번호와 종류.
    pub fn label(&self) -> String {
        match self.script.steps.get(self.index) {
            None => "end".to_owned(),
            Some(step) => {
                let kind = match step {
                    Step::Pause(_) => "pause",
                    Step::Move { .. } => "move",
                    Step::Hold(_) => "hold",
                    Step::Cool(_) => "cool",
                    Step::Grip(_) => "grip",
                    Step::Release => "release",
                    Step::Trial(_) => "trial",
                    Step::Jog => "jog",
                };
                format!("{}-{kind}", self.index + 1)
            }
        }
    }

    /// 지난 부름 뒤에 생긴 알림 (기록의 events.csv에 남긴다).
    pub fn take_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    fn note(&mut self, console: &mut dyn Console, text: String) {
        console.say(&text);
        self.events.push(text);
    }

    /// 조그 단계의 게임패드 입력과 떨림을 기록에만 남긴다 (화면에는 쓰지 않는다).
    fn record_jog_notes(&mut self) {
        let Some(session) = &mut self.session else {
            return;
        };
        let notes = session.take_notes();
        if notes.is_empty() {
            return;
        }
        let label = self.label();
        self.events
            .extend(notes.into_iter().map(|text| format!("[{label}] {text}")));
    }

    /// 조그 중에 게임패드가 끊긴 박자 (0043): 처음이면 팔을 세우고 알린다. 다시 붙기를 기다리는 동안 Enter는 끝이다.
    fn wait_for_pad<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
        why: &str,
    ) -> Status {
        if self.phase != Phase::JogPadLost {
            match &mut self.session {
                Some(session) => session.pause(run),
                None => run.stop(),
            }
            let text = format!(
                "[{}] {why}. 다시 붙기를 기다린다 (게임패드를 켠다. Enter를 누르면 끝낸다)",
                self.label()
            );
            self.note(console, text);
            self.phase = Phase::JogPadLost;
            return Status::Running;
        }
        if console.enter_pressed() {
            let text = format!("[{}] 사람이 멈췄다 (게임패드가 끊긴 채)", self.label());
            self.note(console, text.clone());
            return Status::Stopped(text);
        }
        Status::Running
    }

    fn next(&mut self) {
        self.index += 1;
        self.phase = Phase::Begin;
    }

    /// 박자 하나만큼 순서를 진행한다. `now`는 시작부터의 시간 [s]이다.
    pub fn tick<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
        now: f64,
    ) -> Status {
        if let Mode::Fault(reason) = run.mode() {
            let text = format!("고장으로 순서를 끝낸다: {reason}");
            self.note(console, text.clone());
            return Status::Stopped(text);
        }
        // 게임패드의 B나 끊긴 게임패드: 어느 단계에서든 선다. 움직이던 관절과 그리퍼는 감속해 그 자리에 서고, 멈춤과
        // 버티기에서는 팔이 이미 서 있다. 조그 단계에서 끊기면 순서를 끝내지 않고 다시 붙기를 기다린다 (0043)
        if let Some(why) = console.stop_requested() {
            let jogging = matches!(
                self.phase,
                Phase::Jogging | Phase::JogChecking { .. } | Phase::JogPadLost | Phase::JogPadBack
            );
            if jogging && console.pad_lost() {
                return self.wait_for_pad(run, console, &why);
            }
            run.stop();
            let text = format!("[{}] {why}", self.label());
            self.note(console, text.clone());
            return Status::Stopped(text);
        }
        if !self.checked_start {
            // 실행 루프가 온도와 전압을 판단할 수 있을 때까지(토크를 켜고 약 1초) 버티며 기다린다: 몇 박자만 읽은
            // 값으로 시작할지 정하면 튀어 읽힌 값 하나에 흔들린다
            if !run.settled() {
                return Status::Running;
            }
            self.checked_start = true;
            if let Some(start) = self.script.start.clone() {
                // 실행 루프는 토크를 켠 자리(읽은 위치)를 목표로 붙잡고 시작한다
                let off: Vec<String> = run
                    .targets()
                    .iter()
                    .zip(&start.angles)
                    .zip(&self.script.joints)
                    .filter(|((now, want), _)| (*now - *want).abs() > start.tolerance)
                    .map(|((now, want), name)| {
                        format!(
                            "{name} {:.1}° (시작 자세 {:.1}°)",
                            now.to_degrees(),
                            want.to_degrees()
                        )
                    })
                    .collect();
                if !off.is_empty() {
                    let text = format!(
                        "팔이 시작 자세(±{:.0}°)에 있지 않아 움직이지 않는다: {}. 순서는 시작 자세에서 \
                         시작하는 길로 짰다",
                        start.tolerance.to_degrees(),
                        off.join(", ")
                    );
                    self.note(console, text.clone());
                    return Status::Stopped(text);
                }
                self.note(console, "시작 자세를 확인했다".to_owned());
            }
            // 뜨거울 때 돌아갈 곳이 있는 순서(짐을 드는 시험)는 식은 서보로 시작한다. 쉬는 자세로 가는 순서는 이
            // 검사가 없어 뜨거워도 돈다
            let hottest = run.hottest();
            if self.script.hot_return.is_some()
                && let Some((id, temperature)) = hottest
                && f64::from(temperature) >= self.temperature_warn
            {
                let text = format!(
                    "서보 {id}가 이미 {temperature}°C로 알림 기준 {}°C에 닿아 있어 시작하지 않는다. 식힌 뒤 다시 \
                     돌린다",
                    self.temperature_warn
                );
                self.note(console, text.clone());
                return Status::Stopped(text);
            }
        }
        loop {
            let Some(step) = self.script.steps.get(self.index).cloned() else {
                return Status::Done;
            };
            // 단계를 시작할 때마다 본다: 하던 움직이기는 끝까지 가고 나서 돌아간다. 식히기는 그 자리에서 식힌다
            if self.phase == Phase::Begin
                && !matches!(step, Step::Cool(_))
                && self.return_if_hot(run, console)
            {
                continue;
            }
            // 뜨거워도 가는 단계: 쉬는 자세로 가는 순서의 단계와, 식히기 단계(식힌 뒤 끄기 전 자리로 돌아간다). 실행
            // 루프는 그 밖의 단계에서 쉬는 기준에 닿으면 세우고 받지 않는다 (마지막 보호)
            run.pass_heat(self.script.cooling || matches!(step, Step::Cool(_)));
            match (self.phase, step) {
                (Phase::Begin, Step::Pause(text)) => {
                    // 누를 키(Enter, 게임패드의 A)는 콘솔이 붙인다
                    console.begin_wait(&format!("[{}] {text}", self.label()));
                    self.phase = Phase::Waiting;
                    return Status::Running;
                }
                (Phase::Waiting, Step::Pause(_)) => {
                    if !console.enter_pressed() {
                        return Status::Running;
                    }
                    self.next();
                }
                (Phase::Begin, Step::Move { targets, speed }) => {
                    let mut goal = run.targets().to_vec();
                    for &(index, angle) in &targets {
                        goal[index] = angle;
                    }
                    let share = Share::uniform(speed);
                    if let Err(e) =
                        self.planner
                            .request(run.targets(), &goal, &self.script.motion, share)
                    {
                        let text = format!("[{}] 움직이지 못했다: {e}", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    self.goal = goal;
                    self.phase = Phase::Planning;
                }
                (Phase::Planning, Step::Move { .. } | Step::Cool(_)) => {
                    if console.enter_pressed() {
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    // 계산하는 동안 실행 루프는 지금 목표를 붙잡고 있어, 궤적의 시작이 지금 목표 그대로다
                    let Some(planned) = self.planner.poll() else {
                        return Status::Running;
                    };
                    let submitted = planned.and_then(|trajectory| {
                        let seconds = trajectory.points.last().map_or(0.0, |point| point.0);
                        run.submit(trajectory).map(|()| seconds)
                    });
                    match submitted {
                        Ok(seconds) => {
                            let text = format!("[{}] 움직인다 ({seconds:.1} s)", self.label());
                            self.note(console, text);
                            self.phase = Phase::Moving;
                            return Status::Running;
                        }
                        Err(e) => {
                            let text = format!("[{}] 움직이지 못했다: {e}", self.label());
                            self.note(console, text.clone());
                            return Status::Stopped(text);
                        }
                    }
                }
                (Phase::Moving, Step::Move { .. } | Step::Cool(_)) => {
                    if console.enter_pressed() {
                        run.stop();
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    if *run.mode() != Mode::Holding {
                        return Status::Running;
                    }
                    // 목표에 닿아야 끝난다. 서보가 뜨거워 쉬느라 목표 전에 섰으면 끊긴 움직임을 마친 것으로 치지 않고
                    // 순서를 끝낸다 (팔은 선 자리에서 버틴다)
                    let reached = run
                        .targets()
                        .iter()
                        .zip(&self.goal)
                        .all(|(now, goal)| (now - goal).abs() <= 1e-9);
                    if !reached {
                        let why = run
                            .resting()
                            .map_or_else(String::new, |reason| format!(": {reason}"));
                        let text = format!(
                            "[{}] 목표에 닿기 전에 서서 순서를 끝낸다{why}",
                            self.label()
                        );
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    self.left_start = true;
                    self.next();
                }
                (Phase::Begin, Step::Hold(seconds)) => {
                    let text = format!("[{}] {seconds} s 버틴다", self.label());
                    self.note(console, text);
                    self.phase = Phase::Holding {
                        until: now + seconds,
                    };
                    return Status::Running;
                }
                (Phase::Holding { until }, Step::Hold(_)) => {
                    if console.enter_pressed() {
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    if self.return_if_hot(run, console) {
                        continue;
                    }
                    let hottest = run.hottest().map_or(0, |(_, temperature)| temperature);
                    if f64::from(hottest) >= self.temperature_warn {
                        let text = format!(
                            "[{}] 온도 {hottest}°C가 알림 기준 {}°C에 닿아 버티기를 끝낸다",
                            self.label(),
                            self.temperature_warn
                        );
                        self.note(console, text);
                        self.next();
                        continue;
                    }
                    if now < until {
                        return Status::Running;
                    }
                    self.next();
                }
                (Phase::Begin, Step::Cool(limit)) => {
                    let (id, hottest) = run.hottest().unwrap_or((0, 0));
                    if f64::from(hottest) < limit {
                        let text = format!(
                            "[{}] 가장 뜨거운 서보 {id}가 {hottest}°C라 식히지 않고 넘어간다",
                            self.label()
                        );
                        self.note(console, text);
                        self.next();
                        continue;
                    }
                    let off = match self.cool_off_if_seated(run) {
                        Ok(off) => off,
                        Err(e) => {
                            let text = format!("[{}] 토크를 끄지 못했다: {e}", self.label());
                            self.note(console, text.clone());
                            return Status::Stopped(text);
                        }
                    };
                    let how = if off {
                        "팔이 쉬는 자세에 앉아 있어 토크를 끄고"
                    } else {
                        "토크를 켠 채 버티며"
                    };
                    let text = format!(
                        "[{}] 가장 뜨거운 서보 {id}가 {hottest}°C다. {how} {limit}°C 아래로 식힌다 \
                         (Enter를 누르면 끝낸다)",
                        self.label()
                    );
                    self.note(console, text);
                    self.phase = Phase::Cooling {
                        lowest: hottest,
                        since: now,
                        report: now + COOL_REPORT_S,
                        off,
                    };
                    return Status::Running;
                }
                (
                    Phase::Cooling {
                        lowest,
                        since,
                        report,
                        off,
                    },
                    Step::Cool(limit),
                ) => {
                    if console.enter_pressed() {
                        // 토크를 끄고 식히던 팔은 앉은 채 꺼진 대로 둔다
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    // 움직이기가 끝난 바로 뒤에는 서보가 아직 자리를 잡는 중일 수 있다: 앉으면 그때 끈다
                    let off = if off {
                        true
                    } else {
                        match self.cool_off_if_seated(run) {
                            Ok(false) => false,
                            Ok(true) => {
                                let text = format!(
                                    "[{}] 팔이 쉬는 자세에 앉아 토크를 끄고 식힌다",
                                    self.label()
                                );
                                self.note(console, text);
                                true
                            }
                            Err(e) => {
                                let text = format!("[{}] 토크를 끄지 못했다: {e}", self.label());
                                self.note(console, text.clone());
                                return Status::Stopped(text);
                            }
                        }
                    };
                    let (id, hottest) = run.hottest().unwrap_or((0, 0));
                    let plateau = if off {
                        COOL_OFF_PLATEAU_S
                    } else {
                        COOL_PLATEAU_S
                    };
                    let (lowest, since) = if hottest < lowest {
                        (hottest, now)
                    } else {
                        (lowest, since)
                    };
                    let done = if f64::from(hottest) < limit {
                        Some(format!(
                            "[{}] 식었다: 가장 뜨거운 서보 {id}가 {hottest}°C다",
                            self.label()
                        ))
                    } else if now - since >= plateau {
                        Some(format!(
                            "[{}] {plateau:.0} s 동안 더 식지 않아, 서보 {id}가 {hottest}°C인 채 이어 간다",
                            self.label()
                        ))
                    } else {
                        None
                    };
                    if let Some(text) = done {
                        self.note(console, text);
                        if !off {
                            self.next();
                            continue;
                        }
                        match self.cool_on_and_return(run, console) {
                            Ok(true) => continue,
                            Ok(false) => {
                                self.next();
                                continue;
                            }
                            Err(text) => {
                                self.note(console, text.clone());
                                return Status::Stopped(text);
                            }
                        }
                    }
                    let report = if now >= report {
                        let text = format!(
                            "[{}] 식히는 중: 가장 뜨거운 서보 {id}가 {hottest}°C다 ({limit}°C 아래까지)",
                            self.label()
                        );
                        self.note(console, text);
                        now + COOL_REPORT_S
                    } else {
                        report
                    };
                    self.phase = Phase::Cooling {
                        lowest,
                        since,
                        report,
                        off,
                    };
                    return Status::Running;
                }
                (Phase::Begin, Step::Grip(width)) => match run.grip(width) {
                    Ok(()) => {
                        let text = format!("[{}] 그리퍼를 열림 폭 {width} mm로", self.label());
                        self.note(console, text);
                        self.phase = Phase::Gripping {
                            until: now + GRIP_TIMEOUT,
                        };
                        return Status::Running;
                    }
                    Err(e) => {
                        let text = format!("[{}] 그리퍼를 움직이지 못했다: {e}", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                },
                (Phase::Gripping { until }, Step::Grip(_)) => {
                    if console.enter_pressed() {
                        run.stop();
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    let text = match run.gripper() {
                        Some((_, Grip::Reached(width))) => {
                            format!("[{}] 닿았다 (열림 폭 {width:.1} mm)", self.label())
                        }
                        Some((_, Grip::Grasped(width))) => {
                            format!("[{}] 잡았다 (열림 폭 {width:.1} mm)", self.label())
                        }
                        _ if now < until => return Status::Running,
                        _ => {
                            let text = format!(
                                "[{}] 그리퍼가 {GRIP_TIMEOUT} s 안에 서지 않아 순서를 끝낸다",
                                self.label()
                            );
                            self.note(console, text.clone());
                            return Status::Stopped(text);
                        }
                    };
                    self.note(console, text);
                    self.next();
                }
                (Phase::Begin, Step::Release) => {
                    return match run.release_all() {
                        Ok(()) => {
                            let what = if run.gripper().is_some() {
                                "모든 관절과 그리퍼의 토크를 껐다"
                            } else if run.releases_also().is_some() {
                                "모든 관절의 토크를 끄고 그리퍼에도 끄라고 보냈다"
                            } else {
                                "모든 관절의 토크를 껐다"
                            };
                            let text = format!("[{}] {what}", self.label());
                            self.note(console, text);
                            self.index += 1;
                            self.released = true;
                            Status::Done
                        }
                        Err(e) => {
                            let text = format!("[{}] 토크를 끄지 못했다: {e}", self.label());
                            self.note(console, text.clone());
                            Status::Stopped(text)
                        }
                    };
                }
                (Phase::Begin, Step::Jog) => {
                    let Some(kit) = &self.jog_kit else {
                        let text = format!(
                            "[{}] 조그에는 게임패드와 부딪힘 검사가 있어야 한다 (게임패드나 부딪힘 검사 없이 돌렸다)",
                            self.label()
                        );
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    };
                    let session = JogSession::new(kit);
                    let text = format!("[{}] {}", self.label(), session.intro());
                    self.session = Some(session);
                    self.note(console, text);
                    self.phase = Phase::Jogging;
                    return Status::Running;
                }
                (Phase::Jogging, Step::Jog) => {
                    // Enter는 움직이는 동안처럼 서기다 (게임패드의 B는 위에서 받았다)
                    if console.enter_pressed() {
                        run.stop();
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    let outcome = match (&mut self.session, &mut self.jog_kit) {
                        (Some(session), Some(kit)) => {
                            session.tick(run, console, kit, &mut self.planner, now)
                        }
                        _ => JogOutcome::Stop("조그 단계가 시작되지 않았다".to_owned()),
                    };
                    self.record_jog_notes();
                    match outcome {
                        JogOutcome::Running => return Status::Running,
                        JogOutcome::Stop(why) => {
                            let text = format!("[{}] {why}", self.label());
                            self.note(console, text.clone());
                            return Status::Stopped(text);
                        }
                        JogOutcome::Finish => {
                            let q: [f64; 6] = std::array::from_fn(|k| run.targets()[k]);
                            let poses = match self.script.poses_after(self.index, &q) {
                                Ok(poses) => poses,
                                Err(e) => {
                                    let text = format!("[{}] {e}", self.label());
                                    self.note(console, text.clone());
                                    return Status::Stopped(text);
                                }
                            };
                            let Some(kit) = &mut self.jog_kit else {
                                return Status::Stopped("조그 단계가 시작되지 않았다".to_owned());
                            };
                            let id = kit.guard.check_path(poses);
                            let text = format!(
                                "[{}] 조그를 끝낸다: 남은 움직이기를 지금 자세에서 부딪힘 검사로 본다",
                                self.label()
                            );
                            self.note(console, text);
                            self.phase = Phase::JogChecking { id };
                            return Status::Running;
                        }
                    }
                }
                (Phase::JogChecking { id }, Step::Jog) => {
                    if console.enter_pressed() {
                        let text = format!("[{}] 사람이 멈췄다", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    let result = match (&mut self.session, &mut self.jog_kit) {
                        (Some(session), Some(kit)) => {
                            session.hold(run);
                            kit.guard.path_result(id)
                        }
                        _ => Some(Err("조그 단계가 시작되지 않았다".to_owned())),
                    };
                    match result {
                        None => return Status::Running,
                        Some(Ok(summary)) => {
                            let text = format!(
                                "[{}] 남은 움직이기가 부딪힘 검사를 지난다 ({summary}). 다음 단계로 간다",
                                self.label()
                            );
                            self.note(console, text);
                            self.session = None;
                            self.next();
                        }
                        Some(Err(why)) => {
                            console.buzz(Buzz::Refuse);
                            let text = format!(
                                "[{}] 남은 움직이기가 지금 자세에서 막혀 조그에 남는다: {why}. 트인 자리로 옮긴 뒤 +를 다시 누른다",
                                self.label()
                            );
                            self.note(console, text);
                            self.phase = Phase::Jogging;
                            return Status::Running;
                        }
                    }
                }
                (Phase::JogPadLost, Step::Jog) => {
                    // 게임패드가 다시 붙었다 (끊긴 동안은 위에서 기다렸다): A를 눌러야 이어 간다
                    let text = format!(
                        "[{}] 게임패드가 다시 붙었다: A를 누르면 조그를 이어 간다",
                        self.label()
                    );
                    self.events.push(text.clone());
                    console.begin_wait(&text);
                    self.phase = Phase::JogPadBack;
                    return Status::Running;
                }
                (Phase::JogPadBack, Step::Jog) => {
                    if !console.enter_pressed() {
                        return Status::Running;
                    }
                    let pad = console.pad().unwrap_or_default();
                    if let Some(session) = &mut self.session {
                        session.resume(&pad);
                    }
                    let text = format!("[{}] 조그를 이어 간다 (LT를 다시 쥔다)", self.label());
                    self.note(console, text);
                    self.phase = Phase::Jogging;
                    return Status::Running;
                }
                (Phase::Begin, Step::Trial(trials)) => {
                    if let Err(e) = self.change_trials(run, &trials) {
                        let text = format!("[{}] 시험 값을 쓰지 못했다: {e}", self.label());
                        self.note(console, text.clone());
                        return Status::Stopped(text);
                    }
                    let text = if trials.is_empty() {
                        format!("[{}] 시험 값을 처음 값으로 되돌렸다", self.label())
                    } else {
                        format!("[{}] {}를 썼다", self.label(), trials.describe())
                    };
                    self.note(console, text);
                    self.next();
                }
                // 단계마다 시작할 때만 Begin이고, 진행 상태는 그 단계의 종류와 짝이 맞는다
                (_, _) => {
                    self.phase = Phase::Begin;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use horibot_servo::feetech::Bus;
    use horibot_servo::feetech::fake::{FakePort, FakeServo, open_fake_bus};
    use horibot_servo::feetech::registers as reg;

    use super::*;
    use crate::joints::{Caps, Joints, Servo, programmed};
    use crate::settings::{RAD_PER_STEP, TEST_GRIPPER, TEST_J3};

    /// 시험용 로봇 설정: TEST_J3에 영점을 준다.
    fn settings() -> Settings {
        Settings::parse(&calibrated_j3()).unwrap()
    }

    /// 여섯 관절 시험의 쉬는 자세와 쉬는 자세 위 [°]
    const REST: [f64; 6] = [0.0, 30.0, 60.0, 0.0, 0.0, 0.0];
    const ABOVE: [f64; 6] = [0.0, 20.0, 60.0, 0.0, 0.0, 0.0];
    /// 여섯 관절을 켜는 순서의 머리
    const ARM_SCRIPT: &str =
        "name = \"t\"\njoints = [\"j1\", \"j2\", \"j3\", \"j4\", \"j5\", \"j6\"]\n";

    /// 여섯 관절 시험용 로봇 설정: TEST_J3에 관절 다섯을 더하고 모두 영점을 준다. 쉬는 자세와 쉬는 자세 위가 있다
    fn arm_settings() -> Settings {
        let calibrated = "zero_raw = 2048\ndirection = 1\nposition_offset = 0";
        let mut text = TEST_J3.replace("[joints.j3]", &format!("[joints.j3]\n{calibrated}"));
        for (id, name) in [(1, "j1"), (2, "j2"), (4, "j4"), (5, "j5"), (6, "j6")] {
            text.push_str(&format!(
                "\n[joints.{name}]\nid = {id}\nmodel = \"STS3250\"\nsoft_limits_deg = [-150, 150]\npin_deg = 0\n{calibrated}\n"
            ));
        }
        text.push_str(&format!(
            "\n[poses]\nrest_deg = {REST:?}\nrest_above_deg = {ABOVE:?}\n"
        ));
        Settings::parse(&text).unwrap()
    }

    /// 여섯 관절이 쉬는 자세에 앉은 실행 루프 (가짜 서보, 30°C)
    fn arm_loop(settings: &Settings) -> RunLoop<Bus<FakePort>> {
        let mut servos = Vec::new();
        let mut fakes = Vec::new();
        for (k, name) in JOINT_NAMES.iter().enumerate() {
            let joint = settings.joint(name).unwrap();
            let servo = Servo::from_joint(joint).unwrap();
            let raw = (2048.0 + REST[k].to_radians() / RAD_PER_STEP).round() as i32;
            let mut fake = programmed(FakeServo::with(joint.id, joint.model_number, raw), &servo);
            fake.set(reg::PRESENT_TEMPERATURE, 30);
            fakes.push(fake);
            servos.push(servo);
        }
        let joints = Joints::open(
            open_fake_bus(fakes),
            servos,
            Caps::for_loop(&settings.run_loop),
        )
        .unwrap();
        RunLoop::start(joints, settings.run_loop, None).unwrap()
    }

    /// 여섯 관절 순서를 쉬는 자세를 넘겨 세운다 (실행 명령처럼)
    fn arm_runner(text: &str, settings: &Settings) -> Runner {
        let script = Script::parse(text, settings).unwrap();
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        runner.set_rest(*settings.pose("rest").unwrap(), settings.seat_within());
        runner
    }

    fn degrees(q: &[f64]) -> Vec<f64> {
        q.iter().map(|v| v.to_degrees()).collect()
    }

    fn all_torque(run: &mut RunLoop<Bus<FakePort>>, on: bool) -> bool {
        let want = if on { reg::TORQUE_ON } else { reg::TORQUE_OFF };
        run.joints_for_test()
            .wire()
            .servos
            .iter()
            .all(|servo| servo.get(reg::TORQUE_ENABLE) == want)
    }

    fn calibrated_j3() -> String {
        TEST_J3.replace(
            "[joints.j3]",
            "[joints.j3]\nzero_raw = 2048\ndirection = 1\nposition_offset = 0",
        )
    }

    /// 그리퍼와 이름 붙은 자세가 있는 시험용 로봇 설정 (rest의 j3는 20°)
    fn full_settings() -> Settings {
        let text = format!(
            "{}{TEST_GRIPPER}\n[poses]\nrest_deg = [0, 0, 20, 180, 0, 0]\n",
            calibrated_j3()
        );
        Settings::parse(&text).unwrap()
    }

    /// j3와 그리퍼 서보 (가짜 서보는 둘 다 서보 값 2048: j3 0°, 그리퍼는 닫힘)
    fn run_loop_with_gripper(settings: &Settings) -> RunLoop<Bus<FakePort>> {
        let gripper = settings.gripper.as_ref().unwrap();
        let servos = vec![
            Servo::from_joint(settings.joint("j3").unwrap()).unwrap(),
            Servo::from_joint(&gripper.joint).unwrap(),
        ];
        let bus = open_fake_bus(servos.iter().map(|servo| {
            programmed(
                FakeServo::with(servo.id, gripper.joint.model_number, 2048),
                servo,
            )
        }));
        let joints = Joints::open(bus, servos, Caps::for_loop(&settings.run_loop)).unwrap();
        RunLoop::start(joints, settings.run_loop, Some(gripper)).unwrap()
    }

    /// 누를 줄을 미리 정해 두는 콘솔: 박자마다 Enter를 눌렀는지를 순서대로 준다. `stop_at`번째 박자에는 서라는
    /// 요청(게임패드의 B)을 낸다.
    #[derive(Default)]
    struct Keys {
        presses: Vec<bool>,
        said: Vec<String>,
        stop_at: Option<usize>,
        ticks: usize,
    }

    impl Console for Keys {
        fn say(&mut self, text: &str) {
            self.said.push(text.to_owned());
        }
        fn ask(&mut self, _question: &str) -> String {
            String::new()
        }
        fn begin_wait(&mut self, prompt: &str) {
            self.said.push(prompt.to_owned());
        }
        fn enter_pressed(&mut self) -> bool {
            if self.presses.is_empty() {
                false
            } else {
                self.presses.remove(0)
            }
        }
        fn status(&mut self, _text: &str) {}
        fn stop_requested(&mut self) -> Option<String> {
            self.ticks += 1;
            (Some(self.ticks) == self.stop_at).then(|| "사람이 멈췄다 (게임패드 B)".to_owned())
        }
    }

    fn run_loop(settings: &Settings) -> RunLoop<Bus<FakePort>> {
        run_loop_reading(settings, |_| {})
    }

    /// `run_loop`처럼 세우되, 세우기 전에 가짜 서보를 바꾼다 (세울 때 처음 읽는 값을 정한다).
    fn run_loop_reading(
        settings: &Settings,
        prepare: impl FnOnce(&mut FakeServo),
    ) -> RunLoop<Bus<FakePort>> {
        let joint = settings.joint("j3").unwrap();
        let servo = Servo::from_joint(joint).unwrap();
        let mut fake = programmed(FakeServo::with(3, joint.model_number, 2048), &servo);
        prepare(&mut fake);
        let joints = Joints::open(
            open_fake_bus([fake]),
            vec![servo],
            Caps::for_loop(&settings.run_loop),
        )
        .unwrap();
        RunLoop::start(joints, settings.run_loop, None).unwrap()
    }

    const DT: f64 = 0.01;

    /// 박자를 돌리며 순서를 끝까지 진행한다. `hook`는 박자마다 가짜 서보를 바꿀 자리다.
    fn drive(
        run: &mut RunLoop<Bus<FakePort>>,
        runner: &mut Runner,
        keys: &mut Keys,
        limit: usize,
        mut hook: impl FnMut(&mut RunLoop<Bus<FakePort>>, f64),
    ) -> Status {
        for n in 0..limit {
            let now = n as f64 * DT;
            hook(run, now);
            run.tick(DT);
            let status = runner.tick(run, keys, now);
            if status != Status::Running {
                return status;
            }
        }
        Status::Running
    }

    #[test]
    fn a_script_is_checked_against_the_robot_settings() {
        let settings = settings();
        let good = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nmove = { j3 = 30.0 }\n[[steps]]\nrelease = true\n";
        let script = Script::parse(good, &settings).unwrap();
        assert_eq!(script.joints, ["j3"]);
        assert_eq!(script.steps.len(), 2);
        assert!(script.describe().contains("j3 30.0°"));
        let bad = "name = \"t\"\njoints = [\"j3\", \"j9\"]\nspeed_percent = 150\n\
                   [[steps]]\nmove = { j3 = 170.0 }\n[[steps]]\nrelease = true\n[[steps]]\nhold_s = 1\n\
                   [[steps]]\npause = \"a\"\nhold_s = 2\n";
        let error = Script::parse(bad, &settings).unwrap_err();
        for expected in [
            "j9",
            "speed_percent",
            "소프트 한계",
            "release는 마지막",
            "하나만",
        ] {
            assert!(error.contains(expected), "{expected}: {error}");
        }
        let uncalibrated = Settings::parse(TEST_J3).unwrap();
        let error = Script::parse(good, &uncalibrated).unwrap_err();
        assert!(error.contains("영점"), "{error}");
        assert!(Script::parse("name = \"t\"\njoints = [\"j3\"]\nwhat = 1\n", &settings).is_err());
    }

    /// 이동 한계와 앞당김은 순서의 trial 단계에서 받지 않는다: 순서는 처음에 한계를 정해 계획한다.
    #[test]
    fn a_trial_step_may_not_change_the_motion_limits() {
        let settings = settings();
        for trial in ["j3:max_speed_deg_s=40", "lead_slow_deg_s=15"] {
            let text =
                format!("name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ntrial = [\"{trial}\"]\n");
            let error = Script::parse(&text, &settings).unwrap_err();
            assert!(
                error.contains("실행 명령의 --trial로만"),
                "{trial}: {error}"
            );
        }
    }

    /// 한 판에 설정 여럿을 잰다 (0042): trial 단계마다 앞의 시험 값을 되돌리고 새 값을 쓰며, 끝나면 되돌린다.
    #[test]
    fn trial_steps_change_servo_values_within_one_run() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\ntrial = [\"p_gain=48\", \"sag_gain_per_s=2\", \"lead_s=0.1\"]\n\
                    [[steps]]\nhold_s = 0.2\n\
                    [[steps]]\ntrial = [\"d_gain=64\"]\n\
                    [[steps]]\nhold_s = 0.2\n\
                    [[steps]]\ntrial = []\n\
                    [[steps]]\nhold_s = 0.2\n\
                    [[steps]]\ntrial = [\"p_gain=64\"]\n";
        let script = Script::parse(text, &settings).unwrap();
        let description = script.describe();
        assert!(
            description.contains("j3 p_gain 48") && description.contains("시험 값: 처음 값으로"),
            "{description}"
        );
        let mut run = run_loop(&settings);
        let base_gain = run.sag_gain();
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut seen = Vec::new();
        let status = drive(
            &mut run,
            &mut runner,
            &mut Keys::default(),
            500,
            |run, _| {
                let values = run.read_servo(3, &[reg::P_GAIN, reg::D_GAIN]).unwrap();
                let value = (values[0].1, values[1].1, run.sag_gain(), run.lead()[0].slow);
                if seen.last() != Some(&value) {
                    seen.push(value);
                }
            },
        );
        assert_eq!(status, Status::Done);
        assert_eq!(
            seen,
            [
                (32, 32, base_gain, 0.0),
                (48, 32, 2.0, 0.1),
                (32, 64, base_gain, 0.0),
                (32, 32, base_gain, 0.0)
            ]
        );
        // 끝날 때 마지막 trial 단계(P 64)를 되돌린다
        let values = run.read_servo(3, &[reg::P_GAIN]).unwrap();
        assert_eq!(values[0].1, 64);
        assert_eq!(runner.restore_trials(&mut run), Some(Ok(())));
        let values = run.read_servo(3, &[reg::P_GAIN, reg::D_GAIN]).unwrap();
        assert_eq!((values[0].1, values[1].1), (32, 32));
        assert_eq!(runner.restore_trials(&mut run), None);
        // 받는 범위 밖은 순서를 읽을 때 막는다
        let bad = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ntrial = [\"p_gain=99\"]\n";
        let error = Script::parse(bad, &settings).unwrap_err();
        assert!(
            error.contains("1번째 단계") && error.contains("p_gain는 16 ~ 64다"),
            "{error}"
        );
    }

    #[test]
    fn a_script_moves_holds_and_releases() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\npause = \"추를 걸었으면\"\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nhold_s = 1.0\n\
                    [[steps]]\nmove = { j3 = 0.0 }\n\
                    [[steps]]\nrelease = true\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        // 멈춤에서 다섯 박자 뒤에 Enter를 누른다
        let mut keys = Keys {
            presses: vec![false, false, false, false, true],
            ..Default::default()
        };
        let mut peak = 0.0_f64;
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |run, _| {
            peak = peak.max(run.targets()[0]);
        });
        assert_eq!(status, Status::Done);
        assert!((peak - 20f64.to_radians()).abs() < 1e-9, "{peak}");
        assert!(run.targets()[0].abs() < 1e-9);
        // 토크를 껐다
        let torque = run.joints_for_test().wire().servos[0].get(reg::TORQUE_ENABLE);
        assert_eq!(torque, reg::TORQUE_OFF);
        assert!(runner.released());
        assert!(
            keys.said.iter().any(|line| line.contains("토크를 껐다")),
            "{:?}",
            keys.said
        );
    }

    #[test]
    fn long_holds_are_capped_for_the_simulation() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nhold_s = 600\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nhold_s = 2\n";
        let mut script = Script::parse(text, &settings).unwrap();
        assert_eq!(script.cap_holds(5.0), 1);
        let holds: Vec<f64> = script
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Hold(seconds) => Some(*seconds),
                _ => None,
            })
            .collect();
        assert_eq!(holds, [5.0, 2.0]);
    }

    #[test]
    fn enter_stops_a_move_and_ends_the_script() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nmove = { j3 = 60.0 }\n[[steps]]\nhold_s = 5\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut presses = vec![false; 50];
        presses.push(true);
        let mut keys = Keys {
            presses,
            ..Default::default()
        };
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |_, _| {});
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("사람이 멈췄다")),
            "{status:?}"
        );
        // 감속해 선다: 정지 중이고, 목표 60°에 닿기 전이다
        assert_eq!(run.mode(), &Mode::Stopping);
        for _ in 0..500 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(
            run.targets()[0] < 60f64.to_radians() - 0.1,
            "{}",
            run.targets()[0]
        );
    }

    /// 게임패드의 B는 멈춤에서 기다리는 중에도 순서를 끝낸다 (Enter와 A는 멈춤에서 "다음"이다). 팔은 움직이지 않고
    /// 그 자리에서 버틴다.
    #[test]
    fn a_stop_request_ends_the_script_at_a_pause() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\npause = \"선을 봤으면\"\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nrelease = true\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        // 판단 창이 차는 100박자 뒤에 순서가 시작한다
        let mut keys = Keys {
            stop_at: Some(130),
            ..Default::default()
        };
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |_, _| {});
        assert!(
            matches!(&status, Status::Stopped(text) if text == "[1-pause] 사람이 멈췄다 (게임패드 B)"),
            "{status:?}"
        );
        assert_eq!(
            keys.said[0], "[1-pause] 선을 봤으면",
            "누를 키는 콘솔이 붙인다"
        );
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(run.targets()[0].abs() < 1e-9, "움직이지 않았다");
        assert!(!runner.released(), "토크를 끄지 않았다");
    }

    /// 움직이는 동안의 B는 Enter처럼 감속해 서게 한다.
    #[test]
    fn a_stop_request_stops_a_move() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nmove = { j3 = 60.0 }\n[[steps]]\nhold_s = 5\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys {
            stop_at: Some(150),
            ..Default::default()
        };
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |_, _| {});
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("게임패드")),
            "{status:?}"
        );
        assert_eq!(run.mode(), &Mode::Stopping);
        for _ in 0..500 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(run.targets()[0] < 60f64.to_radians() - 0.1);
    }

    #[test]
    fn moves_to_exactly_the_soft_limits_run() {
        // 소프트 한계 -30°~118°는 1706.7칸과 3390.6칸이다. 한계를 안쪽으로 반올림하던 때는 118°(반올림하면
        // 3391칸)로 가는 움직임을 순서는 받고 실행 루프는 움직이기 직전에 거부했다 (2026-11-18 첫 실물 실행)
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 118.0 }\n\
                    [[steps]]\nmove = { j3 = -30.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let mut peak = 0.0_f64;
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |run, _| {
            peak = peak.max(run.targets()[0]);
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        assert!((peak - 118f64.to_radians()).abs() < 1e-9, "{peak}");
        assert!((run.targets()[0] - (-30f64).to_radians()).abs() < 1e-9);
        // 한계를 넘는 목표는 읽을 때 거른다
        let error = Script::parse(&text.replace("118.0", "118.1"), &settings).unwrap_err();
        assert!(error.contains("소프트 한계"), "{error}");
    }

    #[test]
    fn a_move_cut_short_by_a_hot_servo_ends_the_script() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 60.0 }\n\
                    [[steps]]\nmove = { j3 = 0.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let hot = settings.run_loop.temperature_rest as i32 + 1;
        // 움직이기는 판단 창이 찬 1초 뒤에 시작한다
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |run, now| {
            if now > 1.5 {
                run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, hot);
            }
        });
        assert!(
            matches!(&status, Status::Stopped(text)
                if text.contains("목표에 닿기 전에") && text.contains("쉬는 기준")),
            "{status:?}"
        );
        // 선 자리에서 버티고, 다음 단계(0°로 움직이기)는 하지 않았다
        assert_eq!(run.mode(), &Mode::Holding);
        let stopped = run.targets()[0];
        assert!(
            stopped > 0.1 && stopped < 60f64.to_radians() - 0.1,
            "{stopped}"
        );
    }

    #[test]
    fn holding_ends_early_when_the_servo_gets_warm() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nhold_s = 600\n[[steps]]\nmove = { j3 = 10.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let warm = settings.run_loop.temperature_warn as i32;
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
            if now > 2.0 {
                run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, warm);
            }
        });
        assert_eq!(status, Status::Done);
        assert!(
            keys.said
                .iter()
                .any(|line| line.contains("알림 기준") && line.contains("버티기를 끝낸다"))
        );
        // 버티기를 끝내고 다음 단계(움직이기)를 했다
        assert!((run.targets()[0] - 10f64.to_radians()).abs() < 1e-9);
    }

    /// 식히기 (0042): 가장 뜨거운 서보가 정한 온도 아래면 바로 넘어가고, 아니면 식을 때까지 버틴 뒤 다음 단계로 간다.
    /// 뜨거울 때 돌아갈 곳이 있어도 식히기에서는 건너뛰지 않는다.
    #[test]
    fn cooling_waits_until_the_hottest_servo_is_below_the_limit() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\ncool_c = 40\n\
                    [[steps]]\nmove = { j3 = 10.0 }\n\
                    [[steps]]\ncool_c = 40\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nmove = { j3 = 5.0 }\nhot_return = true\n";
        let script = Script::parse(text, &settings).unwrap();
        assert!(
            script.describe().contains("식히기"),
            "{}",
            script.describe()
        );
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let warn = settings.run_loop.temperature_warn as i32;
        // 10°로 움직이는 동안 알림 기준만큼 데워지고, 10°에 닿은 뒤 30초에 39°C로 식는다
        let mut reached: Option<f64> = None;
        let mut left: Option<f64> = None;
        let mut peak = 0.0_f64;
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
            let at = run.targets()[0];
            if reached.is_none() && (at - 10f64.to_radians()).abs() < 1e-9 {
                reached = Some(now);
            }
            if reached.is_some() && left.is_none() && at > 10f64.to_radians() + 1e-6 {
                left = Some(now);
            }
            peak = peak.max(at);
            let temperature = match reached {
                Some(t) if now >= t + 30.0 => 39,
                _ if at > 1e-6 => warn,
                _ => 30,
            };
            run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, temperature);
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        let said = |part: &str| keys.said.iter().any(|line| line.contains(part));
        assert!(said("식히지 않고 넘어간다"), "{:?}", keys.said);
        assert!(said("식었다"), "{:?}", keys.said);
        assert!(!said("돌아간다"), "{:?}", keys.said);
        let (reached, left) = (reached.unwrap(), left.unwrap());
        assert!(left > reached + 30.0, "{reached} → {left}");
        assert!(
            (peak - 20f64.to_radians()).abs() < 1e-9,
            "{}",
            peak.to_degrees()
        );
        assert!((run.targets()[0] - 5f64.to_radians()).abs() < 1e-9);
    }

    /// 더 식지 않으면 [`COOL_PLATEAU_S`] 뒤에 그 온도에서 이어 간다: 토크를 켜고 버티는 서보는 정한 온도까지 식지 않을
    /// 수 있다. 식히는 동안 온도를 알린다.
    #[test]
    fn cooling_moves_on_when_the_servo_stops_cooling() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\ncool_c = 40\n\
                    [[steps]]\nmove = { j3 = 10.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        // 42°C에서 20초에 41°C로 한 번 식은 뒤 더 식지 않는다
        let mut moved: Option<f64> = None;
        let status = drive(&mut run, &mut runner, &mut keys, 40_000, |run, now| {
            let temperature = if now < 20.0 { 42 } else { 41 };
            run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, temperature);
            if moved.is_none() && run.targets()[0] > 1e-6 {
                moved = Some(now);
            }
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        let moved = moved.unwrap();
        assert!(
            moved > 20.0 + COOL_PLATEAU_S && moved < 20.0 + COOL_PLATEAU_S + 2.0,
            "{moved}"
        );
        assert!(keys.said.iter().any(|line| line.contains("식히는 중")));
        assert!(keys.said.iter().any(|line| line.contains("더 식지 않아")));
    }

    /// 식히기 (2026-12-04, 0032의 온도): 쉬는 자세에 앉아 있으면 토크를 끄고 식힌다. 식으면 다시 켜고, 끈 동안
    /// 늘어진 손목을 끄기 전 자리로 되돌린 뒤 다음 단계로 간다.
    #[test]
    fn cooling_at_rest_turns_the_torque_off_and_returns_after() {
        let settings = arm_settings();
        let text =
            format!("{ARM_SCRIPT}[[steps]]\ncool_c = 40\n[[steps]]\nmove = \"rest_above\"\n");
        let mut runner = arm_runner(&text, &settings);
        let mut run = arm_loop(&settings);
        let mut keys = Keys::default();
        let mut off_at: Option<f64> = None;
        let mut on_again = false;
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
            if off_at.is_none() && all_torque(run, false) {
                off_at = Some(now);
                assert_eq!(run.mode(), &Mode::Cooling);
                // 끈 동안 J4가 1°쯤(11칸) 늘어진다
                let j4 = &mut run.joints_for_test().wire().servos[3];
                let at = j4.get(reg::PRESENT_POSITION);
                j4.set(reg::PRESENT_POSITION, at + 11);
            }
            if off_at.is_some() && all_torque(run, true) {
                on_again = true;
            }
            // 45°C에서 시작해 토크를 끈 20초 뒤 39°C로 식는다
            let temperature = match off_at {
                Some(t) if now >= t + 20.0 => 39,
                _ => 45,
            };
            for servo in &mut run.joints_for_test().wire().servos {
                servo.set(reg::PRESENT_TEMPERATURE, temperature);
            }
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        assert!(off_at.is_some() && on_again, "{:?}", keys.said);
        let said = |part: &str| keys.said.iter().any(|line| line.contains(part));
        assert!(said("토크를 끄고 40°C 아래로 식힌다"), "{:?}", keys.said);
        assert!(said("식었다"), "{:?}", keys.said);
        assert!(
            said("끄기 전 자리로 돌아간다 (가장 많이 움직인 j4 1.0°)"),
            "{:?}",
            keys.said
        );
        // 되돌아간 뒤 다음 단계(쉬는 자세 위)까지 갔다
        assert_eq!(run.mode(), &Mode::Holding);
        for (k, (now, want)) in run.targets().iter().zip(ABOVE).enumerate() {
            assert!(
                (now - want.to_radians()).abs() < 1e-9,
                "j{} {:?}",
                k + 1,
                degrees(run.targets())
            );
        }
        assert!(all_torque(&mut run, true));
    }

    /// 쉬는 자세에 앉지 않았으면 토크를 켠 채 식힌다. 앉아서 식히던 중에 사람이 끝내면 앉은 채 꺼진 대로 둔다.
    #[test]
    fn cooling_keeps_the_torque_on_off_the_rest_and_off_when_stopped() {
        let settings = arm_settings();
        let hot = |run: &mut RunLoop<Bus<FakePort>>, _: f64| {
            for servo in &mut run.joints_for_test().wire().servos {
                servo.set(reg::PRESENT_TEMPERATURE, 45);
            }
        };
        // 쉬는 자세 위에서 식히기: 토크를 켠 채 버틴다
        let text =
            format!("{ARM_SCRIPT}[[steps]]\nmove = \"rest_above\"\n[[steps]]\ncool_c = 40\n");
        let mut runner = arm_runner(&text, &settings);
        let mut run = arm_loop(&settings);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 2_000, hot);
        assert_eq!(status, Status::Running);
        assert!(
            keys.said
                .iter()
                .any(|line| line.contains("토크를 켠 채 버티며")),
            "{:?}",
            keys.said
        );
        assert!(all_torque(&mut run, true));
        // 쉬는 자세에서 식히다 Enter: 토크를 끈 채 순서를 끝낸다 (실행 명령은 토크를 껐다고 본다)
        let text = format!("{ARM_SCRIPT}[[steps]]\ncool_c = 40\n");
        let mut runner = arm_runner(&text, &settings);
        let mut run = arm_loop(&settings);
        let mut keys = Keys {
            presses: vec![false, false, true],
            ..Default::default()
        };
        let status = drive(&mut run, &mut runner, &mut keys, 2_000, hot);
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("사람이 멈췄다")),
            "{status:?}"
        );
        assert_eq!(run.mode(), &Mode::Cooling);
        assert!(all_torque(&mut run, false));
    }

    /// 토크를 끈 동안 시작 자세에서 받는 차이보다 크게 움직였으면(사람이 옮겼을 수 있다) 돌아가지 않고 순서를 끝낸다.
    /// 팔은 다시 켠 그 자리에서 버틴다.
    #[test]
    fn cooling_ends_the_script_when_the_arm_moved_while_off() {
        let settings = arm_settings();
        let text =
            format!("{ARM_SCRIPT}[[steps]]\ncool_c = 40\n[[steps]]\nmove = \"rest_above\"\n");
        let mut runner = arm_runner(&text, &settings);
        let mut run = arm_loop(&settings);
        let mut keys = Keys::default();
        let mut off_at: Option<f64> = None;
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
            if off_at.is_none() && all_torque(run, false) {
                off_at = Some(now);
                // J1을 손으로 7°(80칸) 돌렸다
                let j1 = &mut run.joints_for_test().wire().servos[0];
                let at = j1.get(reg::PRESENT_POSITION);
                j1.set(reg::PRESENT_POSITION, at + 80);
            }
            let temperature = match off_at {
                Some(t) if now >= t + 5.0 => 39,
                _ => 45,
            };
            for servo in &mut run.joints_for_test().wire().servos {
                servo.set(reg::PRESENT_TEMPERATURE, temperature);
            }
        });
        assert!(
            matches!(&status, Status::Stopped(text)
                if text.contains("토크를 끈 동안 j1가 7.0° 움직여")),
            "{status:?}"
        );
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(all_torque(&mut run, true));
        assert!((run.targets()[0].to_degrees() - 80.0 * RAD_PER_STEP.to_degrees()).abs() < 1e-6);
    }

    /// 쉬러 가는 순서(`cooling = true`)는 서보가 쉬는 기준을 넘어 선 뒤에도 돌고, 가는 동안 뜨거워져도 서지 않는다.
    /// 표시가 없는 같은 순서는 뜨거운 서보로는 움직이지 않는다.
    #[test]
    fn a_cooling_script_goes_to_rest_while_the_servos_are_hot() {
        let settings = arm_settings();
        let hot = settings.run_loop.temperature_rest as i32 + 2;
        let steps = "[[steps]]\nmove = \"rest_above\"\n[[steps]]\nmove = \"rest\"\n[[steps]]\nrelease = true\n";
        let cooling = format!("{ARM_SCRIPT}cooling = true\n{steps}");
        assert!(
            Script::parse(&cooling, &settings)
                .unwrap()
                .describe()
                .contains("쉬러 가는 순서"),
        );
        // 처음부터 뜨겁거나, 쉬는 자세 위로 가는 동안 뜨거워진다
        for heat_from in [0.0, 1.3] {
            let mut runner = arm_runner(&cooling, &settings);
            let mut run = arm_loop(&settings);
            let mut keys = Keys::default();
            let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
                let temperature = if now >= heat_from { hot } else { 30 };
                for servo in &mut run.joints_for_test().wire().servos {
                    servo.set(reg::PRESENT_TEMPERATURE, temperature);
                }
            });
            assert_eq!(status, Status::Done, "{heat_from}: {:?}", keys.said);
            assert!(runner.released());
            assert!(run.resting().is_some(), "{heat_from}: 뜨거운 줄은 안다");
        }
        let plain = format!("{ARM_SCRIPT}{steps}");
        let mut runner = arm_runner(&plain, &settings);
        let mut run = arm_loop(&settings);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, _| {
            for servo in &mut run.joints_for_test().wire().servos {
                servo.set(reg::PRESENT_TEMPERATURE, hot);
            }
        });
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("뜨거워 쉬는 중")),
            "{status:?}"
        );
    }

    #[test]
    fn a_cooling_script_only_goes_to_rest() {
        let settings = arm_settings();
        let cases = [
            (
                "name = \"t\"\njoints = [\"j3\"]\ncooling = true\n[[steps]]\nmove = { j3 = 60.0 }\n".to_owned(),
                "여섯을 다 켠다",
            ),
            (
                format!("{ARM_SCRIPT}cooling = true\n[[steps]]\nmove = \"rest\"\n[[steps]]\nhold_s = 5\n"),
                "move, pause, release만",
            ),
            (
                format!("{ARM_SCRIPT}cooling = true\n[[steps]]\nmove = \"rest\"\n[[steps]]\nmove = \"rest_above\"\n"),
                "마지막 move가 쉬는 자세",
            ),
            (
                format!("{ARM_SCRIPT}cooling = true\n[[steps]]\nmove = \"rest\"\nhot_return = true\n"),
                "hot_return",
            ),
            (
                format!("{ARM_SCRIPT}cooling = false\n[[steps]]\nmove = \"rest\"\n"),
                "true만",
            ),
        ];
        for (text, expected) in cases {
            let error = Script::parse(&text, &settings).unwrap_err();
            assert!(error.contains(expected), "{expected}: {error}");
        }
        let good = format!(
            "{ARM_SCRIPT}cooling = true\n[[steps]]\nmove = \"rest_above\"\n[[steps]]\nmove = \"rest\"\n\
             [[steps]]\npause = \"앉았으면\"\n[[steps]]\nrelease = true\n"
        );
        assert!(Script::parse(&good, &settings).unwrap().cooling);
    }

    /// 토크 끄기만 있는 순서는 그리퍼를 실행 루프에 넣지 않는다 (보호가 걸렸거나 떼어 낸 그리퍼로도 돈다). 끝의
    /// 토크 끄기가 실행 루프 밖의 그리퍼에도 끄라고 보내는 것은 실행 명령이 맡는다 (`releases`).
    #[test]
    fn release_alone_keeps_the_gripper_out_of_the_loop() {
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nmove = { j3 = 10.0 }\n\
                    [[steps]]\nrelease = true\n";
        let script = Script::parse(text, &full_settings()).unwrap();
        assert!(!script.uses_gripper());
        assert!(script.releases());
        assert!(
            script.describe().contains("토크 끄기: 모든 관절과 그리퍼"),
            "{}",
            script.describe()
        );
        let no_release = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nmove = { j3 = 10.0 }\n";
        assert!(
            !Script::parse(no_release, &full_settings())
                .unwrap()
                .releases()
        );
    }

    #[test]
    fn cool_c_is_below_the_warning_temperature_and_alone_in_its_step() {
        let settings = settings();
        let warn = settings.run_loop.temperature_warn;
        let text = format!("name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ncool_c = {warn}\n");
        let error = Script::parse(&text, &settings).unwrap_err();
        assert!(error.contains("cool_c는"), "{error}");
        let both = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ncool_c = 40\nhold_s = 1\n";
        let error = Script::parse(both, &settings).unwrap_err();
        assert!(error.contains("하나만"), "{error}");
    }

    #[test]
    fn a_warm_servo_skips_to_the_hot_return_step() {
        let settings = settings();
        // 20°에서 버티다 뜨거워지면 40°로 가지 않고, 돌아갈 곳(5°)으로 간 뒤 남은 순서를 한다
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nhold_s = 600\n\
                    [[steps]]\nmove = { j3 = 40.0 }\n\
                    [[steps]]\nhold_s = 600\n\
                    [[steps]]\nmove = { j3 = 5.0 }\nhot_return = true\n\
                    [[steps]]\nhold_s = 1\n";
        let script = Script::parse(text, &settings).unwrap();
        assert_eq!(script.hot_return, Some(4));
        assert!(script.describe().contains("뜨거우면 여기로"));
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let warm = settings.run_loop.temperature_warn as i32;
        let mut peak = 0.0_f64;
        let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
            if now > 3.0 {
                run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, warm);
            }
            peak = peak.max(run.targets()[0]);
        });
        assert_eq!(status, Status::Done);
        assert!(
            keys.said
                .iter()
                .any(|line| line.contains("5번째 단계로 돌아간다")),
            "{:?}",
            keys.said
        );
        assert!(peak < 20f64.to_radians() + 1e-9, "{}", peak.to_degrees());
        assert!((run.targets()[0] - 5f64.to_radians()).abs() < 1e-9);
    }

    #[test]
    fn a_script_with_a_hot_return_does_not_start_hot() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nhold_s = 600\n\
                    [[steps]]\nmove = { j3 = 5.0 }\nhot_return = true\n";
        let script = Script::parse(text, &settings).unwrap();
        // 실행 루프를 세울 때부터 뜨겁다 (판단 창이 찬 뒤에 보고 시작하지 않는다)
        let warm = settings.run_loop.temperature_warn as i32;
        let mut run = run_loop_reading(&settings, |fake| fake.set(reg::PRESENT_TEMPERATURE, warm));
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 2000, |_, _| {});
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("시작하지 않는다")),
            "{status:?}"
        );
        assert!(run.targets()[0].abs() < 1e-9, "움직이지 않았다");
    }

    /// 토크를 켜며 처음 읽은 온도가 튀어도 순서는 시작한다 (2026-11-28 처음 전원: 처음 읽은 J6이 45°C로 튀어
    /// 어깨 버티기가 시작하지 않았다). 실행 루프가 온도를 판단할 수 있을 때(판단 창이 찬 뒤)까지 움직이지 않는다.
    #[test]
    fn a_jumped_first_reading_does_not_keep_a_script_from_starting() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nhold_s = 1\n\
                    [[steps]]\nmove = { j3 = 5.0 }\nhot_return = true\n";
        let script = Script::parse(text, &settings).unwrap();
        let jumped = settings.run_loop.temperature_rest as i32 + 20;
        let mut run =
            run_loop_reading(&settings, |fake| fake.set(reg::PRESENT_TEMPERATURE, jumped));
        run.joints_for_test().wire().servos[0].set(reg::PRESENT_TEMPERATURE, 30);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let mut moved_unsettled = false;
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |run, _| {
            moved_unsettled |= !run.settled() && run.targets()[0].abs() > 1e-9;
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        assert!(!moved_unsettled, "판단 창이 차기 전에 움직였다");
        assert!((run.targets()[0] - 5f64.to_radians()).abs() < 1e-9);
    }

    /// 계산 스레드로 궤적을 계산해도 순서가 같게 돈다: 결과가 올 때까지 팔은 버티고, 온 뒤에 움직인다.
    #[test]
    fn a_script_runs_with_the_planner_thread() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nmove = { j3 = -10.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::with_planner_thread(script, &settings.run_loop, DT).unwrap();
        let mut keys = Keys::default();
        let mut peak = 0.0_f64;
        // 가짜 박자는 실제 시간보다 훨씬 빨리 돌아, 계산을 기다리는 박자 수가 그때마다 다르다
        let status = drive(&mut run, &mut runner, &mut keys, 1_000_000, |run, _| {
            peak = peak.max(run.targets()[0]);
            std::thread::yield_now();
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        assert!((peak - 20f64.to_radians()).abs() < 1e-9, "{peak}");
        assert!((run.targets()[0] - (-10f64).to_radians()).abs() < 1e-9);
        let moves = keys
            .said
            .iter()
            .filter(|line| line.contains("움직인다"))
            .count();
        assert_eq!(moves, 2, "{:?}", keys.said);
    }

    /// 움직이기마다 빠르기를 줄 수 있다 (0042의 떨림 재기: 한 순서에서 7.5°/s와 15°/s로 오간다). 적지 않은
    /// 움직이기는 순서의 빠르기다.
    #[test]
    fn a_move_step_can_have_its_own_speed() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\nspeed_percent = 50\n\
                    [[steps]]\nmove = { j3 = 20.0 }\n\
                    [[steps]]\nmove = { j3 = 0.0 }\nspeed_percent = 25\n";
        let script = Script::parse(text, &settings).unwrap();
        let speeds: Vec<f64> = script
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Move { speed, .. } => Some(*speed),
                _ => None,
            })
            .collect();
        assert_eq!(speeds, [0.5, 0.25]);
        let description = script.describe();
        assert!(
            description.contains("j3 0.0° (속도 25%)") && !description.contains("(속도 50%)"),
            "{description}"
        );
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let mut fastest = [0.0_f64; 2];
        let mut last = 0.0;
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |run, _| {
            let now = run.targets()[0];
            let speed = (now - last).abs() / DT;
            fastest[usize::from(now < last)] = fastest[usize::from(now < last)].max(speed);
            last = now;
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        // 오를 때는 한계(시험값 30°/s)의 50%, 내릴 때는 25%
        let limit = settings.run_loop.max_speed;
        assert!((fastest[0] - limit * 0.5).abs() < 1e-6, "{fastest:?}");
        assert!((fastest[1] - limit * 0.25).abs() < 1e-6, "{fastest:?}");
        // move 단계에만, 0보다 크고 100 이하
        let parse = |steps: &str| {
            Script::parse(
                &format!("name = \"t\"\njoints = [\"j3\"]\n{steps}"),
                &settings,
            )
        };
        let error = parse("[[steps]]\nhold_s = 1\nspeed_percent = 50\n").unwrap_err();
        assert!(error.contains("move 단계에만"), "{error}");
        for wrong in ["0", "150"] {
            let error = parse(&format!(
                "[[steps]]\nmove = {{ j3 = 1.0 }}\nspeed_percent = {wrong}\n"
            ))
            .unwrap_err();
            assert!(error.contains("0보다 크고 100 이하"), "{error}");
        }
    }

    #[test]
    fn hot_return_marks_one_move_step() {
        let settings = settings();
        let parse = |steps: &str| {
            Script::parse(
                &format!("name = \"t\"\njoints = [\"j3\"]\n{steps}"),
                &settings,
            )
        };
        let error = parse("[[steps]]\nhold_s = 1\nhot_return = true\n").unwrap_err();
        assert!(error.contains("move 단계에만"), "{error}");
        let error = parse(
            "[[steps]]\nmove = { j3 = 1.0 }\nhot_return = true\n\
             [[steps]]\nmove = { j3 = 2.0 }\nhot_return = true\n",
        )
        .unwrap_err();
        assert!(error.contains("한 단계에만"), "{error}");
        let error = parse("[[steps]]\nmove = { j3 = 1.0 }\nhot_return = false\n").unwrap_err();
        assert!(error.contains("true만"), "{error}");
    }

    #[test]
    fn named_poses_and_the_start_pose_are_read() {
        let settings = full_settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\nstart = \"rest\"\nstart_tolerance_deg = 8\n\
                    [[steps]]\nmove = { j3 = 40.0 }\n[[steps]]\nmove = \"rest\"\n[[steps]]\ngrip = 30\n";
        let script = Script::parse(text, &settings).unwrap();
        let start = script.start.as_ref().unwrap();
        assert!((start.angles[0] - 20f64.to_radians()).abs() < 1e-12);
        assert!((start.tolerance - 8f64.to_radians()).abs() < 1e-12);
        assert_eq!(
            script.steps[1],
            Step::Move {
                targets: vec![(0, 20f64.to_radians())],
                speed: 1.0
            }
        );
        assert_eq!(script.steps[2], Step::Grip(30.0));
        assert!(script.uses_gripper());
        let description = script.describe();
        assert!(
            description.contains("시작 자세: j3 20.0° (±8°)"),
            "{description}"
        );
        assert!(
            description.contains("그리퍼: 열림 폭 30 mm"),
            "{description}"
        );
        // 없는 자세, 표의 빠진 관절, 그리퍼 범위, start 없는 받는 차이
        let bad = "name = \"t\"\njoints = [\"j3\"]\nstart = \"nowhere\"\n\
                   [[steps]]\nmove = \"home\"\n[[steps]]\ngrip = 70\n";
        let error = Script::parse(bad, &settings).unwrap_err();
        for expected in [
            "start: 로봇 설정에 없는 자세다: nowhere",
            "1번째 단계: 로봇 설정에 없는 자세다: home",
            "grip은 열림 폭 0~60 mm다: 70",
        ] {
            assert!(error.contains(expected), "{expected}: {error}");
        }
        let error = Script::parse(
            "name = \"t\"\njoints = [\"j3\"]\nstart_tolerance_deg = 3\n",
            &settings,
        )
        .unwrap_err();
        assert!(error.contains("start가 있을 때만"), "{error}");
        // 그리퍼가 없는 로봇 설정
        let without = Settings::parse(&calibrated_j3()).unwrap();
        let error = Script::parse(
            "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ngrip = 10\n",
            &without,
        )
        .unwrap_err();
        assert!(error.contains("로봇 설정에 그리퍼가 없다"), "{error}");
    }

    #[test]
    fn a_script_does_not_move_away_from_another_pose_than_its_start() {
        let settings = full_settings();
        // 가짜 서보는 0°에 있다. 시작 자세 rest의 j3는 20°라 받는 차이 5°를 넘는다
        let text =
            "name = \"t\"\njoints = [\"j3\"]\nstart = \"rest\"\n[[steps]]\nmove = { j3 = 40.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 300, |_, _| {});
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("시작 자세") && text.contains("j3 0.0°")),
            "{status:?}"
        );
        assert!(run.targets()[0].abs() < 1e-9, "움직이지 않았다");
        // 받는 차이 안이면 움직인다
        let text = "name = \"t\"\njoints = [\"j3\"]\nstart = { j3 = 3.0 }\n[[steps]]\nmove = { j3 = 10.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 5000, |_, _| {});
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        assert!(
            keys.said
                .iter()
                .any(|line| line.contains("시작 자세를 확인했다"))
        );
    }

    #[test]
    fn grip_steps_wait_until_the_gripper_reaches_or_grasps() {
        let settings = full_settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\ngrip = 30\n[[steps]]\ngrip = 0\n\
                    [[steps]]\nmove = { j3 = 10.0 }\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop_with_gripper(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        // 30 mm까지 벌린 뒤(20 mm/s로 1.5 s) 닫는 길에 0.5 s쯤 가서 손가락이 짐에 닿는다
        let mut closing_since = None;
        let mut last_width = 0.0;
        let status = drive(&mut run, &mut runner, &mut keys, 2000, |run, now| {
            if let Some((width, _)) = run.gripper() {
                if width < last_width - 1e-6 && closing_since.is_none() {
                    closing_since = Some(now);
                }
                last_width = width;
            }
            if closing_since.is_some_and(|since| now > since + 0.5) {
                run.joints_for_test().wire().servos[1].held = true;
            }
        });
        assert_eq!(status, Status::Done, "{:?}", keys.said);
        let reached = keys
            .said
            .iter()
            .find(|line| line.contains("닿았다"))
            .unwrap();
        assert!(reached.contains("30."), "{reached}");
        let grasped = keys
            .said
            .iter()
            .find(|line| line.contains("잡았다"))
            .unwrap();
        assert!(
            grasped.contains("열림 폭 1") || grasped.contains("열림 폭 2"),
            "{grasped}"
        );
        // 잡은 뒤 팔이 움직였다
        assert!((run.targets()[0] - 10f64.to_radians()).abs() < 1e-9);
    }

    #[test]
    fn a_fault_ends_the_script() {
        let settings = settings();
        let text = "name = \"t\"\njoints = [\"j3\"]\n[[steps]]\nhold_s = 600\n";
        let script = Script::parse(text, &settings).unwrap();
        let mut run = run_loop(&settings);
        let mut runner = Runner::new(script, &settings.run_loop, DT);
        let mut keys = Keys::default();
        let status = drive(&mut run, &mut runner, &mut keys, 1000, |run, now| {
            if now > 0.5 {
                run.joints_for_test().wire().servos[0].overload();
            }
        });
        assert!(
            matches!(&status, Status::Stopped(text) if text.contains("고장")),
            "{status:?}"
        );
    }

    /// 시험 값(게인)을 쓴 채 식히기 단계가 토크를 꺼도 다시 켠다 (2026-12-04 검토): 켜기 전 점검은 이 관절 층이
    /// 잠근 채 써 둔 값을 로봇 설정과 다르다고 막지 않는다. 그 값도 로봇 설정도 아닌 값이면 켜지 않는다.
    #[test]
    fn cooling_with_the_torque_off_turns_on_again_with_trial_gains_written() {
        let settings = arm_settings();
        let script = |trial: &str| {
            format!(
                "{ARM_SCRIPT}[[steps]]\ntrial = [\"{trial}\"]\n[[steps]]\ncool_c = 40\n[[steps]]\nmove = \"rest_above\"\n"
            )
        };
        for (trial, tampered) in [
            ("j1:d_gain=64", false),
            ("j1:p_gain=24", false),
            ("j1:d_gain=64", true),
        ] {
            let mut runner = arm_runner(&script(trial), &settings);
            let mut run = arm_loop(&settings);
            let mut keys = Keys::default();
            let mut off_at: Option<f64> = None;
            let status = drive(&mut run, &mut runner, &mut keys, 20_000, |run, now| {
                if off_at.is_none() && all_torque(run, false) {
                    off_at = Some(now);
                    if tampered {
                        // 끈 동안 누가 다른 값을 썼다 (시험 값 64도, 로봇 설정의 32도 아니다)
                        run.joints_for_test().wire().servos[0].set(reg::D_GAIN, 80);
                    }
                }
                let temperature = match off_at {
                    Some(t) if now >= t + 5.0 => 39,
                    _ => 45,
                };
                for servo in &mut run.joints_for_test().wire().servos {
                    servo.set(reg::PRESENT_TEMPERATURE, temperature);
                }
            });
            if tampered {
                assert!(
                    matches!(&status, Status::Stopped(text)
                        if text.contains("토크를 다시 켜지 못했다") && text.contains("d_gain 80")),
                    "{trial}: {status:?}"
                );
                assert!(all_torque(&mut run, false), "{trial}: 하나도 켜지 않는다");
            } else {
                assert_eq!(status, Status::Done, "{trial}: {:?}", keys.said);
                assert!(all_torque(&mut run, true), "{trial}");
            }
        }
    }
}
