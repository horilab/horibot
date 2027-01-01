//! 시험 값 (docs/decisions/0042): 실행 명령의 `--trial`로 이번 실행에만 서보 게인, 서보 안 가속 상한, 실행 루프의
//! 처짐 보정 이득을 바꿔 보고, 순서가 끝나면 되돌린다. 떨림과 처짐을 줄일 설정을 다 만든 팔에서 재서 고르는 데 쓴다.
//!
//! `--trial [<관절>[,<관절>…]:]<이름>=<값>`을 여러 번 준다. 관절을 적지 않으면 순서의 모든 팔 관절이다 (그리퍼는
//! 바꾸지 않는다). 예: `--trial j2,j3:p_gain=48 --trial acceleration=0`.
//!
//! | 이름 | 무엇 | 받는 값 |
//! |---|---|---|
//! | `p_gain` | 서보 게인 P(21) | 16 ~ 64 |
//! | `d_gain` | 서보 게인 D(22) | 32 ~ 254 |
//! | `i_gain` | 서보 게인 I(23) | 0 ~ 4 |
//! | `min_starting_torque` | 최소 기동 토크(24, 0.1 %): 차이가 불감대를 넘으면 적어도 이만큼 낸다 | 0 ~ 80 |
//! | `dead_zone_positive`, `dead_zone_negative` | 불감대(26, 27, 칸): 차이가 이 안이면 힘을 내지 않는다 | 0 ~ 3 |
//! | `acceleration` | 서보 안 가속 상한(41, 100 step/s²) | 0(서보의 최대), 또는 그 관절에 토크를 켤 때 쓰는 값([`Caps::with_limits`]) ~ 254 |
//! | `sag_gain_per_s` | 실행 루프의 처짐 보정 이득 [1/s] (관절을 적지 않는다) | 0 ~ 5 |
//! | `lead_s` | 실행 루프의 목표 앞당김 [s]: 궤적을 재생하는 동안 서보 목표를 궤적에서 이 시간 뒤의 자리로 쓴다. 모든 팔 관절이 빠르기와 상관없이 이 시간이다 (관절을 적지 않는다) | 0 ~ 0.3 |
//! | `sag_breakaway_deg_s` | 실행 루프의 출발 밀어 주기 [°/s]: 움직이기 시작한 관절이 목표를 따라오지 못하면 보정을 그쪽으로 움직여 섰을 때의 보정까지 이 빠르기로 옮긴다. 0이면 끈다 (관절을 적지 않는다) | 0 ~ 30 |
//! | `max_speed_deg_s`, `max_acceleration_deg_s2`, `max_jerk_deg_s3` | 관절의 이동 한계 (0032의 관절마다 이동 한계, 로봇 설정 `[joints.<이름>]`의 키와 같다) | 0 초과 ~ 45, 90, 450 |
//! | `lead_fast_s` | 관절의 빠를 때 목표 앞당김 [s] (로봇 설정의 키와 같다) | 0 ~ 0.3 |
//! | `lead_slow_deg_s` | 앞당김이 `lead_s`인 빠르기의 위 끝 [°/s] (로봇 설정 `[run_loop]`의 키와 같다, 관절을 적지 않는다) | 0 초과 ~ 30 |
//!
//! 이동 한계와 앞당김(아래 넷)은 실행 명령의 `--trial`로만 받는다: 이번 실행의 로봇 설정에 넣고 순서를 그 한계로
//! 계획한다 ([`Trials::settings`]). 순서의 trial 단계에서는 받지 않는다 (순서는 처음에 한계를 정해 계획한다). 이동
//! 확인 판(0032)에서 고른 값을 실물 설정을 바꾸지 않고 한 번 돌려 보는 데 쓴다. 받는 가장 큰 값은 그 판의 고른 값
//! (J4 45°/s, 90°/s², 450°/s³)이다: 그 위의 부하와 따라오기는 재지 않았다.
//!
//! - 받는 범위는 0042의 재는 순서(P 32 → 48 → 64, D 32 → 64 → 96, I 게인 둘쯤, 처짐 보정 이득 셋쯤)를 덮는 만큼이다.
//!   팔을 망가뜨리지 않으려고 좁게 둔다: P를 크게 올리면 버틸 때 흔들리고(헌팅) 서보가 뜨거워질 수 있고, 낮추면 짐을 못
//!   버틴다. D는 지금 값(32) 밑으로 내리지 않는다: 흔들림을 잡는 몫이라 낮추면 흔들리기 쉬워진다. 96은 아주 느린
//!   움직임의 섰다 뛰기를 견주려고 넓혔다 (J1 P 32에서 D 64가 섰다 뛰기를 반으로 줄였다, 0042). 254(레지스터의 끝)는
//!   J1의 D 96 위를 재려고 넓혔다 (0042의 J1 D 96 위 재기). 높은 D에서 서보가 울리거나 뜨거워지는지는 재지 않아서,
//!   그 순서는 사람이 곁에서 보다가 B로 세운다. I 게인은 메모리 표에 크기의 단위가 없어 1부터 올린다. 가속 상한을
//!   토크를 켤 때 쓰는 값보다 낮추면 서보가 궤적을 늦게 따라가서 받지 않는다. 최소 기동 토크는 정지 마찰을 넘는 데
//!   드는 출력(J1 약 7 %, 2026-11-28 처음 전원)을 조금 넘는 8 %까지만 받는다: 크면 1칸 차이에도 툭툭 친다. 불감대는
//!   3칸(0.26°)까지다: 크면 그만큼 덜 맞춰 선다. 넓힐 때는 0042와 같이 고친다.
//! - 게인은 토크를 켜고 지금 자리를 붙잡은 뒤 잠근 채 쓴다 (바로 듣고, 서보 전원을 끄면 사라진다, 0024). 토크를 켤
//!   때 서보의 EEPROM 값을 로봇 설정(값 적용의 목표)과 견주므로([`Joints::enable`]) 먼저 쓰면 켜지 않는다. 가속
//!   상한은 토크를 켤 때 쓰는 값 위에 쓴다.
//! - 순서가 끝나면(마쳤거나, 사람이 세웠거나, 고장) 쓰기 전에 읽은 값으로 되돌린다: 다음 실행이 시험 값을 물려받지
//!   않고, 버틸 때 흔들리면 B로 세워 처음 값으로 돌아간다. 프로그램이 죽어 되돌리지 못하면, 다음 실행은 토크를 켤 때
//!   서보의 EEPROM 값이 로봇 설정과 다르다며 켜지 않는다: 팔을 받치고 서보 전원을 껐다 켠다.
//! - 쓴 값과 쓰기 전 값, 되돌렸는지는 실행 기록(meta.json)의 `trial`에, 모든 서보의 게인과 가속 상한은 `servo_values`에
//!   남는다.

use horibot_servo::feetech::ServoBus;
use horibot_servo::feetech::registers::{self as reg, Register};
use serde_json::{Map, Value, json};

use crate::joints::Caps;
#[cfg(doc)]
use crate::joints::Joints;
use crate::runloop::RunLoop;
use crate::settings::{JointLimits, MAX_LEAD_S, MAX_SAG_BREAKAWAY_DEG_S, Settings};

/// 서보 게인과 마찰 설정의 받는 범위: (레지스터, 가장 작은 값, 가장 큰 값). 이름은 레지스터 이름이다
pub(crate) const GAINS: [(Register, i32, i32); 6] = [
    (reg::P_GAIN, 16, 64),
    (reg::D_GAIN, 32, 254),
    (reg::I_GAIN, 0, 4),
    (reg::MIN_STARTING_TORQUE, 0, 80),
    (reg::DEAD_ZONE_POSITIVE, 0, 3),
    (reg::DEAD_ZONE_NEGATIVE, 0, 3),
];
/// 처짐 보정 이득의 가장 큰 값 [1/s]: 시간 상수 0.2초(박자 20개). 처짐 보정은 서보 바깥의 느린 고리라, 너무 빠르면
/// 서보와 맞물려 흔들릴 수 있다
const MAX_SAG_GAIN: f64 = 5.0;
/// 처짐 보정 이득의 이름 (로봇 설정의 키와 같다)
const SAG_GAIN: &str = "sag_gain_per_s";
/// 목표 앞당김의 이름 (로봇 설정의 키와 같다). 받는 범위는 [`MAX_LEAD_S`]까지다
const LEAD: &str = "lead_s";
/// 출발 밀어 주기의 이름 (로봇 설정의 키와 같다). 받는 범위는 [`MAX_SAG_BREAKAWAY_DEG_S`]까지다
const BREAKAWAY: &str = "sag_breakaway_deg_s";
/// 관절의 이동 한계: 이름(로봇 설정의 키와 같다)과 받는 가장 큰 값 (모듈 설명)
const SPEED: (&str, f64) = ("max_speed_deg_s", 45.0);
const ACCELERATION: (&str, f64) = ("max_acceleration_deg_s2", 90.0);
const JERK: (&str, f64) = ("max_jerk_deg_s3", 450.0);
/// 관절의 빠를 때 목표 앞당김 (로봇 설정의 키와 같다). 받는 범위는 [`MAX_LEAD_S`]까지다
const LEAD_FAST: &str = "lead_fast_s";
/// 앞당김이 `lead_s`인 빠르기의 위 끝 (로봇 설정 `[run_loop]`의 키와 같다)과 받는 가장 큰 값
const LEAD_SLOW: (&str, f64) = ("lead_slow_deg_s", 30.0);
/// 실행 기록에 남기는 서보 값
const RECORDED: [Register; 7] = [
    reg::P_GAIN,
    reg::D_GAIN,
    reg::I_GAIN,
    reg::MIN_STARTING_TORQUE,
    reg::DEAD_ZONE_POSITIVE,
    reg::DEAD_ZONE_NEGATIVE,
    reg::ACCELERATION,
];

/// 서보 하나에 쓸 시험 값.
#[derive(Debug, Clone, PartialEq)]
pub struct ServoTrial {
    pub joint: &'static str,
    pub id: u8,
    pub values: Vec<(Register, i32)>,
}

/// 이번 실행에만 바꿀 값 (`--trial`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Trials {
    /// 서보마다 (관절 번호 순)
    pub servos: Vec<ServoTrial>,
    /// 실행 루프의 처짐 보정 이득 [1/s]
    pub sag_gain: Option<f64>,
    /// 실행 루프의 목표 앞당김 [s]
    pub lead: Option<f64>,
    /// 실행 루프의 출발 밀어 주기 [°/s]
    pub breakaway: Option<f64>,
    /// 관절마다 이동 한계와 빠를 때 앞당김 (관절 번호 순, 실행 명령의 `--trial`로만): 이번 실행의 로봇 설정에 넣는다
    /// ([`Trials::settings`])
    pub motion: Vec<(&'static str, JointLimits)>,
    /// 앞당김이 `lead_s`인 빠르기의 위 끝 [rad/s]
    pub lead_slow: Option<f64>,
}

/// 서보 값 하나의 이름과 받는 범위를 본다. 맞으면 레지스터를 낸다. 가속 상한은 0이나 1 ~ 254까지만 보고, 관절마다
/// 토크를 켤 때 쓰는 값보다 낮은지는 [`Trials::parse`]가 관절마다 본다.
fn servo_register(name: &str, value: i32) -> Result<Register, String> {
    if let Some(&(register, low, high)) = GAINS.iter().find(|(known, ..)| known.name == name) {
        return if (low..=high).contains(&value) {
            Ok(register)
        } else {
            Err(format!("{name}는 {low} ~ {high}다: {value}"))
        };
    }
    if name == reg::ACCELERATION.name {
        return if (0..=254).contains(&value) {
            Ok(reg::ACCELERATION)
        } else {
            Err(format!(
                "acceleration은 0(서보의 최대)이나 토크를 켤 때 쓰는 값 ~ 254다: {value}"
            ))
        };
    }
    Err(format!(
        "모르는 이름이다: {name} (p_gain, d_gain, i_gain, min_starting_torque, dead_zone_positive, \
         dead_zone_negative, acceleration, {SAG_GAIN}, {LEAD}, {BREAKAWAY}, {}, {}, {}, {LEAD_FAST}, {})",
        SPEED.0, ACCELERATION.0, JERK.0, LEAD_SLOW.0
    ))
}

/// 관절의 이동 한계 가운데 하나.
#[derive(Debug, Clone, Copy, PartialEq)]
enum MotionKey {
    Speed,
    Acceleration,
    Jerk,
    LeadFast,
}

impl MotionKey {
    fn of(name: &str) -> Option<Self> {
        match name {
            _ if name == SPEED.0 => Some(Self::Speed),
            _ if name == ACCELERATION.0 => Some(Self::Acceleration),
            _ if name == JERK.0 => Some(Self::Jerk),
            LEAD_FAST => Some(Self::LeadFast),
            _ => None,
        }
    }

    /// 받는 값이면 로봇 설정의 단위(rad, s)로 바꾼 값, 아니면 까닭.
    fn value(self, name: &str, value: f64) -> Result<f64, String> {
        let (low, high, radians) = match self {
            Self::Speed => (0.0, SPEED.1, true),
            Self::Acceleration => (0.0, ACCELERATION.1, true),
            Self::Jerk => (0.0, JERK.1, true),
            Self::LeadFast => (0.0, MAX_LEAD_S, false),
        };
        // 이동 한계는 0보다 커야 하고, 앞당김은 0도 받는다
        let low_ok = if self == Self::LeadFast {
            value >= low
        } else {
            value > low
        };
        if value.is_finite() && low_ok && value <= high {
            Ok(if radians { value.to_radians() } else { value })
        } else if self == Self::LeadFast {
            Err(format!("{name}는 0 ~ {high}다: {value}"))
        } else {
            Err(format!("{name}는 0 초과 ~ {high}다: {value}"))
        }
    }

    fn slot(self, limits: &mut JointLimits) -> &mut Option<f64> {
        match self {
            Self::Speed => &mut limits.max_speed,
            Self::Acceleration => &mut limits.max_acceleration,
            Self::Jerk => &mut limits.max_jerk,
            Self::LeadFast => &mut limits.lead_fast,
        }
    }
}

/// `--trial`의 관절 목록: 적지 않으면 순서의 팔 관절 모두. 순서에 없는 관절은 문제로 알린다.
fn chosen_joints(
    names: Option<&str>,
    joints: &[&'static str],
    problem: &mut impl FnMut(String),
) -> Vec<&'static str> {
    match names {
        None => joints.to_vec(),
        Some(list) => list
            .split(',')
            .map(str::trim)
            .filter_map(|wanted| {
                let found = joints.iter().copied().find(|known| *known == wanted);
                if found.is_none() {
                    problem(format!(
                        "{wanted}은 순서의 팔 관절이 아니다 ({})",
                        joints.join(", ")
                    ));
                }
                found
            })
            .collect(),
    }
}

/// 기록과 화면에 쓸 수: 각 단위를 오가며 생긴 끝자리를 깎는다.
fn tidy(value: f64) -> f64 {
    (value * 1e6).round() / 1e6
}

impl Trials {
    /// `--trial`의 값들을 읽는다. `joints`는 순서의 팔 관절이다. 잘못된 것은 모두 모아 알린다.
    pub fn parse(
        args: &[String],
        joints: &[&'static str],
        settings: &Settings,
    ) -> Result<Self, String> {
        let caps = Caps::for_loop(&settings.run_loop);
        let mut trials = Self::default();
        let mut problems = Vec::new();
        for arg in args {
            let mut problem = |text: String| problems.push(format!("--trial {arg}: {text}"));
            let Some((left, value)) = arg.split_once('=') else {
                problem("<이름>=<값>으로 준다 (예: j2:p_gain=48)".to_owned());
                continue;
            };
            let value = value.trim();
            let (names, name) = match left.split_once(':') {
                Some((names, name)) => (Some(names), name.trim()),
                None => (None, left.trim()),
            };
            if name == SAG_GAIN {
                if names.is_some() {
                    problem("처짐 보정 이득은 실행 루프 하나라 관절을 적지 않는다".to_owned());
                    continue;
                }
                match value.parse::<f64>() {
                    Ok(gain) if (0.0..=MAX_SAG_GAIN).contains(&gain) => {
                        if trials.sag_gain.replace(gain).is_some() {
                            problem(format!("{SAG_GAIN}를 두 번 적었다"));
                        }
                    }
                    _ => problem(format!("{SAG_GAIN}는 0 ~ {MAX_SAG_GAIN}다: {value}")),
                }
                continue;
            }
            if name == LEAD {
                if names.is_some() {
                    problem("목표 앞당김은 실행 루프 하나라 관절을 적지 않는다".to_owned());
                    continue;
                }
                match value.parse::<f64>() {
                    Ok(seconds) if (0.0..=MAX_LEAD_S).contains(&seconds) => {
                        if trials.lead.replace(seconds).is_some() {
                            problem(format!("{LEAD}를 두 번 적었다"));
                        }
                    }
                    _ => problem(format!("{LEAD}는 0 ~ {MAX_LEAD_S}다: {value}")),
                }
                continue;
            }
            if name == BREAKAWAY {
                if names.is_some() {
                    problem("출발 밀어 주기는 실행 루프 하나라 관절을 적지 않는다".to_owned());
                    continue;
                }
                match value.parse::<f64>() {
                    Ok(rate) if (0.0..=MAX_SAG_BREAKAWAY_DEG_S).contains(&rate) => {
                        if trials.breakaway.replace(rate).is_some() {
                            problem(format!("{BREAKAWAY}를 두 번 적었다"));
                        }
                    }
                    _ => problem(format!(
                        "{BREAKAWAY}는 0 ~ {MAX_SAG_BREAKAWAY_DEG_S}다: {value}"
                    )),
                }
                continue;
            }
            if name == LEAD_SLOW.0 {
                if names.is_some() {
                    problem(
                        "앞당김의 느린 빠르기는 실행 루프 하나라 관절을 적지 않는다".to_owned(),
                    );
                    continue;
                }
                match value.parse::<f64>() {
                    Ok(speed) if speed.is_finite() && speed > 0.0 && speed <= LEAD_SLOW.1 => {
                        if trials.lead_slow.replace(speed.to_radians()).is_some() {
                            problem(format!("{}를 두 번 적었다", LEAD_SLOW.0));
                        }
                    }
                    _ => problem(format!(
                        "{}는 0 초과 ~ {}다: {value}",
                        LEAD_SLOW.0, LEAD_SLOW.1
                    )),
                }
                continue;
            }
            if let Some(key) = MotionKey::of(name) {
                let converted = match value.parse::<f64>() {
                    Ok(number) => key.value(name, number),
                    Err(_) => Err(format!("{name}의 값은 수다: {value}")),
                };
                let converted = match converted {
                    Ok(converted) => converted,
                    Err(text) => {
                        problem(text);
                        continue;
                    }
                };
                for joint in chosen_joints(names, joints, &mut problem) {
                    let index = match trials.motion.iter().position(|(known, _)| *known == joint) {
                        Some(index) => index,
                        None => {
                            trials.motion.push((joint, JointLimits::default()));
                            trials.motion.len() - 1
                        }
                    };
                    let slot = key.slot(&mut trials.motion[index].1);
                    if slot.replace(converted).is_some() {
                        problem(format!("{joint}의 {name}를 두 번 적었다"));
                    }
                }
                continue;
            }
            let Ok(number) = value.parse::<i32>() else {
                problem(format!("{name}의 값은 정수다: {value}"));
                continue;
            };
            let register = match servo_register(name, number) {
                Ok(register) => register,
                Err(text) => {
                    problem(text);
                    continue;
                }
            };
            for joint in chosen_joints(names, joints, &mut problem) {
                let Some(known) = settings.joint(joint) else {
                    problem(format!("로봇 설정에 {joint}이 없다"));
                    continue;
                };
                let id = known.id;
                // 가속 상한은 그 관절에 토크를 켤 때 쓰는 값보다 낮추지 않는다 (서보가 궤적을 늦게 따라간다)
                let lowest = caps.with_limits(&known.limits).acceleration;
                if register == reg::ACCELERATION && number != 0 && number < lowest {
                    problem(format!(
                        "{joint}: acceleration은 0(서보의 최대)이나 {lowest}(토크를 켤 때 쓰는 값) ~ 254다: {number} \
                         (낮추면 서보가 궤적을 늦게 따라간다)"
                    ));
                    continue;
                }
                let index = match trials.servos.iter().position(|servo| servo.joint == joint) {
                    Some(index) => index,
                    None => {
                        trials.servos.push(ServoTrial {
                            joint,
                            id,
                            values: Vec::new(),
                        });
                        trials.servos.len() - 1
                    }
                };
                let values = &mut trials.servos[index].values;
                if values.iter().any(|(known, _)| *known == register) {
                    problem(format!("{joint}의 {name}를 두 번 적었다"));
                } else {
                    values.push((register, number));
                }
            }
        }
        if !problems.is_empty() {
            return Err(problems.join("\n"));
        }
        trials.servos.sort_by_key(|servo| servo.id);
        trials
            .motion
            .sort_by_key(|(joint, _)| settings.joint(joint).map(|known| known.id));
        Ok(trials)
    }

    pub fn is_empty(&self) -> bool {
        self.servos.is_empty()
            && self.sag_gain.is_none()
            && self.lead.is_none()
            && self.breakaway.is_none()
            && !self.changes_motion()
    }

    /// 관절마다 이동 한계나 앞당김의 느린 빠르기를 바꾼다 (실행 명령의 `--trial`로만, [`Trials::settings`]).
    pub fn changes_motion(&self) -> bool {
        !self.motion.is_empty() || self.lead_slow.is_some()
    }

    /// 이번 실행의 로봇 설정: 관절마다 이동 한계와 앞당김을 넣는다 (바꿀 것이 없으면 그대로). 앞당김 검사는 로봇
    /// 설정을 읽을 때와 같다 ([`Settings::with_motion`]). 서보 값의 가속 상한 검사도 새 한계로 하려면 이 설정으로
    /// `--trial`을 다시 읽는다.
    pub fn settings(&self, settings: &Settings) -> Result<Settings, String> {
        if !self.changes_motion() {
            return Ok(settings.clone());
        }
        settings
            .with_motion(&self.motion, self.lead_slow)
            .map_err(|e| format!("--trial의 이동 한계: {e}"))
    }

    /// 실행 루프 값(앞당김, 출발 밀어 주기)을 바꾸는가 (토크를 켠 뒤 실행 루프에 쓴다).
    pub fn changes_the_loop(&self) -> bool {
        self.lead.is_some() || self.breakaway.is_some()
    }

    /// 실행 루프 값(앞당김, 출발 밀어 주기)을 쓴다. 처짐 보정 이득은 실행 루프를 세울 때 로봇 설정에 넣거나
    /// (실행 명령) trial 단계가 따로 쓴다.
    pub fn set_loop<B: ServoBus>(&self, run: &mut RunLoop<B>) {
        if let Some(seconds) = self.lead {
            run.set_lead(seconds);
        }
        if let Some(rate) = self.breakaway {
            run.set_sag_breakaway(rate.to_radians());
        }
    }

    /// 사람이 볼 한 줄.
    pub fn describe(&self) -> String {
        let mut parts: Vec<String> = self
            .servos
            .iter()
            .map(|servo| {
                let values: Vec<String> = servo
                    .values
                    .iter()
                    .map(|(register, value)| format!("{} {value}", register.name))
                    .collect();
                format!("{} {}", servo.joint, values.join(", "))
            })
            .collect();
        if let Some(gain) = self.sag_gain {
            parts.push(format!("처짐 보정 이득 {gain}/s"));
        }
        if let Some(seconds) = self.lead {
            parts.push(format!("목표 앞당김 {seconds} s"));
        }
        if let Some(rate) = self.breakaway {
            parts.push(if rate > 0.0 {
                format!("출발 밀어 주기 {rate}°/s")
            } else {
                "출발 밀어 주기 꺼짐".to_owned()
            });
        }
        for (joint, limits) in &self.motion {
            let degrees = |value: Option<f64>, label: &str, unit: &str| {
                value.map(|v| format!("{label} {}{unit}", tidy(v.to_degrees())))
            };
            let values: Vec<String> = [
                degrees(limits.max_speed, "속도", "°/s"),
                degrees(limits.max_acceleration, "가속", "°/s²"),
                degrees(limits.max_jerk, "저크", "°/s³"),
                limits
                    .lead_fast
                    .map(|s| format!("빠를 때 앞당김 {} s", tidy(s))),
            ]
            .into_iter()
            .flatten()
            .collect();
            parts.push(format!("{joint} {}", values.join(", ")));
        }
        if let Some(speed) = self.lead_slow {
            parts.push(format!(
                "앞당김이 lead_s인 빠르기 {}°/s 아래",
                tidy(speed.to_degrees())
            ));
        }
        format!(
            "시험 값 (이번 실행에만, 끝나면 되돌린다): {}",
            parts.join(" | ")
        )
    }

    /// 기록(meta.json의 trial.asked): 관절마다 {이름: 값}, 처짐 보정 이득과 실행 루프 값, 관절마다 이동 한계 (로봇
    /// 설정의 키와 단위).
    pub fn to_json(&self) -> Value {
        let servos: Map<String, Value> = self
            .servos
            .iter()
            .map(|servo| {
                let values: Map<String, Value> = servo
                    .values
                    .iter()
                    .map(|(register, value)| (register.name.to_owned(), json!(value)))
                    .collect();
                (servo.joint.to_owned(), Value::Object(values))
            })
            .collect();
        let mut found = Map::new();
        found.insert("servos".to_owned(), Value::Object(servos));
        found.insert(SAG_GAIN.to_owned(), json!(self.sag_gain));
        found.insert(LEAD.to_owned(), json!(self.lead));
        found.insert(BREAKAWAY.to_owned(), json!(self.breakaway));
        let motion: Map<String, Value> = self
            .motion
            .iter()
            .map(|(joint, limits)| {
                let mut values = Map::new();
                for (key, value, radians) in [
                    (SPEED.0, limits.max_speed, true),
                    (ACCELERATION.0, limits.max_acceleration, true),
                    (JERK.0, limits.max_jerk, true),
                    (LEAD_FAST, limits.lead_fast, false),
                ] {
                    if let Some(v) = value {
                        let v = if radians { v.to_degrees() } else { v };
                        values.insert(key.to_owned(), json!(tidy(v)));
                    }
                }
                ((*joint).to_owned(), Value::Object(values))
            })
            .collect();
        found.insert("motion".to_owned(), Value::Object(motion));
        found.insert(
            LEAD_SLOW.0.to_owned(),
            json!(self.lead_slow.map(|v| tidy(v.to_degrees()))),
        );
        Value::Object(found)
    }

    /// 서보마다 쓰기 전 값을 읽고 시험 값을 쓴다. 실행 루프를 세운 뒤(토크를 켜고 지금 자리를 붙잡은 뒤) 첫 박자
    /// 전에 부른다. 하나라도 못 쓰면 그때까지 쓴 것을 되돌리고 오류다 (팔은 붙잡은 자리에서 버틴다). 처짐 보정 이득은
    /// 실행 루프를 세울 때 로봇 설정에 넣어 준다 (여기서 쓰지 않는다).
    pub fn apply<B: ServoBus>(&self, run: &mut RunLoop<B>) -> Result<Applied, String> {
        let mut applied = Applied::default();
        for servo in &self.servos {
            let registers: Vec<Register> =
                servo.values.iter().map(|(register, _)| *register).collect();
            let before = match run.read_servo(servo.id, &registers) {
                Ok(before) => before,
                Err(e) => {
                    let error = format!("{}: 쓰기 전 값을 읽지 못했다: {e}", servo.joint);
                    return Err(applied.undo_after(run, error));
                }
            };
            applied.servos.push(Written {
                joint: servo.joint,
                id: servo.id,
                values: before
                    .iter()
                    .zip(&servo.values)
                    .map(|(&(register, old), &(_, new))| (register, old, new))
                    .collect(),
            });
            if let Err(e) = run.set_servo_values(servo.id, &servo.values) {
                let error = format!("{}: 시험 값을 쓰지 못했다: {e}", servo.joint);
                return Err(applied.undo_after(run, error));
            }
        }
        Ok(applied)
    }
}

/// 쓴 시험 값: 순서가 끝나면 이것으로 되돌린다.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Applied {
    pub servos: Vec<Written>,
}

/// 서보 하나에 쓴 시험 값.
#[derive(Debug, Clone, PartialEq)]
pub struct Written {
    pub joint: &'static str,
    pub id: u8,
    /// (레지스터, 쓰기 전 값, 쓴 값)
    pub values: Vec<(Register, i32, i32)>,
}

impl Applied {
    pub fn is_empty(&self) -> bool {
        self.servos.is_empty()
    }

    /// 쓰기 전 값으로 되돌린다. 한 서보를 못 되돌려도 나머지는 되돌리고, 못 한 것을 모아 알린다.
    pub fn restore<B: ServoBus>(&self, run: &mut RunLoop<B>) -> Result<(), String> {
        let mut failed = Vec::new();
        for servo in &self.servos {
            let before: Vec<(Register, i32)> = servo
                .values
                .iter()
                .map(|&(register, old, _)| (register, old))
                .collect();
            if let Err(e) = run.set_servo_values(servo.id, &before) {
                failed.push(format!("{}: {e}", servo.joint));
            }
        }
        if failed.is_empty() {
            Ok(())
        } else {
            Err(format!(
                "시험 값을 되돌리지 못했다 ({}). 팔을 받치고 서보 전원을 껐다 켜면 처음 값으로 돌아간다",
                failed.join(", ")
            ))
        }
    }

    /// 쓰다 실패했을 때: 그때까지 쓴 것을 되돌리고, 그 결과를 오류 글에 붙인다.
    fn undo_after<B: ServoBus>(&self, run: &mut RunLoop<B>, error: String) -> String {
        match self.restore(run) {
            Ok(()) if self.is_empty() => error,
            Ok(()) => format!("{error}. 앞서 쓴 시험 값은 되돌렸다"),
            Err(undone) => format!("{error}. {undone}"),
        }
    }

    /// 기록(meta.json의 trial.written): 관절마다 {이름: {before, trial}}.
    pub fn to_json(&self) -> Value {
        let servos: Map<String, Value> = self
            .servos
            .iter()
            .map(|servo| {
                let values: Map<String, Value> = servo
                    .values
                    .iter()
                    .map(|&(register, old, new)| {
                        (
                            register.name.to_owned(),
                            json!({ "before": old, "trial": new }),
                        )
                    })
                    .collect();
                (servo.joint.to_owned(), Value::Object(values))
            })
            .collect();
        Value::Object(servos)
    }
}

/// 실행 기록에 남길 서보 값: 서보마다 게인(P, D, I)과 서보 안 가속 상한. 읽지 못한 서보는 까닭을 남긴다.
/// `servos`는 (이름, 서보 ID)다.
pub fn servo_values<B: ServoBus>(run: &mut RunLoop<B>, servos: &[(&str, u8)]) -> Value {
    let mut found = Map::new();
    for &(name, id) in servos {
        let value = match run.read_servo(id, &RECORDED) {
            Ok(values) => Value::Object(
                values
                    .iter()
                    .map(|(register, value)| (register.name.to_owned(), json!(value)))
                    .collect(),
            ),
            Err(e) => json!({ "error": e }),
        };
        found.insert(name.to_owned(), value);
    }
    Value::Object(found)
}

#[cfg(test)]
mod tests {
    use horibot_servo::feetech::Bus;
    use horibot_servo::feetech::fake::{FakePort, FakeServo, open_fake_bus};

    use super::*;
    use crate::joints::{Joints, Servo, programmed};
    use crate::settings::{TEST_GRIPPER, TEST_J3};

    /// j3(영점을 준 것)와 그리퍼가 있는 시험용 로봇 설정
    fn settings() -> Settings {
        let text = format!(
            "{}{TEST_GRIPPER}",
            TEST_J3.replace(
                "[joints.j3]",
                "[joints.j3]\nzero_raw = 2048\ndirection = 1\nposition_offset = 0",
            )
        );
        Settings::parse(&text).unwrap()
    }

    fn args(text: &[&str]) -> Vec<String> {
        text.iter().map(|arg| (*arg).to_owned()).collect()
    }

    /// j3와 그리퍼 서보의 실행 루프 (그리퍼는 시험 값을 받지 않지만, 쓰다 실패하는 서보로 쓴다)
    fn run_loop(settings: &Settings) -> RunLoop<Bus<FakePort>> {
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

    #[test]
    fn trial_values_are_read_and_checked() {
        let settings = settings();
        let trials = Trials::parse(
            &args(&["p_gain=48", "j3:acceleration=0", "sag_gain_per_s=2"]),
            &["j3"],
            &settings,
        )
        .unwrap();
        assert_eq!(
            trials.servos,
            [ServoTrial {
                joint: "j3",
                id: 3,
                values: vec![(reg::P_GAIN, 48), (reg::ACCELERATION, 0)],
            }]
        );
        assert_eq!(trials.sag_gain, Some(2.0));
        assert!(!trials.is_empty());
        let line = trials.describe();
        assert!(
            line.contains("j3 p_gain 48, acceleration 0") && line.contains("처짐 보정 이득 2/s"),
            "{line}"
        );
        assert_eq!(trials.to_json()["servos"]["j3"]["p_gain"], 48);
        assert!(Trials::parse(&[], &["j3"], &settings).unwrap().is_empty());
        // 마찰 설정 (0042의 순서 5): 최소 기동 토크와 불감대
        let friction = Trials::parse(
            &args(&[
                "min_starting_torque=60",
                "dead_zone_positive=2",
                "dead_zone_negative=2",
            ]),
            &["j3"],
            &settings,
        )
        .unwrap();
        assert_eq!(
            friction.servos[0].values,
            [
                (reg::MIN_STARTING_TORQUE, 60),
                (reg::DEAD_ZONE_POSITIVE, 2),
                (reg::DEAD_ZONE_NEGATIVE, 2)
            ]
        );
        // D는 레지스터의 끝(254)까지 받는다 (0042의 J1 D 96 위 재기)
        let damping = Trials::parse(&args(&["d_gain=254"]), &["j3"], &settings).unwrap();
        assert_eq!(damping.servos[0].values, [(reg::D_GAIN, 254)]);
        // 목표 앞당김 (0042의 D): 실행 루프 하나라 관절을 적지 않는다
        let lead = Trials::parse(&args(&["lead_s=0.1"]), &["j3"], &settings).unwrap();
        assert_eq!(lead.lead, Some(0.1));
        assert!(lead.describe().contains("목표 앞당김 0.1 s") && !lead.is_empty());
        assert_eq!(lead.to_json()["lead_s"], 0.1);
        let error = Trials::parse(
            &args(&[
                "min_starting_torque=81",
                "dead_zone_positive=4",
                "j3:lead_s=0.1",
                "lead_s=0.5",
            ]),
            &["j3"],
            &settings,
        )
        .unwrap_err();
        assert!(
            error.contains("lead_s는 0 ~ 0.3다: 0.5") && error.contains("목표 앞당김은"),
            "{error}"
        );
        assert!(
            error.contains("min_starting_torque는 0 ~ 80다: 81")
                && error.contains("dead_zone_positive는 0 ~ 3다: 4"),
            "{error}"
        );
        // 받는 범위 밖, 모르는 이름, 순서에 없는 관절, 두 번, 관절을 붙인 처짐 보정 이득
        let lowest = Caps::for_loop(&settings.run_loop).acceleration;
        let error = Trials::parse(
            &args(&[
                "p_gain=80",
                "d_gain=8",
                "j3:d_gain=255",
                "i_gain=5",
                &format!("acceleration={}", lowest - 1),
                "speed=3",
                "j9:p_gain=40",
                "j3:d_gain=40",
                "d_gain=48",
                "j3:sag_gain_per_s=1",
                "sag_gain_per_s=9",
                "p_gain",
                "p_gain=4.5",
            ]),
            &["j3"],
            &settings,
        )
        .unwrap_err();
        for expected in [
            "p_gain는 16 ~ 64다: 80",
            "d_gain는 32 ~ 254다: 8",
            "d_gain는 32 ~ 254다: 255",
            "i_gain는 0 ~ 4다: 5",
            "토크를 켤 때 쓰는 값",
            "모르는 이름이다: speed",
            "j9은 순서의 팔 관절이 아니다",
            "j3의 d_gain를 두 번 적었다",
            "관절을 적지 않는다",
            "sag_gain_per_s는 0 ~ 5다: 9",
            "<이름>=<값>",
            "정수다: 4.5",
        ] {
            assert!(error.contains(expected), "{expected}: {error}");
        }
    }

    /// 시험 값은 토크를 켠 뒤 잠근 채 쓰고(EEPROM에 남지 않는다), 되돌리면 쓰기 전 값이다.
    #[test]
    fn trial_values_are_written_and_restored() {
        let settings = settings();
        let mut run = run_loop(&settings);
        let caps = Caps::for_loop(&settings.run_loop);
        // 마찰 설정(최소 기동 토크, 불감대)도 실물 버스의 허용 목록을 지난다 (2026-11-29 실물에서 막혀 순서가 섰다)
        let friction = [
            reg::MIN_STARTING_TORQUE,
            reg::DEAD_ZONE_POSITIVE,
            reg::DEAD_ZONE_NEGATIVE,
        ];
        let trials = Trials::parse(
            &args(&[
                "p_gain=48",
                "d_gain=64",
                "acceleration=0",
                "min_starting_torque=40",
                "dead_zone_positive=2",
                "dead_zone_negative=3",
            ]),
            &["j3"],
            &settings,
        )
        .unwrap();
        let before = servo_values(&mut run, &[("j3", 3)]);
        assert_eq!(before["j3"]["p_gain"], 32);
        assert_eq!(before["j3"]["acceleration"], caps.acceleration);
        let friction_before = friction.map(|r| run.joints_for_test().wire().servos[0].get(r));
        let applied = trials.apply(&mut run).unwrap();
        let servo = &run.joints_for_test().wire().servos[0];
        assert_eq!(
            (
                servo.get(reg::P_GAIN),
                servo.get(reg::D_GAIN),
                servo.get(reg::ACCELERATION),
                servo.get(reg::LOCK)
            ),
            (48, 64, 0, 1)
        );
        assert_eq!(friction.map(|r| servo.get(r)), [40, 2, 3]);
        assert_eq!(servo.eeprom_saves, 0, "EEPROM에 굽지 않는다");
        assert_eq!(servo.get(reg::TORQUE_ENABLE), reg::TORQUE_ON);
        let written = applied.to_json();
        assert_eq!(
            written["j3"]["p_gain"],
            json!({ "before": 32, "trial": 48 })
        );
        applied.restore(&mut run).unwrap();
        let servo = &run.joints_for_test().wire().servos[0];
        assert_eq!(
            (
                servo.get(reg::P_GAIN),
                servo.get(reg::D_GAIN),
                servo.get(reg::ACCELERATION)
            ),
            (32, 32, caps.acceleration)
        );
        assert_eq!(friction.map(|r| servo.get(r)), friction_before);
    }

    /// 한 서보에 쓰다 실패하면 앞서 쓴 서보를 되돌린다.
    #[test]
    fn a_failed_trial_undoes_the_values_already_written() {
        let settings = settings();
        let mut run = run_loop(&settings);
        let trials = Trials {
            servos: vec![
                ServoTrial {
                    joint: "j3",
                    id: 3,
                    values: vec![(reg::P_GAIN, 48)],
                },
                ServoTrial {
                    joint: "gripper",
                    id: 11,
                    values: vec![(reg::P_GAIN, 48)],
                },
            ],
            sag_gain: None,
            lead: None,
            breakaway: None,
            motion: Vec::new(),
            lead_slow: None,
        };
        run.joints_for_test().wire().servos[1].faults.silent = true;
        let error = trials.apply(&mut run).unwrap_err();
        assert!(
            error.contains("gripper: 쓰기 전 값을 읽지 못했다") && error.contains("되돌렸다"),
            "{error}"
        );
        assert_eq!(run.joints_for_test().wire().servos[0].get(reg::P_GAIN), 32);
        // 게인과 가속 상한 말고는 쓰지 않는다
        let refused = run.set_servo_values(3, &[(reg::P_GAIN, 40), (reg::TORQUE_LIMIT, 1000)]);
        assert!(refused.unwrap_err().contains("torque_limit"));
        assert_eq!(run.joints_for_test().wire().servos[0].get(reg::P_GAIN), 32);
    }

    /// 관절마다 이동 한계와 앞당김은 로봇 설정의 키와 단위로 읽고, 이번 실행의 로봇 설정에 넣는다. 기록과 화면에는
    /// 준 값 그대로다.
    #[test]
    fn motion_trials_go_into_the_settings_of_this_run() {
        let settings = settings();
        let trials = Trials::parse(
            &args(&[
                "j3:max_speed_deg_s=45",
                "max_acceleration_deg_s2=90",
                "j3:max_jerk_deg_s3=450",
                "lead_fast_s=0.2",
                "lead_slow_deg_s=15",
            ]),
            &["j3"],
            &settings,
        )
        .unwrap();
        assert!(trials.changes_motion() && !trials.is_empty());
        let changed = trials.settings(&settings).unwrap();
        let limits = changed.joint("j3").unwrap().limits;
        assert_eq!(limits.max_speed, Some(45f64.to_radians()));
        assert_eq!(limits.max_acceleration, Some(90f64.to_radians()));
        assert_eq!(limits.max_jerk, Some(450f64.to_radians()));
        assert_eq!(limits.lead_fast, Some(0.2));
        assert_eq!(changed.run_loop.lead_slow_speed, Some(15f64.to_radians()));
        assert_eq!(changed.run_loop.max_speed, settings.run_loop.max_speed);
        let motion = crate::plan::MotionLimits::for_joints(&changed, &["j3"], false).unwrap();
        assert!((motion.velocity[0] - 45f64.to_radians()).abs() < 1e-12);
        let json = trials.to_json();
        assert_eq!(json["motion"]["j3"]["max_speed_deg_s"], json!(45.0));
        assert_eq!(json["motion"]["j3"]["lead_fast_s"], json!(0.2));
        assert_eq!(json["lead_slow_deg_s"], json!(15.0));
        let description = trials.describe();
        assert!(
            description.contains("j3 속도 45°/s, 가속 90°/s², 저크 450°/s³, 빠를 때 앞당김 0.2 s"),
            "{description}"
        );
        // 바꿀 것이 없으면 로봇 설정 그대로다
        let none = Trials::parse(&args(&["p_gain=48"]), &["j3"], &settings).unwrap();
        assert!(!none.changes_motion());
        assert_eq!(none.settings(&settings).unwrap(), settings);
    }

    /// 이동 확인 판의 고른 값 밖, 관절을 적지 않는 값에 관절을 적은 것, 순서에 없는 관절은 받지 않는다. 빠를 때
    /// 앞당김만 다르게 주면 로봇 설정을 읽을 때처럼 느린 빠르기를 적으라고 한다.
    #[test]
    fn motion_trials_beyond_the_checked_values_are_refused() {
        let settings = settings();
        for (arg, expected) in [
            ("j3:max_speed_deg_s=46", "0 초과 ~ 45"),
            ("max_acceleration_deg_s2=0", "0 초과 ~ 90"),
            ("max_jerk_deg_s3=451", "0 초과 ~ 450"),
            ("lead_fast_s=0.31", "0 ~ 0.3"),
            ("j3:lead_slow_deg_s=15", "관절을 적지 않는다"),
            ("lead_slow_deg_s=31", "0 초과 ~ 30"),
            ("j9:max_speed_deg_s=40", "순서의 팔 관절이 아니다"),
            ("max_speed_deg_s=fast", "수다"),
        ] {
            let error = Trials::parse(&args(&[arg]), &["j3"], &settings).unwrap_err();
            assert!(error.contains(expected), "{arg}: {error}");
        }
        let twice = Trials::parse(
            &args(&["max_speed_deg_s=40", "j3:max_speed_deg_s=41"]),
            &["j3"],
            &settings,
        )
        .unwrap_err();
        assert!(twice.contains("두 번"), "{twice}");
        let trials = Trials::parse(&args(&["lead_fast_s=0.2"]), &["j3"], &settings).unwrap();
        let error = trials.settings(&settings).unwrap_err();
        assert!(error.contains("lead_slow_deg_s"), "{error}");
    }
}
