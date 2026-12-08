//! 이동 계획과 길 검사 (docs/decisions/0047-controller-service.md의 4): 컨트롤러 서비스의 이동 명령(관절 이동, 직선
//! 이동)과 켜고 끄는 흐름의 길(일어나기, 쉬러 가기)을 실행 루프 밖에서 계획하고 부딪힘 검사로 본다. 실물은 따로 된
//! 스레드가 하고([`Worker::spawn`]), 시험은 맡긴 자리에서 한다([`Worker::inline`]).
//!
//! - 일 하나는 출발 자세와 길 후보 여럿이다. 후보마다 다리(관절 이동, 직선 이동)를 차례로 계획하고, 다리마다 지나는
//!   길을 부딪힘 검사로 본다. 처음 지나는 후보를 돌려주고, 다 막히면 후보마다 막힌 까닭을 돌려준다.
//! - 관절 이동은 관절 공간의 곧은 길이라([`move_joints`]) 시작과 끝을 잇는 곧은 길을 본다 ([`Model::check_move`]).
//!   직선 이동은 관절 공간에서 휘므로, 궤적을 관절이 [`LINE_CHECK_STEP`]만큼 움직일 때마다 끊어 그 사이의 곧은 길을
//!   본다.
//! - 끝점 자세 목표는 끝점(설치 설정의 도구)에서 플랜지로 바꿔 푼다. 직선 이동은 플랜지가 곧은 선을 따른다
//!   ([`move_line`]): 방향이 그대로인 이동(상대 이동)은 끝점도 곧게 가고, 방향이 바뀌면 끝점은 조금 휜다.
//! - 받는 쪽(실행 루프)이 결과를 박자마다 들여다보고, 일하는 스레드도 맡길 일을 잠들어 기다리지 않고 몇 ms마다
//!   들여다본다: 실행 루프가 잠금이나 깨우기에 걸리지 않게 한다 (0047의 1). 일은 받은 차례대로 한다.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread;
use std::time::Duration;

use crate::collision::Model;
use crate::kinematics::precise;
use crate::kinematics::{Kinematics, Pose, Vec3};
use crate::plan::{
    MotionLimits, Share, ToolLimits, closest_solution, move_blended, move_joints, move_line,
};
use crate::runloop::Trajectory;
use crate::settings::{JOINT_NAMES, Settings};

/// 일하는 스레드가 맡길 일을 들여다보는 간격
const POLL: Duration = Duration::from_millis(2);
/// 직선 이동의 길 검사: 가장 많이 움직인 관절이 이만큼 [rad] 갈 때마다 끊어 그 사이를 곧은 길로 본다 (2°). 검사는
/// 곧은 길 위를 촘촘히 보므로(0041) 이 사이의 휨만 남는다
const LINE_CHECK_STEP: f64 = 2.0 * PI / 180.0;

/// 다리의 목표.
#[derive(Debug, Clone, PartialEq)]
pub enum Goal {
    /// 관절 각 [rad] (J1 ~ J6)
    Joints([f64; 6]),
    /// 끝점 자세 (베이스 좌표계, m)
    Tool(Pose),
    /// 다리의 시작에서 끝점을 옮긴다 [m] (방향은 그대로). 도구 좌표계면 시작 자세의 도구 축으로 옮긴다
    Offset { tool_frame: bool, offset: Vec3 },
}

/// 다리 하나.
#[derive(Debug, Clone, PartialEq)]
pub enum Leg {
    /// 관절 이동: 관절 공간의 곧은 길. `share`는 관절마다 한계에 곱하는 빠르기 몫이다 (속도, 가속과 저크)
    Joint { goal: Goal, share: Share },
    /// 직선 이동: 플랜지가 곧은 선을 따른다. `speed`는 손끝 빠르기 [m/s]이고, 없으면 손끝 한계다
    Line { goal: Goal, speed: Option<f64> },
    /// 정밀하게 서기 (0049의 운용 규칙, 0050의 4): 관절 이동으로 끝 자세의 J1 ~ J5를 모두
    /// [`precise::APPROACH_DEG`] 아래인 자리까지 가서 선 뒤, 거기서 곧게 다가간다 (같은 마지막 움직임). `share`는
    /// 관절 이동과 같다
    Precise { goal: Goal, share: Share },
    /// 블렌드한 경유 자세 묶음 (0033의 블렌드): `goals` [rad]를 차례로 지나 마지막 자세에 선다. 안쪽 경유 자세마다
    /// 앞뒤 이동을 겹쳐 서지 않는다 (꺾인 길에서 `blend` [mm] 안, [`move_blended`]). `precise`면 마지막 자세의 다가가는 자리에서 서고
    /// 거기서 곧게 다가간다 (정밀하게 서기와 같은 마지막 움직임). 부딪힘 모델이 없으면(시험대) 잣대가 없어 블렌드하지
    /// 않고 경유 자세마다 선다
    Blend {
        goals: Vec<[f64; 6]>,
        share: Share,
        blend: f64,
        precise: bool,
    },
}

/// 맡길 일.
#[derive(Debug, Clone, PartialEq)]
pub struct Job {
    pub id: u64,
    /// 출발 자세 [rad]
    pub start: [f64; 6],
    /// 길 후보 (차례대로 본다). 후보 하나는 다리 여럿이다
    pub routes: Vec<Vec<Leg>>,
    /// 사람 쪽 한계로 계획한다: 펜던트의 수동 모드 (0032의 관절마다 이동 한계 5, [`Context::human`])
    pub human: bool,
}

/// 계획한 길.
#[derive(Debug, Clone, PartialEq)]
pub struct Planned {
    /// 지난 후보의 번호
    pub route: usize,
    /// 다리마다 궤적
    pub legs: Vec<Trajectory>,
    /// 끝 자세 [rad]
    pub end: [f64; 6],
    /// 서는 자세 [rad]: 다리마다 끝 (정밀하게 서기는 다가가는 자리와 끝)
    pub stops: Vec<[f64; 6]>,
    /// 길을 관절 공간의 곧은 토막으로 나눈 자세 [rad]: 출발 자세부터 끝 자세까지. 이웃한 둘 사이를 곧게 보면 길을
    /// 다 본다 (관절 이동은 다리 끝, 직선 이동은 관절이 [`LINE_CHECK_STEP`]만큼 갈 때마다). 로봇 모듈이 장면과
    /// 견준다 (계획만 받기)
    pub path: Vec<[f64; 6]>,
    /// 길에서 가장 가까웠던 것 (사람이 읽는 글). 부딪힘 검사를 하지 않았으면 그 말
    pub nearest: String,
    /// 사람 쪽 한계로 계획했다 ([`Job::human`]): 수동 모드는 이 계획만 실행한다
    pub human: bool,
}

/// 계획하지 못한 까닭.
#[derive(Debug, Clone, PartialEq)]
pub enum Refused {
    /// 값이 틀렸다 (수가 아님, 빠르기 범위 밖, 후보 없음)
    BadValue(String),
    /// 갈 수 없다: 관절 한계, IK 해 없음, 부딪힘 검사
    Blocked(String),
}

/// 일 하나의 결과.
pub type Outcome = Result<Planned, Refused>;

/// 계획에 쓰는 것.
#[derive(Clone)]
pub struct Context {
    /// 도구 끝점을 단 기구학
    pub kinematics: Kinematics,
    /// 관절마다 소프트 한계 [rad] (J1 ~ J6)
    pub limits: [(f64, f64); 6],
    /// 관절마다 이동 한계 (0032의 관절마다 이동 한계)
    pub motion: MotionLimits,
    /// 사람 쪽(수동 모드)의 이동 한계: 관절 한계와 실행 루프 값 가운데 작은 것 (0032의 관절마다 이동 한계 5)
    pub human: MotionLimits,
    pub tool: ToolLimits,
    /// 실행 루프의 박자 [s]
    pub period: f64,
    /// 부딪힘 검사. 없으면 보지 않는다 (시험대처럼 형상이 실물과 다를 때)
    pub model: Option<Model>,
}

impl Context {
    /// 설치 설정을 단 로봇 설정에서 만든다. J1 ~ J6이 다 있어야 한다.
    pub fn from_settings(
        settings: &Settings,
        model: Option<Model>,
        period: f64,
    ) -> Result<Self, String> {
        let mut limits = [(0.0, 0.0); 6];
        for (slot, name) in limits.iter_mut().zip(JOINT_NAMES) {
            let joint = settings
                .joint(name)
                .ok_or_else(|| format!("이동 계획에는 로봇 설정에 {name}이 있어야 한다"))?;
            *slot = (joint.lower, joint.upper);
        }
        Ok(Self {
            kinematics: settings.kinematics.clone(),
            limits,
            motion: MotionLimits::arm(settings, false)?,
            human: MotionLimits::arm(settings, true)?,
            tool: ToolLimits::from_settings(&settings.run_loop),
            period,
            model,
        })
    }
}

/// 일 하나를 계획한다: 후보를 차례대로 보고 처음 지나는 것을 돌려준다.
pub fn plan(context: &Context, job: &Job) -> Outcome {
    if job.routes.is_empty() {
        return Err(Refused::BadValue("길 후보가 없다".to_owned()));
    }
    if job.start.iter().any(|v| !v.is_finite()) {
        return Err(Refused::BadValue(format!(
            "출발 자세에 수가 아닌 값이 있다: {:?}",
            job.start
        )));
    }
    let mut blocked = Vec::new();
    for (index, legs) in job.routes.iter().enumerate() {
        match plan_route(context, job.human, &job.start, legs) {
            Ok(planned) => {
                return Ok(Planned {
                    route: index,
                    ..planned
                });
            }
            Err(Refused::BadValue(why)) => return Err(Refused::BadValue(why)),
            Err(Refused::Blocked(why)) => blocked.push(why),
        }
    }
    let why = if blocked.len() == 1 {
        blocked.remove(0)
    } else {
        blocked
            .iter()
            .enumerate()
            .map(|(index, why)| format!("길 {}: {why}", index + 1))
            .collect::<Vec<_>>()
            .join(" / ")
    };
    Err(Refused::Blocked(why))
}

/// 후보 하나: 다리마다 관절마다 이동 한계(`human`이면 사람 쪽 한계)로 계획하고 길을 본다 (`route`는 0으로 둔다).
fn plan_route(
    context: &Context,
    human: bool,
    start: &[f64; 6],
    legs: &[Leg],
) -> Result<Planned, Refused> {
    if legs.is_empty() {
        return Err(Refused::BadValue("다리가 없는 길이다".to_owned()));
    }
    let expanded;
    let legs = if context.model.is_none() && legs.iter().any(|leg| matches!(leg, Leg::Blend { .. }))
    {
        expanded = without_blend(legs);
        expanded.as_slice()
    } else {
        legs
    };
    let motion = if human {
        &context.human
    } else {
        &context.motion
    };
    let mut at = *start;
    let mut trajectories = Vec::new();
    let mut stops = Vec::new();
    let mut path = vec![*start];
    let mut closest: Option<(f32, String)> = None;
    for (index, leg) in legs.iter().enumerate() {
        let label = if legs.len() > 1 {
            format!("{}번째 다리에서 ", index + 1)
        } else {
            String::new()
        };
        let prefix = |refused: Refused| match refused {
            Refused::BadValue(why) => Refused::BadValue(format!("{label}{why}")),
            Refused::Blocked(why) => Refused::Blocked(format!("{label}{why}")),
        };
        let planned = plan_leg(context, motion, &at, leg).map_err(prefix)?;
        let pieces = pieces(&planned, &at);
        if let Some(model) = &context.model {
            let (distance, text) = check_pieces(model, &pieces)
                .map_err(Refused::Blocked)
                .map_err(prefix)?;
            if closest.as_ref().is_none_or(|(known, _)| distance < *known) {
                closest = Some((distance, text));
            }
        }
        path.extend(pieces.iter().map(|piece| piece.1));
        stops.extend(planned.via);
        stops.push(planned.end);
        trajectories.push(planned.trajectory);
        at = planned.end;
    }
    let nearest = match (&context.model, closest) {
        (None, _) => "부딪힘 검사를 하지 않았다".to_owned(),
        (Some(_), Some((_, text))) => format!("가장 가까운 것은 {text}"),
        (Some(_), None) => "움직이지 않는다".to_owned(),
    };
    Ok(Planned {
        route: 0,
        legs: trajectories,
        end: at,
        stops,
        path,
        nearest,
        human,
    })
}

/// 블렌드한 다리를 경유 자세마다 서는 관절 이동으로 푼다 (잣대가 없는 시험대): `blend_mm`이 0인 경유 자세 묶음과 같다.
fn without_blend(legs: &[Leg]) -> Vec<Leg> {
    let mut out = Vec::with_capacity(legs.len());
    for leg in legs {
        match leg {
            Leg::Blend {
                goals,
                share,
                precise,
                ..
            } => {
                let last = goals.len().saturating_sub(1);
                out.extend(goals.iter().enumerate().map(|(k, q)| {
                    let (goal, share) = (Goal::Joints(*q), *share);
                    if *precise && k == last {
                        Leg::Precise { goal, share }
                    } else {
                        Leg::Joint { goal, share }
                    }
                }));
            }
            other => out.push(other.clone()),
        }
    }
    out
}

/// 다리 하나의 계획: 궤적, 끝 자세, 정밀하게 서기면 다가가는 자리 (거기서 선다).
struct LegPlan {
    kind: LegKind,
    trajectory: Trajectory,
    end: [f64; 6],
    via: Option<[f64; 6]>,
    /// 블렌드한 길의 꼭짓점 (출발 자세부터 끝 자세까지, [`crate::plan::Blended::corners`])
    corners: Vec<[f64; 6]>,
}

#[derive(Clone, Copy, PartialEq)]
enum LegKind {
    /// 관절 공간의 곧은 길 (정밀하게 서기는 곧은 길 둘)
    Joint,
    /// 관절 공간에서 휘는 길
    Line,
    /// 블렌드한 경유 자세 묶음: 꼭짓점을 곧게 이은 토막
    Blend,
}

/// 다리 하나의 궤적과 끝 자세. `motion`은 관절마다 이동 한계다 (관절 이동은 빠르기 몫을 곱하고, 직선 이동은 관절
/// 한계로 쓴다).
fn plan_leg(
    context: &Context,
    motion: &MotionLimits,
    start: &[f64; 6],
    leg: &Leg,
) -> Result<LegPlan, Refused> {
    match leg {
        Leg::Joint { goal, share } => {
            let target = joint_target(context, start, goal, *share)?;
            let trajectory = move_joints(start, &target, &motion.scaled(*share), context.period)
                .map_err(Refused::Blocked)?;
            Ok(LegPlan {
                kind: LegKind::Joint,
                trajectory,
                end: target,
                via: None,
                corners: Vec::new(),
            })
        }
        Leg::Precise { goal, share } => {
            let target = joint_target(context, start, goal, *share)?;
            let lower = context.limits.map(|(low, _)| low);
            let via = precise::approach_point(&target, &lower).ok_or_else(|| {
                Refused::Blocked(format!(
                    "다가가는 자리(J1 ~ J5 −{}°)가 관절 한계 밖이다",
                    precise::APPROACH_DEG
                ))
            })?;
            let limits = motion.scaled(*share);
            let first =
                move_joints(start, &via, &limits, context.period).map_err(Refused::Blocked)?;
            let last =
                move_joints(&via, &target, &limits, context.period).map_err(Refused::Blocked)?;
            Ok(LegPlan {
                kind: LegKind::Joint,
                trajectory: join(first, last),
                end: target,
                via: Some(via),
                corners: Vec::new(),
            })
        }
        Leg::Blend {
            goals,
            share,
            blend,
            precise,
        } => {
            share
                .check()
                .map_err(|why| Refused::BadValue(format!("관절 이동의 {why}")))?;
            let Some(&target) = goals.last() else {
                return Err(Refused::BadValue("경유 자세가 없다".to_owned()));
            };
            for q in goals {
                check_joints(context, q)?;
            }
            let reach = context
                .model
                .as_ref()
                .map(|model| model.reach().map(f64::from))
                .ok_or_else(|| {
                    Refused::BadValue("블렌드에는 부딪힘 모델의 잣대가 있어야 한다".to_owned())
                })?;
            let limits = motion.scaled(*share);
            let mut through = goals.clone();
            let via = if *precise {
                let lower = context.limits.map(|(low, _)| low);
                let via = precise::approach_point(&target, &lower).ok_or_else(|| {
                    Refused::Blocked(format!(
                        "다가가는 자리(J1 ~ J5 −{}°)가 관절 한계 밖이다",
                        precise::APPROACH_DEG
                    ))
                })?;
                let last = through.len() - 1;
                through[last] = via;
                Some(via)
            } else {
                None
            };
            let blended = move_blended(start, &through, *blend, &reach, &limits, context.period)
                .map_err(Refused::Blocked)?;
            let (trajectory, mut corners) = (blended.trajectory, blended.corners);
            let trajectory = match via {
                Some(via) => {
                    let last = move_joints(&via, &target, &limits, context.period)
                        .map_err(Refused::Blocked)?;
                    corners.push(target);
                    join(trajectory, last)
                }
                None => trajectory,
            };
            Ok(LegPlan {
                kind: LegKind::Blend,
                trajectory,
                end: target,
                via,
                corners,
            })
        }
        Leg::Line { goal, speed } => {
            let tool = match speed {
                None => context.tool,
                Some(v) if v.is_finite() && *v > 0.0 => ToolLimits {
                    speed: v.min(context.tool.speed),
                    rotation: context.tool.rotation,
                },
                Some(v) => {
                    return Err(Refused::BadValue(format!(
                        "직선 이동의 빠르기는 0보다 크다: {v} m/s"
                    )));
                }
            };
            let pose = flange_target(context, start, goal)?;
            let trajectory = move_line(
                &context.kinematics,
                &pose,
                start,
                &context.limits,
                motion,
                &tool,
                context.period,
            )
            .map_err(Refused::Blocked)?;
            let last = &trajectory
                .points
                .last()
                .ok_or_else(|| Refused::Blocked("직선 이동의 궤적이 비었다".to_owned()))?
                .1;
            let end: [f64; 6] = std::array::from_fn(|k| last[k]);
            Ok(LegPlan {
                kind: LegKind::Line,
                trajectory,
                end,
                via: None,
                corners: Vec::new(),
            })
        }
    }
}

/// 관절 이동의 끝 자세: 관절 각은 한계를 보고, 끝점 자세는 앞 자세에 가장 가까운 IK 해로 푼다.
fn joint_target(
    context: &Context,
    start: &[f64; 6],
    goal: &Goal,
    share: Share,
) -> Result<[f64; 6], Refused> {
    share
        .check()
        .map_err(|why| Refused::BadValue(format!("관절 이동의 {why}")))?;
    match goal {
        Goal::Joints(q) => {
            check_joints(context, q)?;
            Ok(*q)
        }
        other => {
            let pose = flange_target(context, start, other)?;
            closest_solution(&context.kinematics, &pose, start, &context.limits)
                .ok_or_else(|| Refused::Blocked("자세에 닿는 해가 관절 한계 안에 없다".to_owned()))
        }
    }
}

/// 궤적 둘을 잇는다: 뒤 궤적의 시각을 앞 궤적의 끝 시각만큼 민다 (뒤의 첫 점은 앞의 끝 점과 같아 뺀다).
fn join(first: Trajectory, last: Trajectory) -> Trajectory {
    let offset = first.points.last().map_or(0.0, |(t, _)| *t);
    let mut points = first.points;
    points.extend(
        last.points
            .into_iter()
            .skip(1)
            .map(|(t, q)| (t + offset, q)),
    );
    Trajectory { points }
}

/// 관절 각 목표: 수이고 소프트 한계 안이다.
fn check_joints(context: &Context, q: &[f64; 6]) -> Result<(), Refused> {
    if q.iter().any(|v| !v.is_finite()) {
        return Err(Refused::BadValue(format!(
            "관절 각에 수가 아닌 값이 있다: {q:?}"
        )));
    }
    for ((name, angle), (low, high)) in JOINT_NAMES.iter().zip(q).zip(&context.limits) {
        if *angle < low - 1e-9 || *angle > high + 1e-9 {
            return Err(Refused::Blocked(format!(
                "{name} {:.1}°가 소프트 한계 {:.1}° ~ {:.1}° 밖이다",
                angle.to_degrees(),
                low.to_degrees(),
                high.to_degrees()
            )));
        }
    }
    Ok(())
}

/// 목표를 플랜지 자세로 바꾼다. 끝점 자세는 같은 방향에서 끝점만큼 물린 자리다.
fn flange_target(context: &Context, start: &[f64; 6], goal: &Goal) -> Result<Pose, Refused> {
    let kinematics = &context.kinematics;
    match goal {
        Goal::Joints(q) => {
            check_joints(context, q)?;
            Ok(kinematics.forward(q))
        }
        Goal::Tool(pose) => {
            let finite = pose.position.iter().all(|v| v.is_finite())
                && pose.rotation.iter().flatten().all(|v| v.is_finite());
            if !finite {
                return Err(Refused::BadValue(
                    "끝점 자세에 수가 아닌 값이 있다".to_owned(),
                ));
            }
            Ok(kinematics.flange_for_tool(pose))
        }
        Goal::Offset { tool_frame, offset } => {
            if offset.iter().any(|v| !v.is_finite()) {
                return Err(Refused::BadValue(format!(
                    "옮길 거리에 수가 아닌 값이 있다: {offset:?}"
                )));
            }
            let flange = kinematics.forward(start);
            let shift: Vec3 = if *tool_frame {
                std::array::from_fn(|i| {
                    (0..3)
                        .map(|j| flange.rotation[i][j] * offset[j])
                        .sum::<f64>()
                })
            } else {
                *offset
            };
            Ok(Pose {
                rotation: flange.rotation,
                position: std::array::from_fn(|i| flange.position[i] + shift[i]),
            })
        }
    }
}

/// 토막 하나: (시작, 끝, 다리의 몫에서 시작, 끝).
type Piece = ([f64; 6], [f64; 6], f64, f64);

/// 다리의 길을 관절 공간의 곧은 토막으로 나눈다.
fn pieces(planned: &LegPlan, start: &[f64; 6]) -> Vec<Piece> {
    let end = planned.end;
    let far = |a: &[f64; 6], b: &[f64; 6]| {
        a.iter()
            .zip(b)
            .fold(0.0_f64, |m, (x, y)| m.max((x - y).abs()))
    };
    match (planned.kind, planned.via) {
        (LegKind::Blend, _) => {
            // 꼭짓점을 곧게 이은 토막 (몫은 토막마다 가장 많이 간 관절의 각으로 나눈다)
            let corners = &planned.corners;
            let steps: Vec<f64> = corners
                .windows(2)
                .map(|pair| far(&pair[0], &pair[1]))
                .collect();
            let total: f64 = steps.iter().sum();
            let mut done = 0.0;
            let mut cuts = Vec::with_capacity(steps.len());
            for (pair, step) in corners.windows(2).zip(&steps) {
                let share = |value: f64| if total > 0.0 { value / total } else { 1.0 };
                cuts.push((pair[0], pair[1], share(done), share(done + step)));
                done += step;
            }
            if cuts.is_empty() {
                cuts.push((*start, end, 0.0, 1.0));
            }
            cuts
        }
        (LegKind::Joint, None) => vec![(*start, end, 0.0, 1.0)],
        (LegKind::Joint, Some(via)) => {
            // 다가가는 자리까지와 거기서 끝까지 (몫은 가장 많이 간 관절의 각으로 나눈다)
            let (one, two) = (far(start, &via), far(&via, &end));
            let split = if one + two > 0.0 {
                one / (one + two)
            } else {
                0.5
            };
            vec![(*start, via, 0.0, split), (via, end, split, 1.0)]
        }
        (LegKind::Line, _) => {
            // 궤적의 점을 따라가며 관절이 LINE_CHECK_STEP만큼 움직일 때마다 끊는다
            let points = &planned.trajectory.points;
            let last = points.len().saturating_sub(1).max(1);
            let mut cuts = Vec::new();
            let mut from = *start;
            let mut from_index = 0;
            for (index, (_, q)) in points.iter().enumerate().skip(1) {
                let here: [f64; 6] = std::array::from_fn(|k| q[k]);
                let moved = here
                    .iter()
                    .zip(&from)
                    .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
                if moved >= LINE_CHECK_STEP || index == last {
                    let share = |i: usize| i as f64 / last as f64;
                    cuts.push((from, here, share(from_index), share(index)));
                    from = here;
                    from_index = index;
                }
            }
            if cuts.is_empty() {
                cuts.push((*start, end, 0.0, 1.0));
            }
            cuts
        }
    }
}

/// 토막들을 부딪힘 검사로 본다: 가장 가까웠던 거리 [mm]와 그 글, 막히면 어디서 무엇과인지.
fn check_pieces(model: &Model, pieces: &[Piece]) -> Result<(f32, String), String> {
    let mut closest: Option<crate::collision::Nearest> = None;
    // 이어지는 토막: 앞 토막의 마지막 자세에서 가장 가까웠던 짝으로 처음 창을 좁힌다 (답은 같다)
    let mut hint = None;
    for (from, to, begin, finish) in pieces {
        let (result, last) = model.check_move_after(from, to, hint);
        hint = last;
        match result {
            Ok(report) => {
                if closest.is_none_or(|c| report.nearest.distance < c.distance) {
                    closest = Some(report.nearest);
                }
            }
            Err(blocked) => {
                let fraction = begin + blocked.fraction * (finish - begin);
                return Err(format!(
                    "길의 {:.0}% 자리에서 {}",
                    fraction * 100.0,
                    model.describe(&blocked.nearest)
                ));
            }
        }
    }
    Ok(closest.map_or_else(
        || (f32::INFINITY, "움직이지 않는다".to_owned()),
        |c| (c.distance, model.describe(&c)),
    ))
}

/// 계획하는 일꾼: 실물은 스레드, 시험은 맡긴 자리.
pub struct Worker {
    work: Work,
}

enum Work {
    Inline {
        context: Box<Context>,
        done: VecDeque<(u64, Outcome)>,
    },
    Thread {
        jobs: Sender<Job>,
        results: Receiver<(u64, Outcome)>,
    },
}

impl Worker {
    /// 맡긴 자리에서 바로 계획한다 (시험).
    pub fn inline(context: Context) -> Self {
        Self {
            work: Work::Inline {
                context: Box::new(context),
                done: VecDeque::new(),
            },
        }
    }

    /// 계획 스레드를 띄운다. 스레드는 실행 루프의 코어를 피하고, 맡길 줄이 닫히면(이 값이 사라지면) 끝난다. 실행 루프
    /// 스레드가 아닌 곳에서 부른다: 새 스레드는 부른 스레드의 실시간 설정을 물려받는다.
    pub fn spawn(context: Context) -> Result<Self, String> {
        let (jobs, inbox) = mpsc::channel::<Job>();
        let (outbox, results) = mpsc::channel();
        thread::Builder::new()
            .name("motion".to_owned())
            .spawn(move || {
                crate::system::avoid_loop_cpu();
                loop {
                    match inbox.try_recv() {
                        Ok(job) => {
                            let outcome = plan(&context, &job);
                            if outbox.send((job.id, outcome)).is_err() {
                                break;
                            }
                        }
                        Err(TryRecvError::Empty) => thread::sleep(POLL),
                        Err(TryRecvError::Disconnected) => break,
                    }
                }
            })
            .map_err(|e| format!("이동 계획 스레드를 띄우지 못했다: {e}"))?;
        Ok(Self {
            work: Work::Thread { jobs, results },
        })
    }

    /// 일을 맡긴다 (기다리지 않는다).
    pub fn request(&mut self, job: Job) -> Result<(), String> {
        match &mut self.work {
            Work::Inline { context, done } => {
                let outcome = plan(context, &job);
                done.push_back((job.id, outcome));
                Ok(())
            }
            Work::Thread { jobs, .. } => jobs
                .send(job)
                .map_err(|_| "이동 계획 스레드가 멈췄다".to_owned()),
        }
    }

    /// 끝난 일이 있으면 하나를 받는다 (기다리지 않는다). 맡긴 차례대로 온다.
    pub fn poll(&mut self) -> Option<(u64, Outcome)> {
        match &mut self.work {
            Work::Inline { done, .. } => done.pop_front(),
            Work::Thread { results, .. } => results.try_recv().ok(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::installation::{Installation, TEST_INSTALLATION};
    use crate::settings::TEST_J3;

    /// 시험용 여섯 관절: 시험의 J3 설정을 관절마다 넓은 한계로 복제한다
    fn context() -> Context {
        context_with_j4("")
    }

    /// [`context`]에 J4의 키를 더한다
    fn context_with_j4(j4: &str) -> Context {
        let mut text = TEST_J3.to_owned();
        for (id, name) in [(1, "j1"), (2, "j2"), (4, "j4"), (5, "j5"), (6, "j6")] {
            let extra = if name == "j4" { j4 } else { "" };
            text.push_str(&format!(
                "\n[joints.{name}]\nid = {id}\nmodel = \"STS3250\"\nsoft_limits_deg = [-150, 150]\npin_deg = 0\n{extra}\n"
            ));
        }
        let installation = Installation::parse(TEST_INSTALLATION).unwrap();
        let settings = Settings::parse(&text).unwrap().install(&installation);
        Context::from_settings(&settings, None, 0.01).unwrap()
    }

    #[test]
    fn manual_mode_plans_with_the_human_limits() {
        // J4만 45°/s, 90°/s², 450°/s³로 올렸다: 자동 이동은 그 한계로, 수동 모드는 실행 루프 값(30°/s)으로 간다
        let context = context_with_j4(
            "max_speed_deg_s = 45\nmax_acceleration_deg_s2 = 90\nmax_jerk_deg_s3 = 450",
        );
        assert!((context.motion.velocity[3] - 45f64.to_radians()).abs() < 1e-12);
        assert!((context.human.velocity[3] - 30f64.to_radians()).abs() < 1e-12);
        assert_eq!(context.motion.velocity[0], context.human.velocity[0]);
        let mut goal = START;
        goal[3] += 1.5;
        let fastest = |human: bool| {
            let mut job = job(
                START,
                vec![vec![Leg::Joint {
                    goal: Goal::Joints(goal),
                    share: Share::uniform(1.0),
                }]],
            );
            job.human = human;
            let planned = plan(&context, &job).unwrap();
            let points = &planned.legs[0].points;
            let peak = points
                .windows(2)
                .map(|pair| (pair[1].1[3] - pair[0].1[3]).abs() / (pair[1].0 - pair[0].0))
                .fold(0.0_f64, f64::max);
            (peak.to_degrees(), points.last().unwrap().0)
        };
        let (automatic, automatic_s) = fastest(false);
        let (manual, manual_s) = fastest(true);
        assert!((44.0..=45.0 + 1e-6).contains(&automatic), "{automatic}");
        assert!((29.0..=30.0 + 1e-6).contains(&manual), "{manual}");
        assert!(manual_s > automatic_s * 1.3, "{manual_s} {automatic_s}");
    }

    fn job(start: [f64; 6], routes: Vec<Vec<Leg>>) -> Job {
        Job {
            id: 7,
            start,
            routes,
            human: false,
        }
    }

    const START: [f64; 6] = [0.1, 0.3, 1.2, 0.4, 1.2, 0.2];

    /// 부딪힘 모델이 없으면(시험대) 잣대가 없어 블렌드한 다리를 경유 자세마다 서는 관절 이동으로 푼다: `blend_mm`
    /// 0인 경유 자세 묶음과 같다 (정밀하게 서기도 마지막 자세에 같이 붙는다).
    #[test]
    fn without_a_model_a_blend_stops_at_each_waypoint() {
        let context = context();
        let goals = [
            [0.2, 0.4, 1.1, 0.5, 1.1, 0.3],
            [0.0, 0.5, 1.0, 0.6, 1.0, 0.1],
        ];
        let share = Share::uniform(0.5);
        for precise in [false, true] {
            let blended = plan(
                &context,
                &job(
                    START,
                    vec![vec![Leg::Blend {
                        goals: goals.to_vec(),
                        share,
                        blend: 20.0,
                        precise,
                    }]],
                ),
            )
            .unwrap();
            let last = Goal::Joints(goals[1]);
            let stopping = plan(
                &context,
                &job(
                    START,
                    vec![vec![
                        Leg::Joint {
                            goal: Goal::Joints(goals[0]),
                            share,
                        },
                        if precise {
                            Leg::Precise { goal: last, share }
                        } else {
                            Leg::Joint { goal: last, share }
                        },
                    ]],
                ),
            )
            .unwrap();
            assert_eq!(blended, stopping, "{precise}");
        }
    }

    #[test]
    fn joint_legs_chain_and_end_where_they_aim() {
        let context = context();
        let mid = [0.2, 0.4, 1.1, 0.5, 1.1, 0.3];
        let goal = [0.0, 0.5, 1.0, 0.6, 1.0, 0.1];
        let planned = plan(
            &context,
            &job(
                START,
                vec![vec![
                    Leg::Joint {
                        goal: Goal::Joints(mid),
                        share: Share::uniform(0.5),
                    },
                    Leg::Joint {
                        goal: Goal::Joints(goal),
                        share: Share::uniform(1.0),
                    },
                ]],
            ),
        )
        .unwrap();
        assert_eq!(planned.route, 0);
        assert_eq!(planned.legs.len(), 2);
        assert_eq!(planned.end, goal);
        assert_eq!(planned.legs[0].points[0].1, START.to_vec());
        assert_eq!(planned.legs[1].points[0].1, mid.to_vec());
        assert_eq!(planned.legs[1].points.last().unwrap().1, goal.to_vec());
        assert_eq!(planned.nearest, "부딪힘 검사를 하지 않았다");
    }

    #[test]
    fn bad_values_and_unreachable_goals_are_told_apart() {
        let context = context();
        let joint = |goal: [f64; 6], speed: f64| {
            plan(
                &context,
                &job(
                    START,
                    vec![vec![Leg::Joint {
                        goal: Goal::Joints(goal),
                        share: Share::uniform(speed),
                    }]],
                ),
            )
        };
        assert!(matches!(joint(START, 0.0), Err(Refused::BadValue(_))));
        assert!(matches!(joint(START, 1.5), Err(Refused::BadValue(_))));
        let mut nan = START;
        nan[2] = f64::NAN;
        assert!(matches!(joint(nan, 0.5), Err(Refused::BadValue(_))));
        // j3의 소프트 한계는 -30° ~ 118°다
        let mut far = START;
        far[2] = 2.5;
        let Err(Refused::Blocked(why)) = joint(far, 0.5) else {
            panic!("막혀야 한다");
        };
        assert!(why.contains("j3") && why.contains("소프트 한계"), "{why}");
        assert!(matches!(
            plan(&context, &job(START, Vec::new())),
            Err(Refused::BadValue(_))
        ));
        assert!(matches!(
            plan(
                &context,
                &job(
                    START,
                    vec![vec![Leg::Line {
                        goal: Goal::Offset {
                            tool_frame: false,
                            offset: [0.0, 0.0, 0.01]
                        },
                        speed: Some(-1.0)
                    }]]
                )
            ),
            Err(Refused::BadValue(_))
        ));
    }

    #[test]
    fn the_first_route_that_passes_is_chosen() {
        let context = context();
        let mut far = START;
        far[2] = 2.5;
        let planned = plan(
            &context,
            &job(
                START,
                vec![
                    vec![Leg::Joint {
                        goal: Goal::Joints(far),
                        share: Share::uniform(0.5),
                    }],
                    vec![Leg::Joint {
                        goal: Goal::Joints([0.0, 0.5, 1.0, 0.6, 1.0, 0.1]),
                        share: Share::uniform(0.5),
                    }],
                ],
            ),
        )
        .unwrap();
        assert_eq!(planned.route, 1);
        // 다 막히면 후보마다 까닭을 낸다
        let Err(Refused::Blocked(why)) = plan(
            &context,
            &job(
                START,
                vec![
                    vec![Leg::Joint {
                        goal: Goal::Joints(far),
                        share: Share::uniform(0.5),
                    }],
                    vec![
                        Leg::Joint {
                            goal: Goal::Joints(START),
                            share: Share::uniform(0.5),
                        },
                        Leg::Joint {
                            goal: Goal::Joints(far),
                            share: Share::uniform(0.5),
                        },
                    ],
                ],
            ),
        ) else {
            panic!("막혀야 한다");
        };
        assert!(
            why.contains("길 1:") && why.contains("길 2: 2번째 다리에서"),
            "{why}"
        );
    }

    #[test]
    fn offsets_move_the_tool_point_straight_in_the_chosen_frame() {
        let context = context();
        let kinematics = &context.kinematics;
        let before = kinematics.tool_pose(&START);
        for (tool_frame, offset) in [(false, [0.0, 0.0, 0.02]), (true, [0.0, 0.0, 0.02])] {
            let planned = plan(
                &context,
                &job(
                    START,
                    vec![vec![Leg::Line {
                        goal: Goal::Offset { tool_frame, offset },
                        speed: Some(0.005),
                    }]],
                ),
            )
            .unwrap();
            let after = kinematics.tool_pose(&planned.end);
            let expected: Vec3 = if tool_frame {
                std::array::from_fn(|i| before.position[i] + before.rotation[i][2] * 0.02)
            } else {
                std::array::from_fn(|i| before.position[i] + offset[i])
            };
            for i in 0..3 {
                assert!(
                    (after.position[i] - expected[i]).abs() < 1e-6,
                    "{tool_frame}: {:?} {expected:?}",
                    after.position
                );
            }
            // 5 mm/s로 20 mm: 4초 남짓 (가속과 감속)
            let seconds = planned.legs[0].points.last().unwrap().0;
            assert!((4.0..5.0).contains(&seconds), "{seconds}");
            // 끝점은 곧은 선 위에 있다 (방향이 그대로라 끝점도 곧게 간다)
            for (_, q) in &planned.legs[0].points {
                let q: [f64; 6] = std::array::from_fn(|k| q[k]);
                let p = kinematics.tool_pose(&q).position;
                let along: Vec3 = std::array::from_fn(|i| p[i] - before.position[i]);
                let direction: Vec3 =
                    std::array::from_fn(|i| (expected[i] - before.position[i]) / 0.02);
                let t = (0..3).map(|i| along[i] * direction[i]).sum::<f64>();
                let off = (0..3)
                    .map(|i| (along[i] - t * direction[i]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                assert!(off < 1e-5, "선에서 {off} m 벗어났다");
            }
        }
    }

    #[test]
    fn a_tool_pose_goal_is_reached_by_the_tool_point() {
        let context = context();
        let kinematics = &context.kinematics;
        let goal_q = [0.0, 0.5, 1.0, 0.6, 1.0, 0.1];
        let target = kinematics.tool_pose(&goal_q);
        for leg in [
            Leg::Joint {
                goal: Goal::Tool(target),
                share: Share::uniform(0.5),
            },
            Leg::Line {
                goal: Goal::Tool(target),
                speed: None,
            },
        ] {
            let planned = plan(&context, &job(START, vec![vec![leg.clone()]])).unwrap();
            let reached = kinematics.tool_pose(&planned.end);
            for i in 0..3 {
                assert!(
                    (reached.position[i] - target.position[i]).abs() < 1e-6,
                    "{leg:?}: {:?} {:?}",
                    reached.position,
                    target.position
                );
            }
        }
    }

    #[test]
    fn the_thread_worker_answers_in_order() {
        let mut worker = Worker::spawn(context()).unwrap();
        for id in 1..=3 {
            worker
                .request(Job {
                    id,
                    start: START,
                    routes: vec![vec![Leg::Joint {
                        goal: Goal::Joints([0.0, 0.5, 1.0, 0.6, 1.0, 0.1]),
                        share: Share::uniform(0.5),
                    }]],
                    human: false,
                })
                .unwrap();
        }
        let mut got = Vec::new();
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while got.len() < 3 && std::time::Instant::now() < deadline {
            match worker.poll() {
                Some((id, outcome)) => {
                    assert!(outcome.is_ok());
                    got.push(id);
                }
                None => thread::sleep(Duration::from_millis(1)),
            }
        }
        assert_eq!(got, [1, 2, 3]);
        let mut inline = Worker::inline(context());
        assert!(inline.poll().is_none());
        inline
            .request(job(
                START,
                vec![vec![Leg::Joint {
                    goal: Goal::Joints(START),
                    share: Share::uniform(1.0),
                }]],
            ))
            .unwrap();
        assert_eq!(inline.poll().map(|(id, _)| id), Some(7));
    }
}
