//! 경로 계획 (docs/decisions/0033-planning-and-simulation.md의 만드는 순서 3): 관절 이동, 자세로 가기, 직선
//! 이동. 궤적은 모두 저크를 제한하고(관절 이동은 rsruckig, 직선 이동은 [`crate::timing`]), 실행 루프의 박자마다
//! 점 하나다. 실행 루프가 실행 전에 한계를 다시 본다 (0009).

use std::f64::consts::PI;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread;

use rsruckig::prelude::*;

use crate::kinematics::{Kinematics, Pose, PoseLine, wrap};
use crate::runloop::Trajectory;
use crate::settings::{JOINT_NAMES, JointMotion, LoopSettings, Settings};
use crate::timing::{FINE, time_path};

/// 궤적이 이보다 길면 만들지 않는다 (박자 수). 100 Hz로 10분이다.
const MAX_POINTS: usize = 60_000;
/// 직선 이동에서 길 전체를 미리 볼 때 IK를 푸는 간격: 손끝이 이만큼 [m] 가거나 [rad] 돌 때마다 (0.1 mm, 0.1°)
const LINE_STEP: f64 = 1e-4;
const LINE_STEP_ANGLE: f64 = 0.1 * PI / 180.0;
/// 직선 이동에서 IK를 이어 풀 때 한 걸음에 관절이 이보다 많이 바뀌면 해가 끊긴 것으로 본다 [rad] (5°)
const LINE_JUMP: f64 = 5.0 * PI / 180.0;

/// 관절 이동의 한계 (관절마다, rad와 s).
#[derive(Debug, Clone, PartialEq)]
pub struct MotionLimits {
    /// 속도 [rad/s]
    pub velocity: Vec<f64>,
    /// 가속 [rad/s²]
    pub acceleration: Vec<f64>,
    /// 저크 [rad/s³]
    pub jerk: Vec<f64>,
}

impl MotionLimits {
    /// 관절마다 이동 한계에서 (관절 순서대로).
    pub fn of(motions: &[JointMotion]) -> Self {
        Self {
            velocity: motions.iter().map(|m| m.speed).collect(),
            acceleration: motions.iter().map(|m| m.acceleration).collect(),
            jerk: motions.iter().map(|m| m.jerk).collect(),
        }
    }

    /// 로봇 설정의 관절들 (준 차례대로): 관절마다 한계 (0032의 관절마다 이동 한계). `human`이면 사람 쪽(조그, 수동
    /// 모드)의 한계다 ([`LoopSettings::human`]).
    pub fn for_joints(settings: &Settings, names: &[&str], human: bool) -> Result<Self, String> {
        let motions = names
            .iter()
            .map(|name| {
                let joint = settings
                    .joint(name)
                    .ok_or_else(|| format!("로봇 설정에 {name}이 없다"))?;
                let run = &settings.run_loop;
                Ok(if human {
                    run.human(&joint.limits)
                } else {
                    run.motion(&joint.limits)
                })
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(Self::of(&motions))
    }

    /// 팔 관절 J1 ~ J6 ([`MotionLimits::for_joints`]).
    pub fn arm(settings: &Settings, human: bool) -> Result<Self, String> {
        Self::for_joints(settings, &JOINT_NAMES, human)
    }

    /// 모든 관절이 같은 한계다 (시험).
    pub fn same(joints: usize, velocity: f64, acceleration: f64, jerk: f64) -> Self {
        Self {
            velocity: vec![velocity; joints],
            acceleration: vec![acceleration; joints],
            jerk: vec![jerk; joints],
        }
    }

    /// 빠르기 몫을 곱한 한계: 속도에 속도 몫, 가속과 저크에 가속 몫 (가속이 붙는 시간은 그대로다).
    pub fn scaled(&self, share: Share) -> Self {
        let scale =
            |values: &[f64], factor: f64| values.iter().map(|value| value * factor).collect();
        Self {
            velocity: scale(&self.velocity, share.speed),
            acceleration: scale(&self.acceleration, share.accel),
            jerk: scale(&self.jerk, share.accel),
        }
    }
}

/// 관절 이동의 빠르기 (0032의 관절마다 이동 한계 4): 관절마다 한계에 곱하는 몫. UR의 movej가 속도와 가속을 이동마다
/// 받는 것과 같다. 든 채 나르는 이동은 속도는 두고 가속만 낮춘다.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Share {
    /// 속도에 곱한다 (0보다 크고 1 이하)
    pub speed: f64,
    /// 가속과 저크에 곱한다 (0보다 크고 1 이하)
    pub accel: f64,
}

impl Share {
    /// 속도와 가속에 같은 몫 (지금까지의 빠르기 하나).
    pub fn uniform(share: f64) -> Self {
        Self {
            speed: share,
            accel: share,
        }
    }

    /// 버스의 빠르기 [%]: 없으면 100, 가속 몫이 없으면 속도 몫이다. 둘 다 0보다 크고 100 이하다.
    pub fn from_percent(speed: Option<f64>, accel: Option<f64>) -> Result<Self, String> {
        let speed = speed.unwrap_or(100.0);
        let accel = accel.unwrap_or(speed);
        let share = Self {
            speed: speed / 100.0,
            accel: accel / 100.0,
        };
        share.check().map_err(|_| {
            format!("관절 이동의 빠르기와 가속 몫은 0보다 크고 100 이하 [%]다: {speed}, {accel}")
        })?;
        Ok(share)
    }

    /// 두 몫이 0보다 크고 1 이하인지 본다.
    pub fn check(&self) -> Result<(), String> {
        let valid = |v: f64| v.is_finite() && v > 0.0 && v <= 1.0;
        if valid(self.speed) && valid(self.accel) {
            Ok(())
        } else {
            Err(format!(
                "빠르기와 가속 몫은 0보다 크고 1 이하다: {}, {}",
                self.speed, self.accel
            ))
        }
    }
}

/// 관절 이동: `start`에서 `goal`까지 멈춘 채 시작해 멈춘 채 끝나고, 모든 관절이 같이 끝난다. 점은 `period`마다
/// 하나이고 마지막 점은 `goal` 그대로다.
///
/// 관절 공간의 곧은 길로 간다 (모든 관절이 같은 모양의 속도 곡선을 따른다, rsruckig의 위상 맞춤). 관절마다 따로
/// 빠르게 가면 길이 휘어서, 시작과 목표만으로는 지나는 길을 알 수 없다 (0033).
pub fn move_joints(
    start: &[f64],
    goal: &[f64],
    limits: &MotionLimits,
    period: f64,
) -> Result<Trajectory, String> {
    let n = start.len();
    let sizes = [
        goal.len(),
        limits.velocity.len(),
        limits.acceleration.len(),
        limits.jerk.len(),
    ];
    if n == 0 || sizes.iter().any(|&size| size != n) {
        return Err(format!(
            "관절 수가 맞지 않는다: 시작 {n}, 목표와 한계 {sizes:?}"
        ));
    }
    let positive = |values: &[f64]| values.iter().all(|v| v.is_finite() && *v > 0.0);
    if !(period.is_finite() && period > 0.0)
        || !positive(&limits.velocity)
        || !positive(&limits.acceleration)
        || !positive(&limits.jerk)
    {
        return Err("박자 길이와 한계는 0보다 크다".to_owned());
    }
    if start.iter().chain(goal).any(|v| !v.is_finite()) {
        return Err("관절 각에 수가 아닌 값이 있다".to_owned());
    }
    let mut otg = Ruckig::<0, ThrowErrorHandler>::new(Some(n), period);
    let mut input = InputParameter::new(Some(n));
    input.synchronization = Synchronization::Phase;
    let mut output = OutputParameter::new(Some(n));
    for i in 0..n {
        input.current_position[i] = start[i];
        input.target_position[i] = goal[i];
        input.max_velocity[i] = limits.velocity[i];
        input.max_acceleration[i] = limits.acceleration[i];
        input.max_jerk[i] = limits.jerk[i];
    }
    let mut points = vec![(0.0, start.to_vec())];
    loop {
        let result = otg
            .update(&input, &mut output)
            .map_err(|e| format!("궤적을 만들지 못했다: {e:?}"))?;
        let time = points.len() as f64 * period;
        points.push((time, (0..n).map(|i| output.new_position[i]).collect()));
        match result {
            RuckigResult::Working => output.pass_to_input(&mut input),
            RuckigResult::Finished => break,
            other => return Err(format!("궤적을 만들지 못했다: {other:?}")),
        }
        if points.len() > MAX_POINTS {
            return Err(format!("궤적이 박자 {MAX_POINTS}개보다 길다"));
        }
    }
    if let Some((_, last)) = points.last_mut() {
        last.copy_from_slice(goal);
    }
    Ok(Trajectory { points })
}

/// 관절 이동을 계산하는 곳. 실행 루프는 계산한 궤적을 받기만 한다 (0032의 궤적 실행):
///
/// - 계산 스레드([`Planner::spawn`]): 실물의 실행 명령. 궤적은 박자마다 점 하나라 계산이 움직임 길이에 비례하는데,
///   실행 루프 스레드는 그 계산을 기다리지 않는다 (2026-11-28 처음 전원: 34 ~ 43초짜리 움직임을 실행 루프 안에서
///   계산해 다음 박자가 2.6 ~ 5.8 ms 늦게 깼다).
/// - 그 자리에서([`Planner::inline`]): 시험과 시뮬레이션. 맡긴 박자에 결과가 나와 박자 수가 늘 같다.
///
/// 한 번에 하나만 맡는다: 결과를 받기 전에 다시 맡기면 거절한다. 한계와 거기에 곱할 빠르기는 맡길 때마다 준다
/// (시험 순서는 움직이기마다 빠르기가 다르고, 조그는 사람 쪽 한계다).
pub struct Planner {
    work: Work,
    /// 맡긴 계산의 결과를 아직 받지 않았다
    pending: bool,
    /// 버린 계산 가운데 결과가 아직 오지 않은 수 (스레드): 오면 받아서 버린다
    stale: usize,
}

/// 계산 스레드에 맡기는 일: 시작, 목표, 빠르기를 곱한 한계
type Job = (Vec<f64>, Vec<f64>, MotionLimits);

enum Work {
    Inline {
        period: f64,
        done: Option<Result<Trajectory, String>>,
    },
    Thread {
        requests: Sender<Job>,
        results: Receiver<Result<Trajectory, String>>,
    },
}

impl Planner {
    /// 맡긴 자리에서 바로 계산한다.
    pub fn inline(period: f64) -> Self {
        Self {
            work: Work::Inline { period, done: None },
            pending: false,
            stale: 0,
        }
    }

    /// 계산 스레드를 띄운다. 스레드는 실행 루프의 코어를 피하고, 이 값이 사라지면(맡길 줄이 닫히면) 끝난다. 실행
    /// 루프 스레드가 아닌 곳에서 부른다: 새 스레드는 부른 스레드의 실시간 설정(코어, 우선순위)을 물려받는다.
    pub fn spawn(period: f64) -> Result<Self, String> {
        let (requests, jobs) = mpsc::channel::<Job>();
        let (done, results) = mpsc::channel();
        thread::Builder::new()
            .name("planner".to_owned())
            .spawn(move || {
                crate::system::avoid_loop_cpu();
                for (start, goal, limits) in jobs {
                    let planned = move_joints(&start, &goal, &limits, period);
                    if done.send(planned).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| format!("계획 스레드를 띄우지 못했다: {e}"))?;
        Ok(Self {
            work: Work::Thread { requests, results },
            pending: false,
            stale: 0,
        })
    }

    /// `start`에서 `goal`까지의 관절 이동([`move_joints`])을 `limits`에 빠르기 몫 `share`를 곱한 한계로 맡긴다.
    pub fn request(
        &mut self,
        start: &[f64],
        goal: &[f64],
        limits: &MotionLimits,
        share: Share,
    ) -> Result<(), String> {
        if self.pending {
            return Err("앞서 맡긴 계산의 결과를 아직 받지 않았다".to_owned());
        }
        share.check()?;
        let limits = limits.scaled(share);
        match &mut self.work {
            Work::Inline { period, done } => {
                *done = Some(move_joints(start, goal, &limits, *period));
            }
            Work::Thread { requests, .. } => requests
                .send((start.to_vec(), goal.to_vec(), limits))
                .map_err(|_| "계획 스레드가 멈췄다".to_owned())?,
        }
        self.pending = true;
        Ok(())
    }

    /// 맡긴 계산을 버린다: 결과가 오면 받지 않고 버리며, 바로 다음 계산을 맡을 수 있다 (컨트롤러 서비스에서 조그를
    /// 끊고 다시 시작할 때).
    pub fn cancel(&mut self) {
        if self.pending {
            match &mut self.work {
                Work::Inline { done, .. } => *done = None,
                Work::Thread { .. } => self.stale += 1,
            }
            self.pending = false;
        }
    }

    /// 맡긴 계산이 끝났으면 그 결과. 기다리지 않는다.
    pub fn poll(&mut self) -> Option<Result<Trajectory, String>> {
        // 버린 계산의 결과는 맡긴 차례대로 먼저 오므로 받아서 버린다
        if let Work::Thread { results, .. } = &mut self.work {
            while self.stale > 0 {
                match results.try_recv() {
                    Ok(_) => self.stale -= 1,
                    Err(_) => break,
                }
            }
        }
        if !self.pending || self.stale > 0 {
            return None;
        }
        let result = match &mut self.work {
            Work::Inline { done, .. } => done.take(),
            Work::Thread { results, .. } => match results.try_recv() {
                Ok(result) => Some(result),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => Some(Err("계획 스레드가 멈췄다".to_owned())),
            },
        };
        if result.is_some() {
            self.pending = false;
        }
        result
    }
}

/// IK의 해 가운데 관절 한계 안이고 지금 관절 각에 가장 가까운 해 ([`Kinematics::closest_solution`]: 로봇 모듈의 길
/// 물음과 같이 쓰려고 기구학 크레이트에 둔다).
pub fn closest_solution(
    kinematics: &Kinematics,
    target: &Pose,
    current: &[f64; 6],
    limits: &[(f64, f64); 6],
) -> Option<[f64; 6]> {
    kinematics.closest_solution(target, current, limits)
}

/// 자세로 가기: 지금 관절 각에서 IK의 가장 가까운 해(관절 한계 안)까지 관절 이동한다.
pub fn move_to_pose(
    kinematics: &Kinematics,
    target: &Pose,
    current: &[f64; 6],
    limits: &[(f64, f64); 6],
    motion: &MotionLimits,
    period: f64,
) -> Result<Trajectory, String> {
    let goal = closest_solution(kinematics, target, current, limits)
        .ok_or_else(|| "자세에 닿는 해가 관절 한계 안에 없다".to_owned())?;
    move_joints(current, &goal, motion, period)
}

/// 직선 이동의 손끝 한계.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToolLimits {
    /// 선속도 [m/s]
    pub speed: f64,
    /// 각속도 [rad/s]
    pub rotation: f64,
}

impl ToolLimits {
    /// 로봇 설정의 실행 루프 기준값 (직교 조그와 같은 한계).
    pub fn from_settings(settings: &LoopSettings) -> Self {
        Self {
            speed: settings.max_tool_speed,
            rotation: settings.max_tool_rotation,
        }
    }
}

/// 직선 이동: 플랜지가 지금 자세에서 `target`까지 곧은 선을 따라가고, 방향은 가장 짧은 회전으로 고르게 바뀐다.
///
/// - 지금 해의 갈래(어깨, 팔꿈치, 손목)를 지키며 IK를 이어 푼다. 먼저 길 전체를 촘촘히 풀어, 닿지 않는 곳, 관절
///   한계 밖, 해가 끊기는 곳(특이 자세를 지남)이 있으면 거절한다.
/// - 언제 어디까지 갈지는 [`crate::timing`]이 정한다: 손끝 한계와 관절 한계 안에서, 관절 한계 때문에 늦춰야 하는
///   곳(특이 자세 가까이 등)만 늦추고 저크를 제한한다. 멈춘 채 시작해 멈춘 채 끝난다.
/// - 박자마다의 관절 각에서 속도·가속·저크를 다시 재어, 관절 한계를 넘으면 전체를 같은 비율로 늦춘다 (안전망).
pub fn move_line(
    kinematics: &Kinematics,
    target: &Pose,
    current: &[f64; 6],
    limits: &[(f64, f64); 6],
    motion: &MotionLimits,
    tool: &ToolLimits,
    period: f64,
) -> Result<Trajectory, String> {
    let sizes = [
        motion.velocity.len(),
        motion.acceleration.len(),
        motion.jerk.len(),
    ];
    if sizes.iter().any(|&size| size != 6) {
        return Err(format!("관절 한계는 여섯 관절의 수다: {sizes:?}"));
    }
    let positive = |values: &[f64]| values.iter().all(|v| v.is_finite() && *v > 0.0);
    if !(period.is_finite() && period > 0.0)
        || !positive(&motion.velocity)
        || !positive(&motion.acceleration)
        || !positive(&motion.jerk)
        || !positive(&[tool.speed, tool.rotation])
    {
        return Err("박자 길이와 한계는 0보다 크다".to_owned());
    }
    let finite = current
        .iter()
        .chain(&target.position)
        .chain(target.rotation.iter().flatten())
        .all(|v| v.is_finite());
    if !finite {
        return Err("관절 각이나 목표 자세에 수가 아닌 값이 있다".to_owned());
    }
    let line = PoseLine::new(&kinematics.forward(current), target);
    let (length, angle) = (line.length(), line.angle());
    if length < 1e-9 && angle < 1e-9 {
        return Ok(Trajectory {
            points: vec![(0.0, current.to_vec())],
        });
    }
    if kinematics.inverse(target).is_empty() {
        return Err("목표 자세에 팔이 닿지 않는다".to_owned());
    }
    // 길 전체를 촘촘히 풀어 본다 (도함수를 차분으로 구하려고 걸음은 둘 이상)
    let steps = ((length / LINE_STEP).max(angle / LINE_STEP_ANGLE).ceil() as usize).max(2);
    let mut path = Vec::with_capacity(steps + 1);
    path.push(*current);
    for k in 1..=steps {
        let u = k as f64 / steps as f64;
        let next = follow(kinematics, &line.at(u), &path[k - 1], u)?;
        path.push(next);
    }
    for (k, q) in path.iter().enumerate() {
        if let Some(i) = (0..6).find(|&i| !(limits[i].0..=limits[i].1).contains(&q[i])) {
            return Err(format!(
                "직선의 {:.0}% 자리에서 J{}가 관절 한계 밖이다 ({:.1}°)",
                100.0 * k as f64 / steps as f64,
                i + 1,
                q[i].to_degrees()
            ));
        }
    }
    // u에 대한 관절 각의 도함수 (안쪽은 가운데 차분, 양 끝은 옆 역의 값)
    let du = 1.0 / steps as f64;
    let mut dq = vec![[0.0; 6]; steps + 1];
    let mut ddq = vec![[0.0; 6]; steps + 1];
    for k in 1..steps {
        let (back, here, ahead) = (&path[k - 1], &path[k], &path[k + 1]);
        dq[k] = std::array::from_fn(|i| (ahead[i] - back[i]) / (2.0 * du));
        ddq[k] = std::array::from_fn(|i| (ahead[i] - 2.0 * here[i] + back[i]) / (du * du));
    }
    (dq[0], ddq[0]) = (dq[1], ddq[1]);
    (dq[steps], ddq[steps]) = (dq[steps - 1], ddq[steps - 1]);
    // 손끝 한계가 허락하는 u의 빠르기 [1/s]
    let mut tool_rate = f64::INFINITY;
    if length > 0.0 {
        tool_rate = tool_rate.min(tool.speed / length);
    }
    if angle > 0.0 {
        tool_rate = tool_rate.min(tool.rotation / angle);
    }
    let samples = time_path(&dq, &ddq, du, tool_rate, motion, period)?;
    // 박자마다 뽑아 IK를 이어 풀고, 관절 한계를 넘으면 전체를 같은 비율로 늦춰 다시 뽑는다
    let last = (samples.len() - 1) as f64;
    let mut scale = 1.0_f64;
    for _ in 0..4 {
        let ticks = (last * FINE * scale / period).ceil() as usize;
        if ticks > MAX_POINTS {
            return Err(format!("궤적이 박자 {MAX_POINTS}개보다 길다"));
        }
        let mut points = vec![*current];
        for tick in 1..=ticks {
            let at = (tick as f64 * period / scale / FINE).min(last);
            let (low, high) = (
                at.floor() as usize,
                (at.ceil() as usize).min(samples.len() - 1),
            );
            let u = if tick == ticks {
                1.0
            } else {
                samples[low] + (samples[high] - samples[low]) * (at - low as f64)
            };
            let next = follow(kinematics, &line.at(u), &points[points.len() - 1], u)?;
            points.push(next);
        }
        let over = excess(&points, motion, period);
        if over <= 1.0 {
            let points = points
                .iter()
                .enumerate()
                .map(|(n, q)| (n as f64 * period, q.to_vec()))
                .collect();
            return Ok(Trajectory { points });
        }
        scale *= over * 1.01;
    }
    Err("직선 이동을 관절 한계 안으로 늦추지 못했다".to_owned())
}

/// 직선 위 자세의 IK 해 가운데 `previous`에서 이어지는 해: 관절마다 2π 차이 나는 각 가운데 가장 가까운 것으로
/// 맞춘 해 가운데 가장 가까운 것. 해가 없거나 관절이 [`LINE_JUMP`]보다 많이 바뀌면 거절한다. `u`는 알림에 쓴다.
fn follow(
    kinematics: &Kinematics,
    pose: &Pose,
    previous: &[f64; 6],
    u: f64,
) -> Result<[f64; 6], String> {
    let distance = |q: &[f64; 6]| {
        q.iter()
            .zip(previous)
            .map(|(a, b)| (a - b).powi(2))
            .sum::<f64>()
    };
    let next = kinematics
        .inverse(pose)
        .into_iter()
        .map(|solution| {
            let unwrapped: [f64; 6] =
                std::array::from_fn(|i| previous[i] + wrap(solution[i] - previous[i]));
            unwrapped
        })
        .min_by(|a, b| distance(a).total_cmp(&distance(b)))
        .ok_or_else(|| format!("직선의 {:.0}% 자리에 팔이 닿지 않는다", 100.0 * u))?;
    let jump = next
        .iter()
        .zip(previous)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    if jump > LINE_JUMP {
        return Err(format!(
            "직선의 {:.0}% 자리에서 IK 해가 끊긴다 (특이 자세를 지난다). 관절 이동을 쓴다",
            100.0 * u
        ));
    }
    Ok(next)
}

/// 박자마다의 관절 각을 차분해 본 속도, 가속, 저크가 관절 한계를 넘는 정도: 전체를 같은 비율로 늦출 때 필요한
/// 배수 (속도 비, 가속 비의 제곱근, 저크 비의 세제곱근 가운데 가장 큰 것). 앞뒤로는 멈춰 있다고 본다.
fn excess(points: &[[f64; 6]], motion: &MotionLimits, period: f64) -> f64 {
    let (first, last) = (points[0], points[points.len() - 1]);
    let padded: Vec<[f64; 6]> = std::iter::repeat_n(first, 3)
        .chain(points.iter().copied())
        .chain(std::iter::repeat_n(last, 3))
        .collect();
    let mut worst = 0.0_f64;
    for i in 0..6 {
        let mut values: Vec<f64> = padded.iter().map(|q| q[i]).collect();
        let limits = [motion.velocity[i], motion.acceleration[i], motion.jerk[i]];
        for (order, limit) in (1..).zip(limits) {
            values = values
                .windows(2)
                .map(|pair| (pair[1] - pair[0]) / period)
                .collect();
            let peak = values.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            worst = worst.max((peak / limit).powf(1.0 / f64::from(order)));
        }
    }
    worst
}

/// 블렌드한 경유 자세 이동을 곧은 토막으로 나눌 때, 박자마다의 점을 이은 길에서 벗어나도 되는 거리 [mm] (팔이
/// 움직이는 거리)
pub const BLEND_CHORD_MM: f64 = 0.1;
/// 모서리에서 겹치는 거리의 상한 [mm]
pub const MAX_BLEND_MM: f64 = 100.0;
/// 겹친 자리의 한계를 볼 때 앞뒤로 더 보는 박자 (저크의 차분이 걸치는 점 셋보다 넉넉히)
const BLEND_PAD: usize = 4;

/// 블렌드한 경유 자세 이동 ([`move_blended`]).
#[derive(Debug, Clone, PartialEq)]
pub struct Blended {
    /// 박자마다 점 하나. 첫 점은 출발 자세, 마지막 점은 끝 자세 그대로다
    pub trajectory: Trajectory,
    /// 길을 관절 공간의 곧은 토막으로 나눈 꼭짓점: 출발 자세부터 끝 자세까지. 박자마다의 점을 이은 길(실행 루프가 가는
    /// 길)이 이 토막들에서 팔이 [`BLEND_CHORD_MM`] 안이다 (부딪힘 검사와 계획만 받기의 길)
    pub corners: Vec<[f64; 6]>,
}

/// 관절 공간의 거리 [rad]
fn joint_distance(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// 팔이 움직이는 거리 [mm]: 관절마다 각의 차에 그 관절의 잣대(1 rad에 팔의 점이 움직이는 거리의 상한)를 곱해 더한다
fn arm_distance(a: &[f64; 6], b: &[f64; 6], reach: &[f64; 6]) -> f64 {
    (0..6).map(|i| reach[i] * (a[i] - b[i]).abs()).sum()
}

/// 점 `q`에서 관절 공간의 곧은 토막 `a`–`b`까지 팔이 움직이는 거리 [mm]. 거리가 토막 위 자리의 볼록한 꺾은선 함수라
/// 꺾이는 자리(관절마다 그 관절 각이 `q`와 같은 자리)와 양 끝 가운데 가장 작은 값이다.
fn segment_gap(q: &[f64; 6], a: &[f64; 6], b: &[f64; 6], reach: &[f64; 6]) -> f64 {
    let at = |s: f64| -> f64 {
        (0..6)
            .map(|i| reach[i] * (q[i] - (a[i] + (b[i] - a[i]) * s)).abs())
            .sum()
    };
    let mut best = at(0.0).min(at(1.0));
    for i in 0..6 {
        let d = b[i] - a[i];
        if d.abs() > 1e-15 {
            best = best.min(at(((q[i] - a[i]) / d).clamp(0.0, 1.0)));
        }
    }
    best
}

/// 경유 자세 이동의 블렌드 (0033의 블렌드): `start`에서 `waypoints`를 차례로 지나 마지막 자세에 선다. 토막마다
/// [`move_joints`]와 같은 관절 이동(멈춰서 시작해 멈춰서 끝나는 관절 공간의 곧은 길)을 만들고, 안쪽 경유 자세마다 뒤
/// 토막을 앞 토막이 끝나기 전에 시작해 둘의 움직임을 더한다 (겹쳐 잇기).
///
/// - 겹친 동안 지나는 자리는 (앞 토막의 자리) + (뒤 토막이 경유 자세에서 간 만큼)이라, 꺾인 길에서 벗어나는 양은
///   앞 토막이 경유 자세까지 남은 거리와 뒤 토막이 간 거리 가운데 작은 것 안이다 (팔이 움직이는 거리, `reach`로
///   잰다, mm/rad). 그것이 겹친 내내 `blend` [mm] 안인 가장 긴 겹침을 쓴다. 그 거리는 이웃한 토막 길이의 절반으로
///   줄이고(UR 모션 버전 2처럼 겹치지 않게), 겹침은 토막 박자의 절반을 넘지 않는다.
/// - 관절마다 두 토막의 속도·가속·저크가 더해진다. 모서리마다 그 거리 안의 가장 긴 겹침부터 한 박자씩 줄이며, 겹친
///   둘레의 관절 각을 차분해 한계 안인 첫 겹침을 쓴다 (없으면 그 경유 자세에서 선다). 맞는 겹침이 이어져 있지 않다:
///   같은 관절이 같은 쪽으로 잇달아 가면 두 저크 구간이 겹치지 않게 길어야 하고(앞 토막의 마지막 저크와 뒤 토막의 첫
///   저크가 더해진다), 되돌아가면 가속이 더해져 짧아야 한다. 겹치지 않은 곳은 [`move_joints`] 그대로다.
/// - 길은 계획할 때의 한계(빠르기 몫)로 정해지고, 실행 루프의 빠르기 바꾸기와 정지는 같은 길을 따른다. 검사하는 길
///   ([`Blended::corners`])은 박자마다의 점을 이은 길이다.
pub fn move_blended(
    start: &[f64; 6],
    waypoints: &[[f64; 6]],
    blend: f64,
    reach: &[f64; 6],
    motion: &MotionLimits,
    period: f64,
) -> Result<Blended, String> {
    let positive = |values: &[f64]| values.iter().all(|v| v.is_finite() && *v > 0.0);
    if !positive(reach) {
        return Err(format!("잣대는 0보다 크다: {reach:?}"));
    }
    if !(blend.is_finite() && blend > 0.0 && blend <= MAX_BLEND_MM) {
        return Err(format!(
            "모서리에서 겹치는 거리는 0보다 크고 {MAX_BLEND_MM} mm 이하다: {blend}"
        ));
    }
    if waypoints.iter().flatten().any(|v| !v.is_finite()) {
        return Err("관절 각에 수가 아닌 값이 있다".to_owned());
    }
    // 같은 자세가 잇달아 있으면 하나로 본다
    let mut points = vec![*start];
    for q in waypoints {
        if joint_distance(q, &points[points.len() - 1]) > 1e-12 {
            points.push(*q);
        }
    }
    // 토막마다 관절 이동 (출발 자세와 한계, 박자 길이는 move_joints가 본다)
    let mut legs: Vec<Vec<[f64; 6]>> = Vec::with_capacity(points.len());
    for pair in points.windows(2) {
        let leg = move_joints(&pair[0], &pair[1], motion, period)?;
        legs.push(
            leg.points
                .iter()
                .map(|(_, q)| std::array::from_fn(|i| q[i]))
                .collect(),
        );
    }
    if legs.is_empty() {
        let still = move_joints(start, start, motion, period)?;
        return Ok(Blended {
            trajectory: still,
            corners: vec![*start],
        });
    }
    // 모서리마다 겹치는 박자 (overlaps[k]: 토막 k − 1과 k 사이)
    let lengths: Vec<f64> = points
        .windows(2)
        .map(|pair| arm_distance(&pair[0], &pair[1], reach))
        .collect();
    let mut overlaps = vec![0_usize; legs.len()];
    for k in 1..legs.len() {
        let corner = &points[k];
        let cut = blend.min(lengths[k - 1] / 2.0).min(lengths[k] / 2.0);
        let (before, after) = (&legs[k - 1], &legs[k]);
        let gap = |q: &[f64; 6]| arm_distance(q, corner, reach);
        let end = before.len() - 1;
        // 겹친 박자마다 꺾인 길에서 벗어나는 양은 min(앞 토막이 경유 자세까지 남은 거리, 뒤 토막이 간 거리) 안이다.
        // 곧은 길이라 앞은 줄기만 하고 뒤는 늘기만 해서, 짧은 겹침이 맞으면 더 짧은 것도 맞는다: 맞는 가장 긴 겹침을
        // 반 가르기로 찾는다
        let fits = |overlap: usize| {
            (0..=overlap).all(|t| gap(&before[end - overlap + t]).min(gap(&after[t])) <= cut)
        };
        let (mut low, mut high) = (0, end.min(after.len() - 1) / 2);
        while low < high {
            let middle = (low + high).div_ceil(2);
            if fits(middle) {
                low = middle;
            } else {
                high = middle - 1;
            }
        }
        overlaps[k] = (1..=low)
            .rev()
            .find(|&overlap| corner_fits(before, after, corner, overlap, motion, period))
            .unwrap_or(0);
    }
    // 모서리끼리는 겹침이 토막의 절반을 넘지 않아 따로 볼 수 있지만, 길 전체로 다시 보고 넘는 둘레의 모서리는 선다
    let mut path = compose(&points, &legs, &overlaps);
    loop {
        let over = over_limit_ticks(&path, motion, period);
        if over.is_empty() {
            break;
        }
        let starts = leg_starts(&legs, &overlaps);
        let mut changed = false;
        for k in 1..legs.len() {
            let (from, to) = (
                starts[k].saturating_sub(BLEND_PAD),
                starts[k] + overlaps[k] + BLEND_PAD,
            );
            if overlaps[k] > 0 && over.iter().any(|&tick| (from..=to).contains(&tick)) {
                overlaps[k] = 0;
                changed = true;
            }
        }
        if !changed {
            return Err("경유 자세 이동이 겹치지 않은 자리에서 관절 한계를 넘는다".to_owned());
        }
        path = compose(&points, &legs, &overlaps);
    }
    let corners = simplify(&path, reach, BLEND_CHORD_MM);
    let points = path
        .iter()
        .enumerate()
        .map(|(n, q)| (n as f64 * period, q.to_vec()))
        .collect();
    Ok(Blended {
        trajectory: Trajectory { points },
        corners,
    })
}

/// 모서리 하나를 `overlap` 박자 겹쳤을 때 겹친 둘레(앞뒤 [`BLEND_PAD`] 박자)의 관절 각을 차분해 본 속도, 가속,
/// 저크가 관절 한계 안인지 (실행 루프의 여유 1e-9). 둘레 밖은 토막 하나라 이미 한계 안이다.
fn corner_fits(
    before: &[[f64; 6]],
    after: &[[f64; 6]],
    corner: &[f64; 6],
    overlap: usize,
    motion: &MotionLimits,
    period: f64,
) -> bool {
    let (end, last) = (before.len() - 1, after.len() - 1);
    let pad = BLEND_PAD as isize;
    let window: Vec<[f64; 6]> = (-pad..=overlap as isize + pad)
        .map(|t| {
            let one = (end as isize - overlap as isize + t).clamp(0, end as isize) as usize;
            let two = t.clamp(0, last as isize) as usize;
            std::array::from_fn(|i| before[one][i] + after[two][i] - corner[i])
        })
        .collect();
    (0..6).all(|i| {
        let mut values: Vec<f64> = window.iter().map(|q| q[i]).collect();
        let limits = [motion.velocity[i], motion.acceleration[i], motion.jerk[i]];
        limits.iter().all(|limit| {
            values = values
                .windows(2)
                .map(|pair| (pair[1] - pair[0]) / period)
                .collect();
            values.iter().all(|v| v.abs() <= limit * (1.0 + 1e-9))
        })
    })
}

/// 토막마다 시작 박자: 앞 토막이 끝나기 그 모서리의 겹침만큼 전이다.
fn leg_starts(legs: &[Vec<[f64; 6]>], overlaps: &[usize]) -> Vec<usize> {
    let mut starts = vec![0; legs.len()];
    for k in 1..legs.len() {
        starts[k] = starts[k - 1] + (legs[k - 1].len() - 1) - overlaps[k];
    }
    starts
}

/// 겹쳐 이은 길: 박자마다 출발 자세에 토막마다 그 박자까지 간 만큼을 더한다. 마지막 점은 끝 자세 그대로다.
fn compose(points: &[[f64; 6]], legs: &[Vec<[f64; 6]>], overlaps: &[usize]) -> Vec<[f64; 6]> {
    let starts = leg_starts(legs, overlaps);
    let last = legs.len() - 1;
    let total = starts[last] + legs[last].len() - 1;
    let mut path = vec![points[0]; total + 1];
    for (k, leg) in legs.iter().enumerate() {
        let (from, to, ticks) = (points[k], points[k + 1], leg.len() - 1);
        for (tick, slot) in path.iter_mut().enumerate().skip(starts[k] + 1) {
            let at = tick - starts[k];
            let q = if at >= ticks { &to } else { &leg[at] };
            for i in 0..6 {
                slot[i] += q[i] - from[i];
            }
        }
    }
    path[total] = points[points.len() - 1];
    path
}

/// 박자마다의 관절 각을 차분해 본 속도, 가속, 저크가 관절 한계를 넘는 박자 (앞뒤로는 멈춰 있다고 본다, [`excess`]와
/// 같은 셈). 차분 값마다 그것이 걸친 점들의 가운데 박자를 낸다.
fn over_limit_ticks(points: &[[f64; 6]], motion: &MotionLimits, period: f64) -> Vec<usize> {
    let (first, last) = (points[0], points[points.len() - 1]);
    let padded: Vec<[f64; 6]> = std::iter::repeat_n(first, 3)
        .chain(points.iter().copied())
        .chain(std::iter::repeat_n(last, 3))
        .collect();
    let mut ticks = Vec::new();
    for i in 0..6 {
        let mut values: Vec<f64> = padded.iter().map(|q| q[i]).collect();
        let limits = [motion.velocity[i], motion.acceleration[i], motion.jerk[i]];
        for (order, limit) in (1_usize..).zip(limits) {
            values = values
                .windows(2)
                .map(|pair| (pair[1] - pair[0]) / period)
                .collect();
            for (m, value) in values.iter().enumerate() {
                if value.abs() > limit * (1.0 + 1e-9) {
                    let middle = (m + order / 2).saturating_sub(3);
                    ticks.push(middle.min(points.len() - 1));
                }
            }
        }
    }
    ticks.sort_unstable();
    ticks.dedup();
    ticks
}

/// 박자마다의 점을 이은 길을 곧은 토막으로 줄인다 (더글러스–포이커): 빠진 점은 남은 토막에서 팔이 `tolerance` [mm]
/// 안이다. 토막에서의 거리가 점에 대해 볼록해서, 빠진 점 사이를 곧게 이은 길도 그 안이다.
fn simplify(path: &[[f64; 6]], reach: &[f64; 6], tolerance: f64) -> Vec<[f64; 6]> {
    let last = path.len() - 1;
    let mut keep = vec![false; path.len()];
    keep[0] = true;
    keep[last] = true;
    let mut spans = vec![(0, last)];
    while let Some((a, b)) = spans.pop() {
        if b <= a + 1 {
            continue;
        }
        let (mut worst, mut at) = (0.0_f64, a);
        for (m, q) in path.iter().enumerate().take(b).skip(a + 1) {
            let gap = segment_gap(q, &path[a], &path[b], reach);
            if gap > worst {
                (worst, at) = (gap, m);
            }
        }
        if worst > tolerance {
            keep[at] = true;
            spans.push((a, at));
            spans.push((at, b));
        }
    }
    path.iter()
        .zip(keep)
        .filter_map(|(q, kept)| kept.then_some(*q))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::{Settings, TEST_J3};

    const PERIOD: f64 = 0.01;

    fn speeds(trajectory: &Trajectory) -> Vec<Vec<f64>> {
        trajectory
            .points
            .windows(2)
            .map(|pair| {
                let ((t0, q0), (t1, q1)) = (&pair[0], &pair[1]);
                q0.iter()
                    .zip(q1)
                    .map(|(a, b)| (b - a) / (t1 - t0))
                    .collect()
            })
            .collect()
    }

    #[test]
    fn move_starts_and_ends_at_rest_within_the_limits() {
        let limits = MotionLimits::same(2, 1.0, 2.0, 10.0);
        let trajectory = move_joints(&[0.0, 0.5], &[1.0, 0.0], &limits, PERIOD).unwrap();
        let points = &trajectory.points;
        assert_eq!(points[0], (0.0, vec![0.0, 0.5]));
        assert_eq!(points.last().unwrap().1, vec![1.0, 0.0]);
        for (index, (time, _)) in points.iter().enumerate() {
            assert!((time - index as f64 * PERIOD).abs() < 1e-9);
        }
        let speeds = speeds(&trajectory);
        let fastest = speeds.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(fastest <= 1.0 + 1e-9 && fastest > 0.9, "{fastest}");
        // 멈춘 채 시작하고 멈춘 채 끝난다 (첫 박자와 마지막 박자의 움직임이 작다)
        for step in [speeds.first().unwrap(), speeds.last().unwrap()] {
            assert!(step.iter().all(|v| v.abs() < 0.05), "{step:?}");
        }
        // 1 rad를 1 rad/s로: 가속 구간이 있어 1초보다 조금 길다
        let duration = points.last().unwrap().0;
        assert!((1.0..2.0).contains(&duration), "{duration}");
    }

    /// 계산 스레드도 그 자리에서 계산한 것과 같은 궤적을 낸다. 결과를 받기 전에는 다시 맡지 않는다. 빠르기는 한계에
    /// 곱한다.
    #[test]
    fn the_planner_thread_gives_the_same_trajectory() {
        let limits = MotionLimits::same(2, 1.0, 2.0, 10.0);
        let (start, goal) = ([0.0, 0.5], [1.0, 0.0]);
        let full = Share::uniform(1.0);
        let expected = move_joints(&start, &goal, &limits, PERIOD).unwrap();
        let mut inline = Planner::inline(PERIOD);
        assert!(inline.poll().is_none(), "맡긴 것이 없다");
        inline.request(&start, &goal, &limits, full).unwrap();
        assert_eq!(inline.poll().unwrap().unwrap(), expected);
        let half = move_joints(&start, &goal, &limits.scaled(Share::uniform(0.5)), PERIOD).unwrap();
        inline
            .request(&start, &goal, &limits, Share::uniform(0.5))
            .unwrap();
        assert_eq!(inline.poll().unwrap().unwrap(), half);
        assert!(
            half.points.len() > expected.points.len() * 3 / 2,
            "반 빠르기는 오래 걸린다"
        );
        for wrong in [0.0, 1.5, f64::NAN] {
            let shares = [
                Share::uniform(wrong),
                Share {
                    speed: 1.0,
                    accel: wrong,
                },
            ];
            for share in shares {
                assert!(
                    inline.request(&start, &goal, &limits, share).is_err(),
                    "{share:?}"
                );
            }
        }
        // 가속 몫만 낮추면 같은 속도로 가되 가속과 저크가 준다
        let gentle = Share {
            speed: 1.0,
            accel: 0.25,
        };
        let scaled = limits.scaled(gentle);
        assert_eq!(scaled.velocity, limits.velocity);
        assert_eq!(scaled.acceleration, vec![0.5, 0.5]);
        assert_eq!(scaled.jerk, vec![2.5, 2.5]);
        inline.request(&start, &goal, &limits, gentle).unwrap();
        let slow_start = inline.poll().unwrap().unwrap();
        assert!(slow_start.points.len() > expected.points.len());
        let mut planner = Planner::spawn(PERIOD).unwrap();
        let wait = |planner: &mut Planner| {
            let started = std::time::Instant::now();
            loop {
                if let Some(result) = planner.poll() {
                    return result;
                }
                assert!(
                    started.elapsed().as_secs() < 10,
                    "계획 스레드가 답하지 않는다"
                );
                thread::yield_now();
            }
        };
        for _ in 0..2 {
            planner.request(&start, &goal, &limits, full).unwrap();
            assert!(planner.request(&start, &goal, &limits, full).is_err());
            assert_eq!(wait(&mut planner).unwrap(), expected);
            assert!(planner.poll().is_none());
        }
        planner
            .request(&start, &goal, &limits, Share::uniform(0.5))
            .unwrap();
        assert_eq!(wait(&mut planner).unwrap(), half);
        // 맡을 수 없는 이동은 오류가 돌아온다
        planner.request(&[0.0], &goal, &limits, full).unwrap();
        let error = wait(&mut planner).unwrap_err();
        assert!(error.contains("관절 수"), "{error}");
    }

    #[test]
    fn all_joints_finish_together() {
        let limits = MotionLimits::same(2, 1.0, 2.0, 10.0);
        let trajectory = move_joints(&[0.0, 0.0], &[1.0, 0.1], &limits, PERIOD).unwrap();
        // 짧게 가는 관절도 끝까지 움직인다 (먼저 서지 않는다)
        let points = &trajectory.points;
        let before_end = &points[points.len() - 5].1;
        assert!(before_end[1] < 0.1 - 1e-6, "{before_end:?}");
    }

    #[test]
    fn a_joint_move_follows_the_straight_line_in_joint_space() {
        // 처음 전원 날의 순서 파일은 곧은 길을 설계 형상으로 미리 본다 (0034). 관절마다 거리와 부호가 달라도
        // 모든 점이 시작과 목표를 잇는 선분 위에 있어야 한다
        let limits = MotionLimits::same(3, 0.5, 1.0, 5.0);
        let start = [0.9, -0.2, 2.7];
        let goal = [0.1, 0.3, 2.6];
        let trajectory = move_joints(&start, &goal, &limits, PERIOD).unwrap();
        let mut worst = 0.0_f64;
        for (_, q) in &trajectory.points {
            let s = (q[0] - start[0]) / (goal[0] - start[0]);
            for i in 0..3 {
                let on_line = start[i] + s * (goal[i] - start[i]);
                worst = worst.max((q[i] - on_line).abs());
            }
        }
        assert!(worst < 1e-6, "곧은 길에서 벗어난 양 {worst} rad");
    }

    /// 설계의 지금 관절 범위 (params/arm.toml)
    fn design_limits() -> [(f64, f64); 6] {
        [
            (-175.0, 175.0),
            (-110.0, 110.0),
            (-30.0, 118.0),
            (80.0, 235.0),
            (-15.0, 140.0),
            (-95.0, 115.0),
        ]
        .map(|(low, high): (f64, f64)| (low.to_radians(), high.to_radians()))
    }

    #[test]
    fn move_to_pose_takes_the_nearest_solution_in_limits() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let limits = design_limits();
        // J4 200°는 IK가 -160°로 내지만 한계(80°~235°) 안의 200°를 고른다
        let q = [0.3, -0.4, 0.9, 200f64.to_radians(), 0.8, -0.5];
        let target = kinematics.forward(&q);
        let current = [0.2, -0.3, 0.8, 3.4, 0.7, -0.4];
        let chosen = closest_solution(&kinematics, &target, &current, &limits).unwrap();
        assert!(
            chosen.iter().zip(&q).all(|(a, b)| (a - b).abs() < 1e-6),
            "{chosen:?}"
        );
        let motion = MotionLimits::same(6, 1.0, 2.0, 10.0);
        let trajectory =
            move_to_pose(&kinematics, &target, &current, &limits, &motion, PERIOD).unwrap();
        assert_eq!(trajectory.points.last().unwrap().1, chosen.to_vec());
        assert_eq!(trajectory.points[0].1, current.to_vec());
        // 닿는 해가 한계 밖이면 거절한다
        let tight = [(-0.1, 0.1); 6];
        let message =
            move_to_pose(&kinematics, &target, &current, &tight, &motion, PERIOD).unwrap_err();
        assert!(message.contains("관절 한계 안에 없다"), "{message}");
    }

    /// 로봇 설정의 시험값 (관절 30°/s, 60°/s², 300°/s³, 손끝 30 mm/s, 20°/s)
    fn robot_limits() -> (MotionLimits, ToolLimits) {
        let motion = MotionLimits::same(
            6,
            30f64.to_radians(),
            60f64.to_radians(),
            300f64.to_radians(),
        );
        let tool = ToolLimits {
            speed: 0.03,
            rotation: 20f64.to_radians(),
        };
        (motion, tool)
    }

    /// 굽힌 작업 자세 (J4 200°)
    const WORKING: [f64; 6] = [0.3, -0.4, 0.9, 3.49, 0.8, -0.5];

    fn joint_path(trajectory: &Trajectory) -> Vec<[f64; 6]> {
        trajectory
            .points
            .iter()
            .map(|(_, q)| std::array::from_fn(|i| q[i]))
            .collect()
    }

    fn distance(a: &[f64; 3], b: &[f64; 3]) -> f64 {
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f64>()
            .sqrt()
    }

    fn rotation_gap(a: &Pose, b: &Pose) -> f64 {
        a.rotation
            .iter()
            .flatten()
            .zip(b.rotation.iter().flatten())
            .fold(0.0_f64, |m, (x, y)| m.max((x - y).abs()))
    }

    #[test]
    fn line_moves_the_flange_straight_within_the_limits() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, tool) = robot_limits();
        let start = kinematics.forward(&WORKING);
        let target = kinematics.forward(&[0.2, -0.3, 0.8, 3.3, 0.9, -0.3]);
        let trajectory = move_line(
            &kinematics,
            &target,
            &WORKING,
            &design_limits(),
            &motion,
            &tool,
            PERIOD,
        )
        .unwrap();
        let path = joint_path(&trajectory);
        assert_eq!(path[0], WORKING);
        for (index, (time, _)) in trajectory.points.iter().enumerate() {
            assert!((time - index as f64 * PERIOD).abs() < 1e-9);
        }
        // 점마다 플랜지가 곧은 선 위에 있고, 방향은 그 자리의 고른 회전이며, 앞으로만 간다
        let line = PoseLine::new(&start, &target);
        let shift: Vec<f64> = (0..3)
            .map(|i| target.position[i] - start.position[i])
            .collect();
        let squared: f64 = shift.iter().map(|v| v * v).sum();
        let mut last_u = 0.0;
        for q in &path {
            let pose = kinematics.forward(q);
            let u = (0..3)
                .map(|i| (pose.position[i] - start.position[i]) * shift[i])
                .sum::<f64>()
                / squared;
            let on_line = line.at(u);
            assert!(distance(&pose.position, &on_line.position) < 1e-9, "{u}");
            assert!(rotation_gap(&pose, &on_line) < 1e-9, "{u}");
            assert!(u >= last_u - 1e-12, "{u} < {last_u}");
            last_u = u;
        }
        let end = kinematics.forward(path.last().unwrap());
        assert!(distance(&end.position, &target.position) < 1e-9);
        assert!(rotation_gap(&end, &target) < 1e-9);
        // 관절은 속도·가속·저크 한계 안이고, 손끝은 손끝 한계 안이다
        assert!(excess(&path, &motion, PERIOD) <= 1.0);
        for pair in path.windows(2) {
            let (a, b) = (kinematics.forward(&pair[0]), kinematics.forward(&pair[1]));
            let speed = distance(&a.position, &b.position) / PERIOD;
            assert!(speed <= tool.speed + 1e-9, "{speed}");
            let turn = PoseLine::new(&a, &b).angle() / PERIOD;
            assert!(turn <= tool.rotation + 1e-9, "{turn}");
        }
        // 빠르기는 손끝 속도 한계가 정한다: 46 mm를 30 mm/s로 1.5초 (16° 돌기는 20°/s로 0.8초)에 가속과 감속을
        // 더해 2.1초이고, 가운데에서는 손끝 한계 가까이 간다
        let duration = trajectory.points.last().unwrap().0;
        let shortest = line.length() / tool.speed;
        assert!(
            (shortest..shortest + 0.8).contains(&duration),
            "{duration} s, {shortest} s"
        );
        assert!(tool_peak(&kinematics, &path) > 0.95 * tool.speed);
    }

    /// 박자마다 본 손끝 속도의 최대 [m/s]
    fn tool_peak(kinematics: &Kinematics, path: &[[f64; 6]]) -> f64 {
        path.windows(2)
            .map(|pair| {
                let (a, b) = (kinematics.forward(&pair[0]), kinematics.forward(&pair[1]));
                distance(&a.position, &b.position) / PERIOD
            })
            .fold(0.0_f64, f64::max)
    }

    #[test]
    fn line_near_a_singularity_slows_only_there() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, tool) = robot_limits();
        // 팔꿈치가 거의 펴진 자세(J3 1.1°)에서 안으로 50 mm, 아래로 50 mm (71 mm): 시작 자리에서는 J3가 손끝보다
        // 훨씬 빨리 돌아야 해서 천천히 떠나고, 팔꿈치가 굽은 뒤에는 손끝 한계 가까이 간다
        let stretched = [0.3, -0.4, 0.02, 3.49, 0.8, -0.5];
        let mut target = kinematics.forward(&stretched);
        let [x, y, z] = target.position;
        let r = x.hypot(y);
        target.position = [x - 0.05 * x / r, y - 0.05 * y / r, z - 0.05];
        let trajectory = move_line(
            &kinematics,
            &target,
            &stretched,
            &design_limits(),
            &motion,
            &tool,
            PERIOD,
        )
        .unwrap();
        let path = joint_path(&trajectory);
        assert!(excess(&path, &motion, PERIOD) <= 1.0);
        assert!(tool_peak(&kinematics, &path) > 0.9 * tool.speed);
        // 첫 0.5초 동안은 손끝이 10 mm/s보다 느리다
        assert!(tool_peak(&kinematics, &path[..50]) < 0.01);
        // 손끝 한계로만 가면 2.4초. 시작 자리에서 늦춘 만큼만 길다 (길 전체를 늦추면 20초를 넘었다)
        let line = PoseLine::new(&kinematics.forward(&stretched), &target);
        let duration = trajectory.points.last().unwrap().0;
        let shortest = line.length() / tool.speed;
        assert!(duration < 2.5 * shortest, "{duration} s, {shortest} s");
    }

    #[test]
    fn fast_tool_limits_are_slowed_to_the_joint_limits() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, _) = robot_limits();
        let fast = ToolLimits {
            speed: 0.5,
            rotation: 5.0,
        };
        let target = kinematics.forward(&[0.2, -0.3, 0.8, 3.3, 0.9, -0.3]);
        let trajectory = move_line(
            &kinematics,
            &target,
            &WORKING,
            &design_limits(),
            &motion,
            &fast,
            PERIOD,
        )
        .unwrap();
        let path = joint_path(&trajectory);
        let over = excess(&path, &motion, PERIOD);
        assert!((0.9..=1.0).contains(&over), "{over}");
        let duration = trajectory.points.last().unwrap().0;
        // 손끝 한계로만 가면 0.1초 남짓인데, 관절 속도 한계 때문에 몇 배 늦다 (거절하지는 않는다)
        let line = PoseLine::new(&kinematics.forward(&WORKING), &target);
        assert!(duration > 5.0 * line.length() / fast.speed, "{duration}");
    }

    #[test]
    fn turning_in_place_keeps_the_flange_still() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, tool) = robot_limits();
        let start = kinematics.forward(&WORKING);
        let turned = kinematics.forward(&[0.3, -0.4, 0.9, 3.6, 0.9, -0.2]);
        let target = Pose {
            rotation: turned.rotation,
            position: start.position,
        };
        let trajectory = move_line(
            &kinematics,
            &target,
            &WORKING,
            &design_limits(),
            &motion,
            &tool,
            PERIOD,
        )
        .unwrap();
        for q in joint_path(&trajectory) {
            let pose = kinematics.forward(&q);
            assert!(distance(&pose.position, &start.position) < 1e-9);
        }
        let end = kinematics.forward(&joint_path(&trajectory).pop().unwrap());
        assert!(rotation_gap(&end, &target) < 1e-9);
    }

    #[test]
    fn lines_that_cannot_be_followed_are_refused() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, tool) = robot_limits();
        let limits = design_limits();
        let refuse = |target: &Pose, current: &[f64; 6], limits: &[(f64, f64); 6]| {
            move_line(&kinematics, target, current, limits, &motion, &tool, PERIOD).unwrap_err()
        };
        // 손목 특이 자세(J5 = 0)를 지난다: 가운데에서 해가 끊긴다
        let wrist_up = [0.3, -0.4, 0.9, 3.49, 0.15, -0.5];
        let wrist_down = kinematics.forward(&[0.3, -0.4, 0.9, 3.49, -0.15, -0.5]);
        let message = refuse(&wrist_down, &wrist_up, &limits);
        assert!(message.contains("해가 끊긴다"), "{message}");
        // 팔이 닿지 않는 곳으로 간다
        let mut far = kinematics.forward(&WORKING);
        far.position = [0.0, 0.0, 2.0];
        let message = refuse(&far, &WORKING, &limits);
        assert!(message.contains("닿지 않는다"), "{message}");
        // 가는 길에 J1이 한계 밖으로 나간다
        let target = kinematics.forward(&[0.2, -0.3, 0.8, 3.3, 0.9, -0.3]);
        let mut tight = limits;
        tight[0] = (0.25, 0.35);
        let message = refuse(&target, &WORKING, &tight);
        assert!(message.contains("J1가 관절 한계 밖"), "{message}");
    }

    #[test]
    fn line_to_where_the_flange_is_stays_put() {
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let (motion, tool) = robot_limits();
        let here = kinematics.forward(&WORKING);
        let trajectory = move_line(
            &kinematics,
            &here,
            &WORKING,
            &design_limits(),
            &motion,
            &tool,
            PERIOD,
        )
        .unwrap();
        assert_eq!(trajectory.points, vec![(0.0, WORKING.to_vec())]);
        // 박자 길이와 한계가 0이거나 목표가 수가 아니면 받지 않는다
        let line = |target: &Pose, tool: &ToolLimits, period: f64| {
            move_line(
                &kinematics,
                target,
                &WORKING,
                &design_limits(),
                &motion,
                tool,
                period,
            )
        };
        assert!(line(&here, &tool, 0.0).is_err());
        let still = ToolLimits {
            speed: 0.0,
            rotation: 1.0,
        };
        assert!(line(&here, &still, PERIOD).is_err());
        let mut broken = here;
        broken.position[0] = f64::NAN;
        assert!(line(&broken, &tool, PERIOD).is_err());
    }

    #[test]
    fn bad_inputs_are_refused() {
        let limits = MotionLimits::same(2, 1.0, 2.0, 10.0);
        assert!(move_joints(&[0.0], &[1.0, 0.0], &limits, PERIOD).is_err());
        assert!(move_joints(&[0.0, 0.0], &[1.0, 0.0], &limits, 0.0).is_err());
        let zero = MotionLimits::same(2, 0.0, 2.0, 10.0);
        assert!(move_joints(&[0.0, 0.0], &[1.0, 0.0], &zero, PERIOD).is_err());
        assert!(move_joints(&[0.0, f64::NAN], &[1.0, 0.0], &limits, PERIOD).is_err());
    }

    fn as_poses(trajectory: &Trajectory) -> Vec<[f64; 6]> {
        trajectory
            .points
            .iter()
            .map(|(_, q)| std::array::from_fn(|i| q[i]))
            .collect()
    }

    /// 점에서 꺾인 길까지 팔이 움직이는 거리 [mm]
    fn polyline_gap(q: &[f64; 6], polyline: &[[f64; 6]], reach: &[f64; 6]) -> f64 {
        polyline
            .windows(2)
            .map(|pair| segment_gap(q, &pair[0], &pair[1], reach))
            .fold(f64::INFINITY, f64::min)
    }

    /// 블렌드 (0033): 안쪽 경유 자세에서 서지 않고, 한계 안이며, 경유 자세를 비켜 지나되 꺾인 길에서 쓴 거리 안이다.
    /// 처음과 끝은 출발 자세와 끝 자세 그대로이고, 경유 자세마다 서는 것보다 빨리 끝난다.
    #[test]
    fn blending_passes_the_corners_without_stopping() {
        let reach = [600.0, 600.0, 400.0, 200.0, 150.0, 100.0];
        let limits = MotionLimits::same(6, 0.5, 1.0, 5.0);
        let start = [0.0; 6];
        let waypoints = [
            [0.6, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.6, 0.5, 0.0, 0.0, 0.0, 0.0],
            [0.6, 0.5, 0.0, 0.8, 0.0, 0.0],
        ];
        let blend = 20.0;
        let blended = move_blended(&start, &waypoints, blend, &reach, &limits, PERIOD).unwrap();
        let path = as_poses(&blended.trajectory);
        assert_eq!(path[0], start);
        assert_eq!(path[path.len() - 1], waypoints[2]);
        // 토막마다의 관절 이동(rsruckig)도 한계에 붙어 끝자리 오차만큼 넘는다 (실행 루프의 여유 1e-9 안)
        assert!(excess(&path, &limits, PERIOD) <= 1.0 + 1e-9);
        for corner in &waypoints[..2] {
            let gaps: Vec<f64> = path
                .iter()
                .map(|q| arm_distance(q, corner, &reach))
                .collect();
            let nearest = (0..gaps.len())
                .min_by(|&a, &b| gaps[a].total_cmp(&gaps[b]))
                .unwrap();
            // 경유 자세를 비켜 지나되(닿지 않는다), 꺾인 길에서는 쓴 거리 안이다
            assert!(gaps[nearest] > 0.5, "{}", gaps[nearest]);
            let polyline = [start, waypoints[0], waypoints[1], waypoints[2]];
            let off = path
                .iter()
                .map(|q| {
                    polyline
                        .windows(2)
                        .map(|pair| segment_gap(q, &pair[0], &pair[1], &reach))
                        .fold(f64::INFINITY, f64::min)
                })
                .fold(0.0_f64, f64::max);
            assert!(off <= blend + 1e-6 && off > blend / 2.0, "{off}");
            let speed = joint_distance(&path[nearest + 1], &path[nearest - 1]) / (2.0 * PERIOD);
            assert!(speed > 0.1, "모서리에서 선다: {speed} rad/s");
        }
        let mut stopping = 0.0;
        let mut from = start;
        for to in &waypoints {
            let leg = move_joints(&from, to, &limits, PERIOD).unwrap();
            stopping += leg.points.last().unwrap().0;
            from = *to;
        }
        let duration = blended.trajectory.points.last().unwrap().0;
        assert!(
            duration < stopping,
            "{duration} s, 경유 자세마다 서면 {stopping} s"
        );
    }

    /// 마구 고른 경유 묶음: 늘 한계 안이고, 지나는 길은 꺾인 길에서 쓴 거리 안, 꼭짓점을 곧게 이은 토막에서
    /// [`BLEND_CHORD_MM`] 안이다.
    #[test]
    fn random_blends_stay_within_the_limits_and_near_the_corners() {
        let reach = [550.0, 550.0, 350.0, 180.0, 160.0, 90.0];
        let limits = MotionLimits::same(6, 0.5, 1.0, 5.0);
        let mut seed = 7_u64;
        let mut next = move || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1_u64 << 53) as f64 * 2.0 - 1.0
        };
        for case in 0..12 {
            let start: [f64; 6] = std::array::from_fn(|_| 0.8 * next());
            let waypoints: Vec<[f64; 6]> = (0..2 + case % 3)
                .map(|_| std::array::from_fn(|_| 0.8 * next()))
                .collect();
            let blend = [5.0, 20.0, 40.0][case % 3];
            let blended = move_blended(&start, &waypoints, blend, &reach, &limits, PERIOD).unwrap();
            let path = as_poses(&blended.trajectory);
            assert!(excess(&path, &limits, PERIOD) <= 1.0 + 1e-9, "{case}");
            assert_eq!(path.last(), waypoints.last(), "{case}");
            let mut polyline = vec![start];
            polyline.extend(&waypoints);
            for q in &path {
                let off = polyline_gap(q, &polyline, &reach);
                assert!(off <= blend + 1e-6, "{case}: {off} mm");
                let chord = polyline_gap(q, &blended.corners, &reach);
                assert!(chord <= BLEND_CHORD_MM + 0.01, "{case}: {chord} mm");
            }
            let slow = move_blended(
                &start,
                &waypoints,
                blend,
                &reach,
                &limits.scaled(Share::uniform(0.3)),
                PERIOD,
            )
            .unwrap();
            assert!(slow.trajectory.points.len() > blended.trajectory.points.len());
        }
    }

    #[test]
    fn blending_needs_a_distance_and_reads_repeated_poses_once() {
        let reach = [500.0; 6];
        let limits = MotionLimits::same(6, 0.5, 1.0, 5.0);
        let start = [0.0; 6];
        for bad in [0.0, -1.0, MAX_BLEND_MM + 1.0, f64::NAN] {
            let result = move_blended(&start, &[[0.1; 6]], bad, &reach, &limits, PERIOD);
            assert!(result.is_err(), "{bad}");
        }
        let (a, b) = (
            [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.2, 0.3, 0.0, 0.0, 0.0, 0.0],
        );
        let once = move_blended(&start, &[a, b], 10.0, &reach, &limits, PERIOD).unwrap();
        let twice = move_blended(&start, &[a, a, b], 10.0, &reach, &limits, PERIOD).unwrap();
        assert_eq!(once, twice);
        let still = move_blended(&start, &[start], 10.0, &reach, &limits, PERIOD).unwrap();
        assert_eq!(
            still.trajectory,
            move_joints(&start, &start, &limits, PERIOD).unwrap()
        );
        assert_eq!(still.corners, vec![start]);
    }
}
