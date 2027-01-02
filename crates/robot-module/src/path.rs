//! 길 찾기: 관절 공간에서 장면의 물체와 로봇 자신·책상·벽을 피해 가는 길 (docs/decisions/0046의 5).
//!
//! - 곧은 길(관절 공간의 곧은 길, 컨트롤러의 관절 이동)이 지나가면 그것을 쓴다.
//! - 막히면 RRT-Connect로 찾는다: 시작과 끝에서 나무 둘을 키워, 한쪽이 마구 고른 자세 쪽으로 한 걸음 뻗으면 다른
//!   쪽이 그 자세로 닿을 때까지 뻗는다. 닿으면 잇는다.
//! - 찾은 길은 지름길로 줄인다: 두 경유 자세 사이가 곧게 지나가면 그 사이를 뺀다.
//! - 곧은 길이 막히면 씨앗 여럿으로 따로 찾아 비용(관절마다의 한계로 잰 시간)이 가장 작은 길을 쓴다 ([`plan_best`],
//!   0055의 3).
//! - 마구 고르기는 씨앗을 정한 수열이라, 같은 장면·같은 씨앗이면 늘 같은 길이 나온다. 정밀도 재기처럼 늘 같은 길로
//!   와야 하는 순서는 찾은 길을 순서 파일에 박아 되풀이한다.
//!
//! 관절 공간의 거리는 팔이 움직이는 거리로 잰다: 관절마다 1 rad 돌 때 팔의 점이 움직이는 거리의 상한(검사의
//! `reach`)을 곱해 더한다 [mm]. 어깨 쪽 관절이 같은 각에 더 멀리 움직이는 것을 따른다.
//!
//! 길의 검사는 부딪힘 검사의 장면 검사([`SceneCheck`])다: 남는 거리만큼 건너뛰며 길 위의 모든 자세가 여유를
//! 지키는지 본다. 로봇 자신·책상·벽은 `own` 모형(계획 여유를 더한 쓸고 간 손가락)으로, 장면의 물체는 `grip`
//! 모형(그 길의 손가락 폭)으로 본다. 찾은 길은 처음부터 끝까지 한 번에 다시 본다: 처음부터 여유 안인 짝은 길의
//! 시작에서 한 번만 정한다 ([`SceneCheck::polyline`]). 그래서 시작 자세는 여유 안이어도(겹치지만 않으면) 빠져나가는
//! 길을 찾고, 끝 자세는 모든 여유를 지켜야 한다.
//!
//! 쉬는 자세에서 떠나고 쉬는 자세로 오는 길은 늘 쉬는 자세 위를 거친다: 그 사이는 J2만 움직이는 곧은 길이다
//! (docs/decisions/0037). 부딪힘 검사는 받침에 앉는 짝을 그 길 둘레(관절마다 2°)에서 보지 않아서, 그 둘레 안에서
//! 옆으로 가는 길은 받침을 누르거나 긁을 수 있다. 그래서 그 밖의 길은 받침에 앉는 짝도 늘 보는 모형으로 찾는다.
//!
//! 계획 여유: 길은 로봇 자신·책상·벽에서 컨트롤러의 여유(로봇 설정의 margin_mm)에 [`EXTRA_MARGIN_MM`]을 더한 만큼
//! 떨어지게 찾는다. 받는 쪽([`Planner::new`]에 주는 `own` 모형)이 [`Model::with_margin`]으로 더한다. 컨트롤러의
//! 여유만큼만 떨어진 길은 실행에서 팔이 계획한 길을 조금만 벗어나도 그 여유 안으로 든다 (2026-12-02 캘리브레이션
//! 길에서 남는 거리 0.5 mm인 길이 나왔다). 장면의 물체는 물체마다 여유(계획용, 정밀도 재기와 캘리브레이션은 5 mm)를
//! 그대로 쓴다.
//!
//! 방향 조건([`Upright`], 0055의 2)이 있으면: 시작과 끝, 곧은 길, 나무를 뻗는 토막과 지름길을 모두 그 조건으로도
//! 본다. 곧은 길이 조건을 넘으면 찾지 않는다 (무리 안의 길도 J5, J6, J2+J3+J4가 곧은 길과 같은 꼴로 바뀌어 같이
//! 기운다). 곧은 길이 장면에만 막히면 표본을 손목 무리([`Family`]) 안에서 뽑는다.

#[cfg(doc)]
use horibot_collision::Scene;
use horibot_collision::{Clearance, Model, MotionFile, PathReport, SceneCheck, WINDOW_MM};

use crate::keep::{Family, Leaning, Upright};

/// 계획 여유 [mm]: 길 찾기가 로봇 자신·책상·벽 짝의 여유(컨트롤러의 여유)에 더한다. 가정: 장면 물체의 여유(5 mm)와
/// 같은 거리가 되게 잡았다. 실행 기록의 뒤처짐(관절마다 다르게 늦는 만큼 길에서 벗어난다)으로 다시 정한다
pub const EXTRA_MARGIN_MM: f32 = 2.0;

/// 나무를 한 번에 뻗는 걸음 [mm] (팔이 움직이는 거리)
pub const STEP_MM: f64 = 60.0;
/// 나무 둘의 자세 수 상한. 넘으면 찾지 못한 것으로 본다
pub const MAX_NODES: usize = 20_000;
/// 나무를 뻗어 보는 횟수의 상한: 막히기만 하는 찾기(시작이 갇혔거나 방향 조건이 좁을 때)는 자세가 늘지 않아 자세 수
/// 상한으로는 끝나지 않는다
pub const MAX_EXTENDS: usize = 4 * MAX_NODES;
/// 지름길을 찾아보는 횟수
pub const SHORTCUT_TRIES: usize = 200;
/// 마구 고를 때 다른 나무의 뿌리를 고르는 몫 (그쪽으로 끌린다)
const GOAL_BIAS: f64 = 0.05;

/// 찾기의 씨앗 수 (0055의 3): 곧은 길이 막히면 씨앗 1 ~ 이 수로 따로 찾아(코어마다 나눠) 비용이 가장 작은 길을
/// 쓴다. 씨앗 이만큼을 마구 고르면 가장 싼 길(씨앗 14개 가운데)의 1.05배 안을 열에 아홉 얻는 물음이 33개 가운데
/// 31개(94 %)다. 기다림은 가장 늦은 씨앗을 따라 늘어 더 두지 않는다 (2026-12-08 재기)
pub const SEEDS: u64 = 5;

/// 길의 비용 [s] (0055의 3): 관절마다의 한계로 잰 시간. 토막마다 max(관절이 간 각 ÷ 그 관절의 속도 한계)를
/// 더하고, 안쪽 경유 자세마다 멈춤 하나(관절마다 속도 ÷ 가속 + 가속 ÷ 저크 가운데 가장 큰 값)를 더한다. 블렌드는
/// 모서리에서 서지 않게 하지만 겹침이 맞지 않는 모서리는 서므로 멈춤 하나로 센다.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathCost {
    speed: [f64; 6],
    stop: f64,
}

impl PathCost {
    /// 관절마다 속도 [rad/s], 가속 [rad/s²], 저크 [rad/s³] 한계.
    pub fn new(speed: [f64; 6], acceleration: [f64; 6], jerk: [f64; 6]) -> Self {
        let stop = (0..6)
            .map(|k| speed[k] / acceleration[k] + acceleration[k] / jerk[k])
            .fold(0.0, f64::max);
        Self { speed, stop }
    }

    /// 로봇 모델 파일의 이동 한계로 (컨트롤러가 관절 이동을 계획하는 한계).
    pub fn of_motion(motion: &MotionFile) -> Self {
        Self::new(
            motion.speed_rad_s,
            motion.acceleration_rad_s2,
            motion.jerk_rad_s3,
        )
    }

    /// 경유 자세(시작과 끝 포함)를 곧게 이은 길의 비용 [s].
    pub fn of(&self, waypoints: &[[f64; 6]]) -> f64 {
        let moving: f64 = waypoints
            .windows(2)
            .map(|pair| {
                (0..6)
                    .map(|k| (pair[1][k] - pair[0][k]).abs() / self.speed[k])
                    .fold(0.0, f64::max)
            })
            .sum();
        moving + self.stop * waypoints.len().saturating_sub(2) as f64
    }
}

/// 씨앗마다 따로 찾아 비용이 가장 작은 길 (같으면 앞 씨앗). 씨앗 1 ~ [`SEEDS`]를 스레드마다 나눠 돌린다. 곧은 길이
/// 지나거나 찾기 전에 막히면 모든 씨앗의 답이 같다. 모두 못 찾으면 씨앗 1의 까닭이다.
pub fn plan_best(
    check: SceneCheck<'_>,
    limits: [[f64; 2]; 6],
    keep: Option<&Upright>,
    cost: &PathCost,
    from: [f64; 6],
    to: [f64; 6],
) -> Result<Plan, NoPath> {
    let mut results: Vec<Result<Plan, NoPath>> = std::thread::scope(|scope| {
        let others: Vec<_> = (2..=SEEDS)
            .map(|seed| {
                scope.spawn(move || {
                    Planner::new(check, limits, seed)
                        .with_keep(keep)
                        .plan(from, to)
                })
            })
            .collect();
        let first = Planner::new(check, limits, 1)
            .with_keep(keep)
            .plan(from, to);
        let mut all = vec![first];
        all.extend(
            others
                .into_iter()
                .map(|handle| handle.join().expect("길 찾기 스레드가 멈췄다")),
        );
        all
    });
    let best = results
        .iter()
        .enumerate()
        .filter_map(|(index, result)| {
            result
                .as_ref()
                .ok()
                .map(|plan| (index, cost.of(&plan.waypoints)))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(index, _)| index);
    match best {
        Some(index) => results.swap_remove(index),
        None => results.swap_remove(0),
    }
}

/// 찾은 길.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    /// 시작부터 끝까지 경유 자세 [rad] (시작과 끝을 넣는다)
    pub waypoints: Vec<[f64; 6]>,
    /// 곧은 길로 지나갔다
    pub direct: bool,
    /// 길 전체에서 가장 빠듯한 것
    pub tightest: Clearance,
    /// 찾는 동안 만든 자세 수 (곧은 길이면 0)
    pub nodes: usize,
}

/// 길을 찾지 못했다.
#[derive(Debug, Clone, PartialEq)]
pub struct NoPath {
    /// 사람이 읽는 까닭
    pub detail: String,
    /// 막힌 곳: 막힌 시작·끝 자세, 또는 곧은 길이 막힌 자리 (관절 한계 밖이면 없다)
    pub blocked: Option<Box<PathReport>>,
    /// 방향 조건에 막혔을 때 가장 기운 곳
    pub tilt: Option<Leaning>,
}

impl NoPath {
    fn new(detail: String, blocked: Option<Box<PathReport>>) -> Self {
        Self {
            detail,
            blocked,
            tilt: None,
        }
    }

    fn tilted(detail: String, tilt: Leaning) -> Self {
        Self {
            detail,
            blocked: None,
            tilt: Some(tilt),
        }
    }
}

/// 자세 하나가 막혔다: 그 자세의 결과 (길의 몫 `at`).
fn pose_report(q: &[f64; 6], clearance: Clearance, at: f64) -> Box<PathReport> {
    Box::new(PathReport {
        samples: 1,
        tightest: clearance,
        at,
        q: *q,
    })
}

/// 씨앗을 정한 마구 수열 (SplitMix64).
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// [0, 1)
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// [0, n)
    fn below(&mut self, n: usize) -> usize {
        (self.unit() * n as f64) as usize % n.max(1)
    }
}

/// 길 찾기.
pub struct Planner<'a> {
    /// 길을 볼 것: `own`은 계획 여유를 더한 모형이다
    check: SceneCheck<'a>,
    /// 받침에 앉는 짝도 늘 보는 `own`: 앉고 떠나는 길 밖의 길을 찾고 줄일 때 쓴다
    strict: Model,
    /// 관절마다 [아래, 위] [rad]
    limits: [[f64; 2]; 6],
    /// 관절마다 1 rad가 팔에서 움직이는 거리 [mm]
    weights: [f64; 6],
    rng: Rng,
    /// 방향 조건 (모듈 설명)
    keep: Option<&'a Upright>,
    /// 찾기의 표본을 뽑는 무리와 그 양 끝 (방향 조건이 있을 때 찾기를 시작하며 정한다)
    family: Option<(Family, [f64; 6], [f64; 6])>,
}

/// 나무: 자세와 부모.
struct Tree {
    nodes: Vec<[f64; 6]>,
    parent: Vec<usize>,
}

impl Tree {
    fn new(root: [f64; 6]) -> Self {
        Self {
            nodes: vec![root],
            parent: vec![0],
        }
    }

    /// 뿌리까지의 자세 (이 자세부터).
    fn chain(&self, mut index: usize) -> Vec<[f64; 6]> {
        let mut out = vec![self.nodes[index]];
        while index != 0 {
            index = self.parent[index];
            out.push(self.nodes[index]);
        }
        out
    }
}

/// 한 걸음 뻗은 결과.
enum Extend {
    /// 목표에 닿았다 (새 자세 번호)
    Reached(usize),
    /// 목표 쪽으로 한 걸음 갔다 (새 자세 번호)
    Advanced(usize),
    /// 막혔다
    Trapped,
}

impl<'a> Planner<'a> {
    /// `check.own`은 계획 여유를 더한 모형이다 (모듈 설명).
    pub fn new(check: SceneCheck<'a>, limits: [[f64; 2]; 6], seed: u64) -> Self {
        let reach = check.own.reach();
        Self {
            strict: check.own.without_rest_contact(),
            check,
            limits,
            weights: reach.map(f64::from),
            rng: Rng::new(seed),
            keep: None,
            family: None,
        }
    }

    /// 방향 조건을 단다 (없으면 그대로).
    pub fn with_keep(mut self, keep: Option<&'a Upright>) -> Self {
        self.keep = keep;
        self
    }

    /// 받침에 앉는 짝도 보는 검사.
    fn strict(&self) -> SceneCheck<'_> {
        SceneCheck {
            own: &self.strict,
            ..self.check
        }
    }

    /// 두 자세 사이의 거리 [mm]: 관절마다 돈 각에 그 관절의 팔 길이를 곱해 더한다.
    pub fn distance(&self, a: &[f64; 6], b: &[f64; 6]) -> f64 {
        (0..6).map(|k| self.weights[k] * (a[k] - b[k]).abs()).sum()
    }

    /// 곧은 길이 지나가는가 (받침에 앉는 짝도 본다). 방향 조건이 있으면 그것부터 본다 (자세마다 정기구학 한 번이라
    /// 장면 검사보다 훨씬 싸다).
    fn free(&self, a: &[f64; 6], b: &[f64; 6]) -> bool {
        self.keep.is_none_or(|keep| keep.segment_ok(a, b)) && self.strict().passes(a, b)
    }

    fn within_limits(&self, q: &[f64; 6]) -> bool {
        q.iter()
            .zip(&self.limits)
            .all(|(v, [lo, hi])| *v >= *lo - 1e-9 && *v <= *hi + 1e-9)
    }

    /// 마구 고른 자세: 한계 안에서 고르게, 무리가 있으면 무리 안에서 (못 뽑으면 무리의 끝).
    fn sample(&mut self) -> [f64; 6] {
        let limits = self.limits;
        if let Some((family, start, end)) = self.family {
            let rng = &mut self.rng;
            return family
                .sample(&start, &end, &limits, || rng.unit())
                .unwrap_or(end);
        }
        std::array::from_fn(|k| limits[k][0] + (limits[k][1] - limits[k][0]) * self.rng.unit())
    }

    /// 길(경유 자세를 곧게 이은 것, 하나 이상)을 처음부터 끝까지 한 번에 본다: 처음부터 여유 안인 짝은 첫 자세에서
    /// 한 번만 정한다. 막히면 그 자리의 결과를 `Err`로.
    pub fn check(&self, waypoints: &[[f64; 6]]) -> Result<PathReport, Box<PathReport>> {
        let (first, rest) = waypoints
            .split_first()
            .expect("검사할 길에는 자세가 하나 이상 있다");
        self.check.polyline(first, rest)
    }

    /// `from`에서 `to`까지 길을 찾는다. 쉬는 자세 둘레(앉고 떠나는 길 위)의 끝은 쉬는 자세 위를 거친다. 시작은 여유
    /// 안이어도 겹치지만 않으면 되고, 끝은 모든 여유를 지켜야 한다.
    pub fn plan(&mut self, from: [f64; 6], to: [f64; 6]) -> Result<Plan, NoPath> {
        for (name, q) in [("시작", &from), ("끝", &to)] {
            if !self.within_limits(q) {
                return Err(NoPath::new(format!("{name} 자세가 관절 한계 밖이다"), None));
            }
        }
        if let Err(report) = self.check.polyline(&from, &[]) {
            return Err(NoPath::new(
                format!("시작 자세가 막혔다: {} (겹쳤다)", report.tightest.what),
                Some(report),
            ));
        }
        let here = self.check.clearance(&to, WINDOW_MM);
        if here.slack < 0.0 {
            return Err(NoPath::new(
                format!(
                    "끝 자세가 막혔다: {} (여유를 {:.1} mm 넘었다)",
                    here.what, -here.slack
                ),
                Some(pose_report(&to, here, 1.0)),
            ));
        }
        if let Some(keep) = self.keep {
            for (name, q, at) in [("시작", &from, 0.0), ("끝", &to, 1.0)] {
                let angle = keep.angle(q);
                if angle > keep.max() {
                    return Err(NoPath::tilted(
                        format!(
                            "{name} 자세가 방향 조건을 넘었다: {:.1}° (받는 각 {}°)",
                            angle.to_degrees(),
                            keep.max_deg()
                        ),
                        Leaning { angle, q: *q, at },
                    ));
                }
            }
        }
        let model = self.check.own;
        let above = model.rest_path().map(|(_, above)| above);
        let via_above = |q: [f64; 6]| match above {
            Some(above) if model.on_rest_path(&q) => above,
            _ => q,
        };
        let (start, end) = (via_above(from), via_above(to));
        let (middle, nodes) = if start == end {
            (vec![start], 0)
        } else {
            if let Some(keep) = self.keep {
                let leaning = keep.measure(&[start, end], &self.check.reach());
                if leaning.angle > keep.max() {
                    return Err(NoPath::tilted(
                        format!(
                            "방향을 지키는 길이 없다: 곧은 길이 {:.0}%에서 {:.1}° 기운다 (받는 각 {}°). 피해 가는 길도 J5, J6, J2+J3+J4가 같은 꼴로 바뀌어 같이 기운다",
                            leaning.at * 100.0,
                            leaning.angle.to_degrees(),
                            keep.max_deg()
                        ),
                        leaning,
                    ));
                }
            }
            let straight = self.strict().path(&start, &end);
            match straight {
                Ok(_) => (vec![start, end], 0),
                Err(direct) => {
                    let strict = self.strict();
                    if let Err(report) = strict.polyline(&start, &[]) {
                        return Err(NoPath::new(
                            format!(
                                "시작 쪽에서 길을 찾을 자세가 막혔다: {} (겹쳤다)",
                                report.tightest.what
                            ),
                            Some(report),
                        ));
                    }
                    let there = strict.clearance(&end, WINDOW_MM);
                    if there.slack < 0.0 {
                        return Err(NoPath::new(
                            format!(
                                "끝 쪽에서 길을 찾을 자세가 막혔다: {} (여유를 {:.1} mm 넘었다)",
                                there.what, -there.slack
                            ),
                            Some(pose_report(&end, there, 1.0)),
                        ));
                    }
                    if let Some(keep) = self.keep {
                        match keep.family(&start, &end) {
                            Some(family) => self.family = Some((family, start, end)),
                            None => {
                                return Err(NoPath::new(
                                    format!(
                                        "방향 조건으로는 피해 가는 길을 찾지 않는다: J1이 바꿀 수 있는 기울기(방향과 J1 축 사이 각의 두 배)가 남는 몫(받는 각 − 시작·끝의 기울기)보다 크다 (곧은 길은 {:.0}%에서 막힌다: {})",
                                        direct.at * 100.0,
                                        direct.tightest.what
                                    ),
                                    Some(direct),
                                ));
                            }
                        }
                    }
                    match self.connect(start, end) {
                        Ok((raw, nodes)) => (self.shortcut(raw), nodes),
                        Err(why) => {
                            return Err(NoPath::new(
                                format!(
                                    "{why} (곧은 길은 {:.0}%에서 막힌다: {})",
                                    direct.at * 100.0,
                                    direct.tightest.what
                                ),
                                Some(direct),
                            ));
                        }
                    }
                }
            }
        };
        let mut waypoints = Vec::with_capacity(middle.len() + 2);
        if start != from {
            waypoints.push(from);
        }
        waypoints.extend(middle);
        if end != to {
            waypoints.push(to);
        }
        let report = self.check(&waypoints).map_err(|report| {
            NoPath::new(
                format!("찾은 길을 다시 보니 막혔다: {}", report.tightest.what),
                Some(report),
            )
        })?;
        if let Some(keep) = self.keep {
            let leaning = keep.measure(&waypoints, &self.check.reach());
            if leaning.angle > keep.max() {
                return Err(NoPath::tilted(
                    format!(
                        "찾은 길을 다시 보니 방향 조건을 넘었다: {:.0}%에서 {:.1}° (받는 각 {}°)",
                        leaning.at * 100.0,
                        leaning.angle.to_degrees(),
                        keep.max_deg()
                    ),
                    leaning,
                ));
            }
        }
        Ok(Plan {
            direct: waypoints.len() <= 2 && nodes == 0,
            waypoints,
            tightest: report.tightest,
            nodes,
        })
    }

    /// RRT-Connect: 길(시작부터 끝까지)과 만든 자세 수.
    fn connect(&mut self, from: [f64; 6], to: [f64; 6]) -> Result<(Vec<[f64; 6]>, usize), String> {
        let mut trees = [Tree::new(from), Tree::new(to)];
        // trees[0]이 지금 뻗는 쪽. 바꿀 때마다 뒤집혔는지 적는다 (뒤집혔으면 trees[0]의 뿌리가 끝이다)
        let mut swapped = false;
        let mut extends = 0;
        while trees[0].nodes.len() + trees[1].nodes.len() < MAX_NODES {
            if extends >= MAX_EXTENDS {
                return Err(format!(
                    "나무를 {MAX_EXTENDS}번 뻗어도 길을 찾지 못했다 (자세 {}개)",
                    trees[0].nodes.len() + trees[1].nodes.len()
                ));
            }
            extends += 1;
            let target = if self.rng.unit() < GOAL_BIAS {
                trees[1].nodes[0]
            } else {
                self.sample()
            };
            if let Extend::Reached(a) | Extend::Advanced(a) = self.extend(&mut trees[0], &target) {
                let reached = trees[0].nodes[a];
                // 다른 나무가 새 자세에 닿을 때까지 뻗는다
                let mut result = self.extend(&mut trees[1], &reached);
                while let Extend::Advanced(_) = result {
                    result = self.extend(&mut trees[1], &reached);
                }
                if let Extend::Reached(b) = result {
                    let mut first = trees[0].chain(a);
                    first.reverse(); // 뿌리 → a
                    let second = trees[1].chain(b); // b → 뿌리
                    first.extend(second.into_iter().skip(1));
                    if swapped {
                        first.reverse();
                    }
                    return Ok((first, trees[0].nodes.len() + trees[1].nodes.len()));
                }
            }
            trees.swap(0, 1);
            swapped = !swapped;
        }
        Err(format!("자세 {MAX_NODES}개를 만들어도 길을 찾지 못했다"))
    }

    /// 나무에서 목표에 가장 가까운 자세로부터 목표 쪽으로 한 걸음 뻗는다.
    fn extend(&mut self, tree: &mut Tree, target: &[f64; 6]) -> Extend {
        let (near, distance) = tree
            .nodes
            .iter()
            .enumerate()
            .map(|(i, q)| (i, self.distance(q, target)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .expect("나무에는 뿌리가 있다");
        let start = tree.nodes[near];
        let (next, reached) = if distance <= STEP_MM {
            (*target, true)
        } else {
            let u = STEP_MM / distance;
            (
                std::array::from_fn(|k| start[k] + (target[k] - start[k]) * u),
                false,
            )
        };
        if !self.within_limits(&next) || !self.free(&start, &next) {
            return Extend::Trapped;
        }
        tree.nodes.push(next);
        tree.parent.push(near);
        let index = tree.nodes.len() - 1;
        if reached {
            Extend::Reached(index)
        } else {
            Extend::Advanced(index)
        }
    }

    /// 지름길 ([`shorten`]).
    fn shortcut(&mut self, path: Vec<[f64; 6]>) -> Vec<[f64; 6]> {
        let mut rng = std::mem::replace(&mut self.rng, Rng::new(0));
        let out = shorten(path, &mut rng, |a, b| self.free(a, b));
        self.rng = rng;
        out
    }
}

/// 지름길: 마구 고른 두 경유 자세 사이가 곧게 지나가면(`free`) 사이를 뺀다. 끝에 앞에서부터 가장 멀리 곧게 닿는
/// 자세로 건너뛰기를 한 번 한다.
///
/// 막힌 것으로 본 짝은 다시 검사하지 않는다: 같은 두 자세면 답이 같다. 길이 줄어 경유 자세가 셋이 되면 고를 수 있는
/// 짝이 (시작, 끝) 하나뿐인데, 그 짝은 곧은 길이 막혀서 찾기를 시작한 짝이다. 다시 검사하던 때는 남은 시도가 모두
/// 그 긴 토막의 검사여서, 막힌 오가기 33개에서 한 번 시간의 79 %가 지름길이었다 (2026-12-08 재기). 마구 고르기는
/// 그대로 뽑으므로 나오는 길과 그 뒤의 수열은 바꾸기 전과 같다.
fn shorten(
    mut path: Vec<[f64; 6]>,
    rng: &mut Rng,
    mut free: impl FnMut(&[f64; 6], &[f64; 6]) -> bool,
) -> Vec<[f64; 6]> {
    // 많아야 시도 수만큼이라 다 훑어도 검사 한 번(ms)보다 훨씬 싸다
    let mut blocked: Vec<([f64; 6], [f64; 6])> = Vec::new();
    for _ in 0..SHORTCUT_TRIES {
        if path.len() <= 2 {
            break;
        }
        let i = rng.below(path.len() - 2);
        let j = i + 2 + rng.below(path.len() - i - 2);
        let pair = (path[i], path[j]);
        if blocked.contains(&pair) {
            continue;
        }
        if free(&path[i], &path[j]) {
            path.drain(i + 1..j);
        } else {
            blocked.push(pair);
        }
    }
    let mut out = vec![path[0]];
    let mut i = 0;
    while i < path.len() - 1 {
        let mut j = path.len() - 1;
        while j > i + 1 && (blocked.contains(&(path[i], path[j])) || !free(&path[i], &path[j])) {
            j -= 1;
        }
        out.push(path[j]);
        i = j;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_random_sequence_repeats_with_the_same_seed() {
        let mut a = Rng::new(7);
        let mut b = Rng::new(7);
        let mut c = Rng::new(8);
        let xs: Vec<f64> = (0..5).map(|_| a.unit()).collect();
        let ys: Vec<f64> = (0..5).map(|_| b.unit()).collect();
        let zs: Vec<f64> = (0..5).map(|_| c.unit()).collect();
        assert_eq!(xs, ys);
        assert_ne!(xs, zs);
        assert!(xs.iter().all(|x| (0.0..1.0).contains(x)));
        assert!((0..100).all(|_| a.below(3) < 3));
    }

    /// 막힌 짝도 다시 검사하던 바꾸기 전의 지름길.
    fn shorten_rechecking(
        mut path: Vec<[f64; 6]>,
        rng: &mut Rng,
        mut free: impl FnMut(&[f64; 6], &[f64; 6]) -> bool,
    ) -> Vec<[f64; 6]> {
        for _ in 0..SHORTCUT_TRIES {
            if path.len() <= 2 {
                break;
            }
            let i = rng.below(path.len() - 2);
            let j = i + 2 + rng.below(path.len() - i - 2);
            if free(&path[i], &path[j]) {
                path.drain(i + 1..j);
            }
        }
        let mut out = vec![path[0]];
        let mut i = 0;
        while i < path.len() - 1 {
            let mut j = path.len() - 1;
            while j > i + 1 && !free(&path[i], &path[j]) {
                j -= 1;
            }
            out.push(path[j]);
            i = j;
        }
        out
    }

    #[test]
    fn the_shortcut_gives_the_same_path_without_rechecking_blocked_pairs() {
        // 경유 자세 60개. 가짜 검사는 두 자세로만 정해진다: 15칸 넘게 건너뛰는 짝(곧 시작 → 끝)은 늘 막히고, 나머지는
        // 자세 값에 따라 막히거나 지난다
        let path: Vec<[f64; 6]> = (0..60)
            .map(|k| [k as f64, (k * 7 % 11) as f64, 0.0, 0.0, 0.0, 0.0])
            .collect();
        let free = |a: &[f64; 6], b: &[f64; 6]| {
            b[0] - a[0] < 15.0 && (a[0] * 13.0 + b[0] * 7.0 + a[1]) as i64 % 3 != 0
        };
        let (mut before, mut after) = (0, 0);
        for seed in 0..20 {
            let (mut old_rng, mut new_rng) = (Rng::new(seed), Rng::new(seed));
            let old = shorten_rechecking(path.clone(), &mut old_rng, |a, b| {
                before += 1;
                free(a, b)
            });
            let new = shorten(path.clone(), &mut new_rng, |a, b| {
                after += 1;
                free(a, b)
            });
            assert_eq!(old, new, "씨앗 {seed}");
            assert!(new.len() > 2, "시작 → 끝은 막혔다");
            assert_eq!(old_rng.next_u64(), new_rng.next_u64(), "뒤의 수열도 같다");
        }
        assert!(after * 2 < before, "검사 {before}번 → {after}번");
    }

    /// 비용: 토막마다 가장 오래 걸리는 관절(제 속도 한계로), 안쪽 경유 자세마다 멈춤 하나.
    #[test]
    fn the_cost_times_each_joint_at_its_own_speed_and_stops_at_each_corner() {
        let cost = PathCost::new(
            [1.0, 2.0, 1.0, 1.0, 1.0, 1.0],
            [2.0; 6],
            [10.0, 10.0, 10.0, 10.0, 10.0, 4.0],
        );
        // 멈춤: J2는 2/2 + 2/10 = 1.2 s, J6은 1/2 + 2/4 = 1.0 s
        assert!((cost.stop - 1.2).abs() < 1e-12);
        let a = [0.0; 6];
        let b = [0.5, 1.6, 0.0, 0.0, 0.0, 0.0];
        // J1 0.5 s, J2는 1.6 rad를 2 rad/s로 0.8 s
        assert!((cost.of(&[a, b]) - 0.8).abs() < 1e-12);
        let c = [0.5, 1.6, 0.3, 0.0, 0.0, 0.0];
        assert!((cost.of(&[a, b, c]) - (0.8 + 0.3 + 1.2)).abs() < 1e-12);
        assert_eq!(cost.of(&[a]), 0.0);
    }

    use std::sync::Arc;

    use horibot_collision::{CollisionSettings, PartSpec, RestContact, Rules, Scene};
    use horibot_kinematics::Kinematics;
    use parry3d::math::Vector;

    static NO_RULES: Rules = Rules {
        touch: Vec::new(),
        margins: Vec::new(),
    };

    /// 한 모형으로 보는 검사 (명령 줄처럼 `grip` = `own`).
    fn checker<'a>(model: &'a Model, scene: &'a Scene) -> SceneCheck<'a> {
        SceneCheck {
            own: model,
            grip: model,
            scene,
            rules: &NO_RULES,
        }
    }

    /// 지금 팔과 같은 꼴의 기구학 (로봇 설정의 [kinematics])
    fn arm() -> Kinematics {
        let mm = |x: f64, y: f64, z: f64| [x * 1e-3, y * 1e-3, z * 1e-3];
        Kinematics::new(
            [
                mm(0.0, 0.0, 0.0),
                mm(0.0, 0.0, 160.0),
                mm(0.0, 0.0, 220.0),
                mm(0.0, 0.0, 180.0),
                mm(0.0, 79.21, 0.0),
                mm(0.0, 0.0, 70.31),
            ],
            [
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 0.0],
            ],
            [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],
            mm(0.0, 32.6, 0.0),
        )
        .expect("팔")
    }

    fn cube(center: [f32; 3], half: f32) -> Vec<Vector> {
        let mut points = Vec::new();
        for x in [-half, half] {
            for y in [-half, half] {
                for z in [-half, half] {
                    points.push(Vector::new(center[0] + x, center[1] + y, center[2] + z));
                }
            }
        }
        points
    }

    /// 링크 6 원점에 상자 하나만 단 팔과, J1만 돌리는 곧은 길의 가운데(손목이 지나가는 자리)에 놓은 상자 물체.
    fn blocked_scene() -> (Model, Scene, [f64; 6], [f64; 6]) {
        let kinematics = arm();
        let hand = PartSpec {
            name: "손".to_owned(),
            group: "손".to_owned(),
            frame: String::new(),
            link: 6,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![cube([0.0; 3], 15.0)]),
            sweep: None,
        };
        let settings = CollisionSettings {
            margin_mm: 3.0,
            planes: Vec::new(),
            rest_contact: None,
        };
        let model = Model::new(&kinematics, vec![hand], &settings, None).expect("모델");
        let from = [-0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        let to = [0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        let middle = kinematics.link_frames(&[0.0, 0.5, 1.2, 0.0, 0.0, 0.0])[5].position;
        let mut scene = Scene::default();
        let center = middle.map(|v| (v * 1e3) as f32);
        scene
            .add("가운데 상자", 5.0, &[cube(center, 25.0)])
            .expect("물체");
        (model, scene, from, to)
    }

    fn limits() -> [[f64; 2]; 6] {
        [
            [-PI_2, PI_2],
            [-0.5, 1.5],
            [0.0, 2.5],
            [-PI_2, PI_2],
            [-PI_2, PI_2],
            [-0.1, 0.1],
        ]
    }

    const PI_2: f64 = std::f64::consts::FRAC_PI_2;

    #[test]
    fn a_blocked_straight_path_is_routed_around_the_object() {
        let (model, scene, from, to) = blocked_scene();
        assert!(
            model.check_path(&from, &to, &scene).is_err(),
            "곧은 길이 막혀야 시험이 된다"
        );
        let mut planner = Planner::new(checker(&model, &scene), limits(), 3);
        let plan = planner.plan(from, to).expect("길");
        assert!(!plan.direct);
        assert!(plan.waypoints.len() >= 3);
        assert_eq!(plan.waypoints[0], from);
        assert_eq!(*plan.waypoints.last().unwrap(), to);
        assert!(plan.tightest.slack >= 0.0);
        assert!(planner.check(&plan.waypoints).is_ok());
    }

    #[test]
    fn the_same_seed_finds_the_same_path() {
        let (model, scene, from, to) = blocked_scene();
        let first = Planner::new(checker(&model, &scene), limits(), 5)
            .plan(from, to)
            .expect("길");
        let second = Planner::new(checker(&model, &scene), limits(), 5)
            .plan(from, to)
            .expect("길");
        assert_eq!(first.waypoints, second.waypoints);
    }

    /// 씨앗마다 따로 찾은 길 가운데 비용이 가장 작은 것(같으면 앞 씨앗)이고, 다시 물어도 같다.
    #[test]
    fn the_best_of_the_seeds_is_the_cheapest_and_always_the_same() {
        let (model, scene, from, to) = blocked_scene();
        let check = checker(&model, &scene);
        // J1이 가장 느리다: J1을 덜 돌리는 길이 싸다
        let cost = PathCost::new([0.3, 1.0, 1.0, 1.0, 1.0, 1.0], [1.0; 6], [5.0; 6]);
        let each: Vec<Plan> = (1..=SEEDS)
            .map(|seed| {
                Planner::new(check, limits(), seed)
                    .plan(from, to)
                    .expect("길")
            })
            .collect();
        let costs: Vec<f64> = each.iter().map(|plan| cost.of(&plan.waypoints)).collect();
        assert!(
            costs.iter().any(|&c| c != costs[0]),
            "씨앗마다 길이 달라야 시험이 된다: {costs:?}"
        );
        let cheapest = costs
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|(index, _)| index)
            .unwrap();
        let best = plan_best(check, limits(), None, &cost, from, to).expect("길");
        assert_eq!(best.waypoints, each[cheapest].waypoints);
        assert!(costs.iter().all(|&c| cost.of(&best.waypoints) <= c));
        let again = plan_best(check, limits(), None, &cost, from, to).expect("길");
        assert_eq!(again.waypoints, best.waypoints);
    }

    /// 시작 자세가 물체의 여유 안이면(겹치지는 않는다) 빠져나가는 길은 찾고, 끝 자세가 여유 안이면 찾지 않고 그
    /// 자세를 막힌 곳으로 낸다.
    #[test]
    fn a_start_inside_a_margin_may_leave_but_an_end_there_is_refused() {
        let (model, scene, from, to) = blocked_scene();
        let probe = checker(&model, &scene);
        // J1을 가운데(물체 안)에서 + 쪽으로 돌려, 물체(여유 5 mm)에서 1 ~ 3 mm 떨어진 자세
        let near = (1..4000)
            .map(|k| [f64::from(k) * 1e-4, 0.5, 1.2, 0.0, 0.0, 0.0])
            .find(|q| {
                let here = probe.clearance(q, WINDOW_MM);
                here.distance > 1.0 && here.distance < 3.0
            })
            .expect("여유 안의 자세");
        let plan = Planner::new(probe, limits(), 1)
            .plan(near, to)
            .expect("빠져나가는 길");
        assert!(plan.direct, "멀어지는 곧은 길");
        let refused = Planner::new(probe, limits(), 1)
            .plan(from, near)
            .unwrap_err();
        assert!(
            refused.detail.contains("끝 자세가 막혔다"),
            "{}",
            refused.detail
        );
        let blocked = refused.blocked.expect("막힌 곳");
        assert_eq!((blocked.q, blocked.at), (near, 1.0));
        assert_eq!(blocked.tightest.other, "가운데 상자");
    }

    /// 쉬는 자세(J2만 다른 쉬는 자세 위의 밑)에서 떠나고 오는 길: 곧은 길이 비어 있어도 쉬는 자세 위를 거친다.
    #[test]
    fn leaving_and_reaching_rest_go_through_the_pose_above_it() {
        let kinematics = arm();
        let part = |name: &str, link: usize, center: [f32; 3]| PartSpec {
            name: name.to_owned(),
            group: name.to_owned(),
            frame: String::new(),
            link,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![cube(center, 15.0)]),
            sweep: None,
        };
        let settings = CollisionSettings {
            margin_mm: 3.0,
            planes: Vec::new(),
            rest_contact: Some(RestContact {
                groups: vec!["손".to_owned()],
                on: "받침".to_owned(),
                to: "rest_above".to_owned(),
                within: 2f64.to_radians(),
            }),
        };
        let rest = [-0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        let above = [-0.6, 0.3, 1.2, 0.0, 0.0, 0.0];
        let parts = vec![part("손", 6, [0.0; 3]), part("받침", 0, [0.0, 0.0, -500.0])];
        let model = Model::new(&kinematics, parts, &settings, Some((&rest, &above))).expect("모델");
        let empty = Scene::default();
        let far = [0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        assert!(model.check_path(&rest, &far, &empty).is_ok());
        let plan = |from, to| {
            Planner::new(checker(&model, &empty), limits(), 1)
                .plan(from, to)
                .expect("길")
                .waypoints
        };
        assert_eq!(plan(rest, far), vec![rest, above, far]);
        assert_eq!(plan(far, rest), vec![far, above, rest]);
        assert_eq!(plan(rest, above), vec![rest, above]);
        assert_eq!(plan(above, rest), vec![above, rest]);
        assert_eq!(plan(above, far), vec![above, far]);
    }

    /// 곧은 길의 가운데에서 손이 받침(링크 0) 위 4 mm를 지나간다: 컨트롤러의 여유(3 mm)로는 곧게 가고, 계획 여유를
    /// 더한 모형(5 mm)으로는 비켜 가며 길 전체가 5 mm 넘게 떨어진다.
    #[test]
    fn a_path_keeps_the_planning_margin_from_the_robot_itself() {
        let kinematics = arm();
        let part = |name: &str, link: usize, center: [f32; 3], half: f32| PartSpec {
            name: name.to_owned(),
            group: name.to_owned(),
            frame: String::new(),
            link,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![cube(center, half)]),
            sweep: None,
        };
        let from = [-0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        let to = [0.6, 0.5, 1.2, 0.0, 0.0, 0.0];
        let middle = kinematics.link_frames(&[0.0, 0.5, 1.2, 0.0, 0.0, 0.0])[5];
        let [x, y, z] = middle.position.map(|v| (v * 1e3) as f32);
        // 손(반 15 mm 상자)은 링크 6과 같이 기울어 있다: 가장 낮은 꼭짓점이 가운데에서 내려간 만큼. J1만 도는 길이라
        // 손의 높이는 길 내내 같다. 그 4 mm 밑에 넓은 받침(반 40 mm)의 윗면을 두어 가운데에서 곧게 4 mm가 된다
        let r = middle.rotation;
        let drop = 15.0 * (r[2][0].abs() + r[2][1].abs() + r[2][2].abs()) as f32;
        let base = part("받침", 0, [x, y, z - drop - 4.0 - 40.0], 40.0);
        let settings = CollisionSettings {
            margin_mm: 3.0,
            planes: Vec::new(),
            rest_contact: None,
        };
        let model = Model::new(
            &kinematics,
            vec![part("손", 6, [0.0; 3], 15.0), base],
            &settings,
            None,
        )
        .expect("모델");
        let empty = Scene::default();
        let direct = Planner::new(checker(&model, &empty), limits(), 2)
            .plan(from, to)
            .expect("길");
        assert!(direct.direct, "컨트롤러의 여유로는 곧게 간다");
        assert!(
            (direct.tightest.distance - 4.0).abs() < 0.5,
            "{:?}",
            direct.tightest
        );
        let planning = model.with_margin(model.margin() + EXTRA_MARGIN_MM);
        let mut planner = Planner::new(checker(&planning, &empty), limits(), 2);
        let around = planner.plan(from, to).expect("길");
        assert!(!around.direct, "계획 여유로는 비켜 간다");
        assert!(around.tightest.distance >= 5.0, "{:?}", around.tightest);
        assert!(around.tightest.slack >= 0.0);
    }

    /// 링크 6의 z를 위로 지키는 팔 (J2+J3+J4 = 0, J6 = 0이면 위를 본다: 끝 물기의 블록 윗면)과, J1만 도는 곧은
    /// 길의 가운데에서 손목이 지나는 자리에 놓은 상자.
    fn level_scene() -> (Model, Scene, [f64; 6], [f64; 6]) {
        let kinematics = arm();
        let hand = PartSpec {
            name: "손".to_owned(),
            group: "손".to_owned(),
            frame: String::new(),
            link: 6,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![cube([0.0; 3], 15.0)]),
            sweep: None,
        };
        let settings = CollisionSettings {
            margin_mm: 3.0,
            planes: Vec::new(),
            rest_contact: None,
        };
        let model = Model::new(&kinematics, vec![hand], &settings, None).expect("모델");
        let from = [-0.6, 0.5, 1.0, -1.5, 0.0, 0.0];
        let to = [0.6, 0.5, 1.0, -1.5, 0.0, 0.0];
        let middle = kinematics.link_frames(&[0.0, 0.5, 1.0, -1.5, 0.0, 0.0])[5].position;
        let mut scene = Scene::default();
        let center = middle.map(|v| (v * 1e3) as f32);
        scene
            .add("가운데 상자", 5.0, &[cube(center, 25.0)])
            .expect("물체");
        (model, scene, from, to)
    }

    fn level(max_deg: f64) -> Upright {
        Upright::new(arm(), [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], max_deg).expect("조건")
    }

    #[test]
    fn a_kept_axis_stays_level_on_the_way_around() {
        let (model, scene, from, to) = level_scene();
        assert!(
            model.check_path(&from, &to, &scene).is_err(),
            "곧은 길이 막혀야 시험이 된다"
        );
        let keep = level(4.0);
        let plan = |seed| {
            Planner::new(checker(&model, &scene), limits(), seed)
                .with_keep(Some(&keep))
                .plan(from, to)
                .expect("길")
        };
        let found = plan(3);
        assert!(!found.direct && found.waypoints.len() >= 3);
        // 무리 안이라 J2+J3+J4와 J6이 그대로고, 설계 기구학에서 기울지 않는다
        for q in &found.waypoints {
            assert!((q[1] + q[2] + q[3]).abs() < 1e-9, "{q:?}");
            assert_eq!(q[5], 0.0);
        }
        let worst = keep.measure(&found.waypoints, &[1.0; 6]);
        assert!(worst.angle.to_degrees() < 1e-6, "{worst:?}");
        assert_eq!(plan(3).waypoints, found.waypoints, "같은 씨앗이면 같은 길");
    }

    /// 시작이나 끝이 받는 각을 넘으면 찾지 않고, 그 자세를 가장 기운 곳으로 낸다.
    #[test]
    fn a_tilted_start_or_end_is_refused_without_search() {
        let (model, scene, from, to) = level_scene();
        let keep = level(4.0);
        let plan = |a, b| {
            Planner::new(checker(&model, &scene), limits(), 1)
                .with_keep(Some(&keep))
                .plan(a, b)
                .unwrap_err()
        };
        // J4만 0.1 rad(5.7°) 돌리면 링크 6의 z가 그만큼 기운다
        let mut tilted = to;
        tilted[3] += 0.1;
        for (a, b, name, at) in [(from, tilted, "끝", 1.0), (tilted, from, "시작", 0.0)] {
            let refused = plan(a, b);
            assert!(
                refused
                    .detail
                    .contains(&format!("{name} 자세가 방향 조건을 넘었다")),
                "{}",
                refused.detail
            );
            let tilt = refused.tilt.expect("가장 기운 곳");
            assert!((tilt.angle.to_degrees() - 0.1f64.to_degrees()).abs() < 1e-9);
            assert_eq!((tilt.q, tilt.at), (tilted, at));
        }
    }

    #[test]
    fn a_free_straight_path_is_kept_and_blocked_ends_are_refused() {
        let (model, _, from, to) = blocked_scene();
        let empty = Scene::default();
        let plan = Planner::new(checker(&model, &empty), limits(), 1)
            .plan(from, to)
            .expect("길");
        assert!(plan.direct);
        assert_eq!(plan.waypoints, vec![from, to]);
        // 끝 자세가 물체 안이면 찾지 않는다
        let (model, scene, from, _) = blocked_scene();
        let inside = [0.0, 0.5, 1.2, 0.0, 0.0, 0.0];
        let error = Planner::new(checker(&model, &scene), limits(), 1)
            .plan(from, inside)
            .unwrap_err();
        assert!(
            error.detail.contains("끝 자세가 막혔다"),
            "{}",
            error.detail
        );
        // 한계 밖
        let error = Planner::new(checker(&model, &scene), limits(), 1)
            .plan(from, [0.0, 0.5, 3.0, 0.0, 0.0, 0.0])
            .unwrap_err();
        assert!(error.detail.contains("관절 한계 밖"), "{}", error.detail);
        assert!(error.blocked.is_none());
    }
}
