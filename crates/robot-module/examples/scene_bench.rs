//! 재기 2 (docs/decisions/0046-software-foundation.md의 11): 탑을 블록 하나하나로 넣은 장면에서 로봇 모듈 검사의 두
//! 물음(이동 검사의 자세 하나, 흐름 목표 하나)의 시간을 재고, 동작마다 지나는 물체 여유의 가장 큰 값을 찾는다.
//! 입력은 설계 코드가 쓰고 이 도구를 부른다 (`uv run python -m horibot_design.studies.jenga bench`):
//!
//!     cargo run --release -p horibot-robot-module --example scene_bench -- --model <로봇 모델 파일>
//!         --scene <장면 파일> --motions <동작 파일> [--collision data/collision] [--speed-deg-s 30]
//!         [--rate-hz 30] [--out <결과 파일>] [--compare [--poses <자세 파일>]]
//!         [--search [--seeds 20] [--threads 1] [--only 이름|이름] [--grasp-queries <물음 파일> --grasp-scene <장면 파일>]
//!         [--blend] [--best]]
//!
//! `--compare`는 재지 않고 얼린 옛 셈(horibot-collision-reference)과 답을 견준다 (build/optimization-2026-12-07/plan.md의
//! C0): 동작마다 길 검사, 같은 걸음의 자세 하나씩, 흐름 목표 사이의 길. `--poses`(부딪힘 검토의 자세 파일,
//! `[{"tag": …, "q_deg": […]}, …]`)를 주면 자세마다 로봇 자신의 두 질문과 이웃한 자세 사이의 관절 이동도 견준다.
//! 하나라도 다르면 오류로 끝난다.
//!
//! `--search`는 길 찾기(RRT-Connect와 지름길, 0046의 5)의 시간과 길의 꼴을 잰다 (고치기 전후를 견주는 자):
//! 장면 여유로 곧은 길이 막힌 오가기마다, 그리고 잡기 물음마다 씨앗 1 ~ `--seeds`로 `Planner::plan`을 돌려 시간·길의
//! 꼴을 내고, IK 한 번의 시간도 잰다. `Planner`가 안을 내보이지 않아, 찾기·지름길의 시간과 센 수는 그 알고리즘을
//! 베낀 것(`Replica`)으로 재고, 베낀 것이 `Planner::plan`과 같은 길을 내는지 물음·씨앗마다 견준다.
//!
//! `--blend`(`--search`와 같이)는 찾은 길을 컨트롤러의 셈(레포 `data/`의 로봇 설정과 설치 설정, 한계 100 %, 100 Hz)으로
//! 경유 자세마다 서는 이동과 블렌드한 이동(0033의 블렌드: 로봇 모듈처럼 20 → 5 → 0 mm의 차례로 이동 검사를 지난 첫
//! 값)으로 계획해 시간을 견준다. 길마다 비용(`path::PathCost`, 관절마다의 한계로 잰 시간)도 적는다.
//! `--best`는 오가기마다 로봇 모듈과 같은 찾기
//! (`path::plan_best`: 씨앗 1 ~ `path::SEEDS`를 스레드로 나눠 비용이 가장 작은 길)를 하나씩 차례로 한 번 더 돌려 그
//! 시간(사용자가 기다리는 시간)과 고른 길을 적는다. 비용의 한계는 로봇 모델 파일의 이동 한계다.
//!
//! 동작 파일은 `{"motions": [{"name": …, "kind": …, "fingers_mm": …, "touch": [물체 이름…], "line": true,
//! "poses": [{"q_deg": [J1 … J6], "flange_m": 4×4 또는 null}, …]}]}`이다. 설계 코드의 관절 각은 축 기울기 없는
//! 설계 기구학으로 푼 것이라, 플랜지 자세가 있는 자세는 컨트롤러처럼 로봇 모델의 기구학(보정한 축 기울기 포함)으로
//! 다시 풀고, 손끝 직선(`line`)은 1 mm마다 푼다. 플랜지 자세가 없는 자세(준비 자세)는 관절 각 그대로다. 동작마다
//! 로봇 모듈의 이동처럼 본다: 로봇 자신·책상·벽은 쓸고 간 손가락과 컨트롤러의 여유, 물체는 그 동작의 손가락 폭과
//! 물체의 여유이고, 손가락과 `touch`의 물체는 닿아도 된다.
//! - 이동 검사: 길 전체를 [`SceneCheck::polyline`]으로 한 번 본다 (시간, 검사한 자세 수, 막혔는지).
//! - 자세 하나의 시간: 길이 막혀도 끝까지, polyline과 같은 걸음(남는 거리만큼, 적어도 0.5 mm)으로 자세마다
//!   [`SceneCheck::clearance`]를 잰다.
//! - 흐름 목표 하나의 시간: 관절 속도 한계로 초당 `rate_hz`번 보낸 목표처럼 길을 나눠, 이웃한 목표 사이를
//!   [`SceneCheck::path`]로 본다.
//! - 지나는 여유: 장면의 물체 여유를 모두 같은 값으로 바꿔 길이 지나는 가장 큰 값 (0.1 mm 단위,
//!   [`MAX_MARGIN_MM`]까지)과 그보다 0.1 mm 큰 여유에서 막는 짝.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use horibot_collision::{
    ArmSide, Fingers, MIN_STEP_MM, Model, OtherSide, PathReport, RobotFile, Rules, Scene,
    SceneCheck, WINDOW_MM,
};
use horibot_collision_reference as old;
use horibot_kinematics::{Kinematics, Pose, PoseLine};
use serde::{Deserialize, Serialize};

/// 지나는 여유를 찾는 위 끝 [mm]
const MAX_MARGIN_MM: f32 = 10.0;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MotionFile {
    motions: Vec<Motion>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Motion {
    name: String,
    /// 동작의 종류 (요약을 종류마다 나눈다)
    kind: String,
    /// 손가락 열림 폭 [mm]
    fingers_mm: f64,
    /// 손가락이 닿아도 되는 물체 이름
    #[serde(default)]
    touch: Vec<String>,
    /// 이웃한 자세 사이를 손끝 직선으로 간다 (아니면 관절 공간의 곧은 토막)
    #[serde(default)]
    line: bool,
    poses: Vec<MotionPose>,
}

/// 동작의 자세 하나.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MotionPose {
    /// 설계 기구학(축 기울기 없음)의 관절 각 [°]
    q_deg: [f64; 6],
    /// 플랜지 자세 (베이스, 4×4, m). 없으면 관절 자세라 관절 각 그대로 간다 (준비 자세)
    flange_m: Option<[[f64; 4]; 4]>,
}

/// 손끝 직선을 다시 푸는 걸음 [mm], [°]
const LINE_STEP_MM: f64 = 1.0;
const LINE_STEP_DEG: f64 = 0.5;
/// 다시 푼 관절 각이 설계 관절 각에서, 또는 손끝 직선의 이웃한 풀이끼리 관절 하나가 이보다 많이 돌면 다른 IK 해로
/// 넘어간 것이다 [°]. 1 mm 걸음에서 손목 특이 자세 둘레는 5°쯤 돈다 (2026-12-07 첫 재기)
const BRANCH_DEG: f64 = 20.0;

/// 다시 푼 길과, 설계 플랜지 자세와 로봇 모델의 축 기울기 없는 정기구학의 차이.
struct Solved {
    path: Vec<[f64; 6]>,
    /// 설계 플랜지 자세 ↔ 로봇 모델의 기울기 없는 정기구학(설계 관절 각) [mm], [°]: 둘이 같은 모형인지
    design_mm: f64,
    design_deg: f64,
    /// 설계 관절 각 ↔ 다시 푼 관절 각 [°]: 보정(축 기울기)이 바꾼 크기
    moved_deg: f64,
}

fn pose_of(m: &[[f64; 4]; 4]) -> Pose {
    Pose {
        rotation: std::array::from_fn(|r| std::array::from_fn(|c| m[r][c])),
        position: std::array::from_fn(|r| m[r][3]),
    }
}

/// 두 자세의 위치 차이 [mm]와 회전 차이 [°].
fn pose_gap(a: &Pose, b: &Pose) -> (f64, f64) {
    let shift = (0..3)
        .map(|k| (a.position[k] - b.position[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    let line = PoseLine::new(a, b);
    (shift * 1e3, line.angle().to_degrees())
}

/// 동작의 길을 로봇 모델의 기구학(보정한 축 기울기 포함)으로 다시 푼다: 컨트롤러처럼 플랜지 자세를 풀고(설계 관절
/// 각에 가장 가까운 해), 손끝 직선이면 [`LINE_STEP_MM`]·[`LINE_STEP_DEG`]마다 앞 풀이에 가장 가까운 해로 푼다.
fn solve_path(
    motion: &Motion,
    kin: &Kinematics,
    nominal: &Kinematics,
    limits: &[(f64, f64); 6],
) -> Result<Solved, String> {
    let (mut design_mm, mut design_deg, mut moved_deg) = (0.0f64, 0.0f64, 0.0f64);
    let mut corners: Vec<([f64; 6], Option<Pose>)> = Vec::with_capacity(motion.poses.len());
    for (i, pose) in motion.poses.iter().enumerate() {
        let design = pose.q_deg.map(f64::to_radians);
        let Some(flange) = &pose.flange_m else {
            corners.push((design, None));
            continue;
        };
        let target = pose_of(flange);
        let (mm, deg) = pose_gap(&nominal.forward(&design), &target);
        design_mm = design_mm.max(mm);
        design_deg = design_deg.max(deg);
        let q = kin
            .closest_solution(&target, &design, limits)
            .ok_or_else(|| format!("{}: 자세 {i}를 로봇 모델로 풀지 못했다", motion.name))?;
        let moved = (0..6)
            .map(|k| (q[k] - design[k]).abs().to_degrees())
            .fold(0.0, f64::max);
        if moved > BRANCH_DEG {
            return Err(format!(
                "{}: 자세 {i}의 풀이가 설계 관절 각에서 {moved:.1}° 떨어졌다 (다른 해)",
                motion.name
            ));
        }
        moved_deg = moved_deg.max(moved);
        corners.push((q, Some(target)));
    }
    if !motion.line {
        return Ok(Solved {
            path: corners.into_iter().map(|(q, _)| q).collect(),
            design_mm,
            design_deg,
            moved_deg,
        });
    }
    let mut path = vec![corners[0].0];
    for w in corners.windows(2) {
        let (Some(a), Some(b)) = (&w[0].1, &w[1].1) else {
            return Err(format!("{}: 손끝 직선에 관절 자세가 있다", motion.name));
        };
        let line = PoseLine::new(a, b);
        let n = ((line.length() * 1e3 / LINE_STEP_MM).ceil())
            .max((line.angle().to_degrees() / LINE_STEP_DEG).ceil())
            .max(1.0) as usize;
        for j in 1..=n {
            let previous = *path.last().expect("처음 자세가 있다");
            let q = if j == n {
                w[1].0
            } else {
                kin.closest_solution(&line.at(j as f64 / n as f64), &previous, limits)
                    .ok_or_else(|| format!("{}: 손끝 직선을 풀지 못했다", motion.name))?
            };
            let jump = (0..6)
                .map(|k| (q[k] - previous[k]).abs().to_degrees())
                .fold(0.0, f64::max);
            if jump > BRANCH_DEG {
                return Err(format!(
                    "{}: 손끝 직선의 풀이가 {jump:.1}° 뛰었다 (다른 해)",
                    motion.name
                ));
            }
            path.push(q);
        }
    }
    Ok(Solved {
        path,
        design_mm,
        design_deg,
        moved_deg,
    })
}

struct Options {
    model: PathBuf,
    scene: PathBuf,
    motions: PathBuf,
    collision: PathBuf,
    speed_deg_s: f64,
    rate_hz: f64,
    out: Option<PathBuf>,
    /// 재지 않고 옛 셈과 견준다
    compare: bool,
    /// 견줄 때 로봇 자신의 질문을 볼 자세 파일
    poses: Option<PathBuf>,
    /// 길 찾기 바닥값을 잰다 (`--search`, 아래 길 찾기 재기)
    search: bool,
    /// 길 찾기를 잴 씨앗 수 (1 ~ 이 수)
    seeds: u64,
    /// 길 찾기 재기에 더하는 잡기 물음 파일과 장면 파일
    grasp_queries: Option<PathBuf>,
    grasp_scene: Option<PathBuf>,
    /// 길 찾기 재기를 나눠 돌릴 스레드 수
    threads: usize,
    /// 길 찾기 재기의 오가기를 이 이름들(`|`로 나눈 정확한 이름)로 줄인다. `-`면 오가기는 하지 않는다
    only: Option<Vec<String>>,
    /// 찾은 길의 시간을 경유 자세마다 서기와 블렌드로 견준다 (`--blend`)
    blend: bool,
    /// 오가기마다 로봇 모듈과 같은 찾기(`path::plan_best`)의 시간과 고른 길을 잰다 (`--best`)
    best: bool,
}

impl Options {
    fn parse() -> Result<Self, String> {
        let args: Vec<String> = std::env::args().skip(1).collect();
        let (mut model, mut scene, mut motions, mut out) = (None, None, None, None);
        let mut collision = PathBuf::from("data/collision");
        let (mut speed_deg_s, mut rate_hz) = (30.0, 30.0);
        let (mut compare, mut poses) = (false, None);
        let (mut search, mut seeds) = (false, 20u64);
        let (mut grasp_queries, mut grasp_scene) = (None, None);
        let mut threads = 1usize;
        let mut only = None;
        let mut blend = false;
        let mut best = false;
        let mut it = args.iter();
        while let Some(key) = it.next() {
            if key == "--compare" {
                compare = true;
                continue;
            }
            if key == "--blend" {
                blend = true;
                continue;
            }
            if key == "--best" {
                best = true;
                continue;
            }
            if key == "--search" {
                search = true;
                continue;
            }
            let value = it.next().ok_or_else(|| format!("{key}의 값이 없다"))?;
            let number = || -> Result<f64, String> {
                value.parse().map_err(|e| format!("{key} {value}: {e}"))
            };
            match key.as_str() {
                "--model" => model = Some(PathBuf::from(value)),
                "--scene" => scene = Some(PathBuf::from(value)),
                "--motions" => motions = Some(PathBuf::from(value)),
                "--collision" => collision = PathBuf::from(value),
                "--speed-deg-s" => speed_deg_s = number()?,
                "--rate-hz" => rate_hz = number()?,
                "--out" => out = Some(PathBuf::from(value)),
                "--poses" => poses = Some(PathBuf::from(value)),
                "--seeds" => seeds = number()? as u64,
                "--threads" => threads = number()? as usize,
                "--only" => only = Some(value.split('|').map(str::to_owned).collect()),
                "--grasp-queries" => grasp_queries = Some(PathBuf::from(value)),
                "--grasp-scene" => grasp_scene = Some(PathBuf::from(value)),
                _ => return Err(format!("모르는 인자: {key}")),
            }
        }
        Ok(Self {
            model: model.ok_or("--model이 없다")?,
            scene: scene.ok_or("--scene이 없다")?,
            motions: motions.ok_or("--motions가 없다")?,
            collision,
            speed_deg_s,
            rate_hz,
            out,
            compare,
            poses,
            search,
            seeds,
            grasp_queries,
            grasp_scene,
            threads,
            only,
            blend,
            best,
        })
    }
}

/// 시간 분포 [ms].
#[derive(Serialize)]
struct Stats {
    count: usize,
    median_ms: f64,
    p99_ms: f64,
    max_ms: f64,
}

fn stats(values: &mut [f64]) -> Stats {
    values.sort_by(f64::total_cmp);
    let at = |p: f64| {
        if values.is_empty() {
            0.0
        } else {
            values[((values.len() - 1) as f64 * p).round() as usize]
        }
    };
    Stats {
        count: values.len(),
        median_ms: at(0.5),
        p99_ms: at(0.99),
        max_ms: values.last().copied().unwrap_or(0.0),
    }
}

/// 동작 하나의 결과.
#[derive(Serialize)]
struct MotionResult {
    name: String,
    kind: String,
    /// 이동 검사가 지났는지 (물체마다 장면 파일의 여유)
    ok: bool,
    /// 이동 검사가 본 자세 수와 시간 [ms]
    samples: usize,
    move_ms: f64,
    /// 가장 빠듯한 짝 (막혔으면 막은 짝), 그 거리 [mm]와 길의 몫
    what: String,
    distance_mm: f32,
    at: f64,
    /// 자세 하나씩 잰 자세 수와 흐름 목표 수
    poses: usize,
    targets: usize,
    /// 물체 여유를 모두 이 값으로 두면 지난다 [mm]. 없으면 여유 0에서도 막힌다
    passes_margin_mm: Option<f32>,
    /// 그보다 0.1 mm 큰 여유에서 막는 것 (여유 0에서도 막히면 그것)
    blocked_by: Option<String>,
    /// 설계 관절 각 ↔ 로봇 모델로 다시 푼 관절 각 [°]
    moved_deg: f64,
}

#[derive(Serialize)]
struct Output {
    scene: String,
    objects: usize,
    speed_deg_s: f64,
    rate_hz: f64,
    pose: Stats,
    target: Stats,
    pose_by_kind: BTreeMap<String, Stats>,
    /// 설계 플랜지 자세 ↔ 로봇 모델의 기울기 없는 정기구학 (가장 큰 값) [mm], [°]
    design_gap_mm: f64,
    design_gap_deg: f64,
    /// 로봇 모델로 풀지 못한 동작과 까닭
    unsolved: Vec<String>,
    motions: Vec<MotionResult>,
}

fn ms(since: Instant) -> f64 {
    since.elapsed().as_secs_f64() * 1e3
}

/// 길 위에서 팔의 점이 움직이는 거리의 상한([`Model::reach`])으로 잰 거리 `d` [mm]의 자세.
fn at_distance(path: &[[f64; 6]], lengths: &[f64], d: f64) -> [f64; 6] {
    let mut before = 0.0;
    for (segment, &length) in lengths.iter().enumerate() {
        if d <= before + length || segment + 1 == lengths.len() {
            let s = if length > 0.0 {
                ((d - before) / length).clamp(0.0, 1.0)
            } else {
                1.0
            };
            let (a, b) = (&path[segment], &path[segment + 1]);
            return std::array::from_fn(|k| a[k] + (b[k] - a[k]) * s);
        }
        before += length;
    }
    path[0]
}

/// polyline과 같은 걸음으로 길을 끝까지 따라가며 자세마다 [`SceneCheck::clearance`]의 시간을 `times`에 더한다.
/// 본 자세 수를 돌려준다.
fn walk(
    check: &SceneCheck<'_>,
    reach: &[f32; 6],
    path: &[[f64; 6]],
    times: &mut Vec<f64>,
    counts: &mut Vec<[u64; 3]>,
) -> usize {
    let lengths: Vec<f64> = path
        .windows(2)
        .map(|w| {
            (0..6)
                .map(|k| f64::from(reach[k]) * (w[1][k] - w[0][k]).abs())
                .sum()
        })
        .collect();
    let total: f64 = lengths.iter().sum();
    let mut poses = 0;
    let mut d = 0.0f64;
    loop {
        let q = at_distance(path, &lengths, d);
        let t = Instant::now();
        #[cfg(feature = "counters")]
        horibot_collision::counters::take();
        let clearance = check.clearance(&q, WINDOW_MM);
        times.push(ms(t));
        #[cfg(feature = "counters")]
        counts.push(horibot_collision::counters::take());
        #[cfg(not(feature = "counters"))]
        let _ = &counts;
        poses += 1;
        if d >= total {
            return poses;
        }
        d = (d + f64::from(clearance.slack.max(MIN_STEP_MM))).min(total);
    }
}

/// 초당 rate번 보낸 흐름 목표처럼 나눈 길: 이웃한 목표 사이에서 관절 하나가 가장 많이 도는 각이 `step` [rad]
/// 안이다.
fn stream_targets(path: &[[f64; 6]], step: f64) -> Vec<[f64; 6]> {
    let mut out = vec![path[0]];
    for w in path.windows(2) {
        let span = (0..6)
            .map(|k| (w[1][k] - w[0][k]).abs())
            .fold(0.0, f64::max);
        let n = (span / step).ceil().max(1.0) as usize;
        for j in 1..=n {
            let s = j as f64 / n as f64;
            out.push(std::array::from_fn(|k| w[0][k] + (w[1][k] - w[0][k]) * s));
        }
    }
    out
}

fn blocked(report: &PathReport) -> String {
    format!(
        "{} ({:.1} mm, 길의 {:.0}%)",
        report.tightest.what,
        report.tightest.distance,
        report.at * 100.0
    )
}

/// 길이 지나는 가장 큰 물체 여유 [mm] (0.1 mm 단위, [`MAX_MARGIN_MM`]까지)와 그보다 0.1 mm 큰 여유에서 막는 것.
/// 여유 0에서도 막히면 여유는 없고, 막는 것은 여유 0에서 막은 것이다.
fn widest_margin(
    own: &Model,
    grip: &Model,
    scene: &Scene,
    rules: &Rules,
    path: &[[f64; 6]],
) -> (Option<f32>, Option<String>) {
    let run = |tenths: u32| -> Result<(), String> {
        let margin = tenths as f32 / 10.0;
        let rules = Rules {
            touch: rules.touch.clone(),
            margins: scene
                .objects
                .iter()
                .map(|o| (o.name.clone(), margin))
                .collect(),
        };
        let check = SceneCheck {
            own,
            grip,
            scene,
            rules: &rules,
        };
        check
            .polyline(&path[0], &path[1..])
            .map(|_| ())
            .map_err(|report| blocked(&report))
    };
    let top = (MAX_MARGIN_MM * 10.0).round() as u32;
    if let Err(why) = run(0) {
        return (None, Some(why));
    }
    if run(top).is_ok() {
        return (Some(MAX_MARGIN_MM), None);
    }
    // lo는 지나고 hi는 막힌다
    let (mut lo, mut hi) = (0, top);
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if run(mid).is_ok() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (Some(lo as f32 / 10.0), run(hi).err())
}

fn main() -> Result<(), String> {
    let options = Options::parse()?;
    let robot = RobotFile::load(&options.model)?;
    let own = robot.model(&options.collision, Fingers::Swept)?;
    let kin = robot.kinematics()?;
    let nominal = kin.untilted();
    let limits = robot.limits_rad.map(|[lower, upper]| (lower, upper));
    let scene = Scene::load(&options.scene)?;
    let text = fs::read_to_string(&options.motions)
        .map_err(|e| format!("{}: {e}", options.motions.display()))?;
    let file: MotionFile =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", options.motions.display()))?;
    if file.motions.is_empty() {
        return Err(format!("{}: 동작이 없다", options.motions.display()));
    }
    if let Some(m) = file.motions.iter().find(|m| m.poses.is_empty()) {
        return Err(format!("{}: 길에 자세가 없다", m.name));
    }
    if options.compare {
        return compare(&options, &file);
    }
    if options.search {
        return search(&options, &robot, &own, &kin, &limits, &scene, &file);
    }
    // 손가락 폭마다 물체와 견줄 모형 (폭은 몇 가지뿐이다)
    let mut grips: Vec<(f64, Model)> = Vec::new();
    for motion in &file.motions {
        if !grips.iter().any(|(w, _)| *w == motion.fingers_mm) {
            let grip = own.with_fingers(Fingers::At(motion.fingers_mm))?;
            grips.push((motion.fingers_mm, grip));
        }
    }
    let reach = own.reach();
    let step = (options.speed_deg_s / options.rate_hz).to_radians();
    println!(
        "장면 {}: 물체 {}개. 동작 {}개. 로봇 자신·책상·벽의 여유 {} mm, 흐름 목표 초당 {}번 (관절 {}°/s, 한 걸음 {:.2}°)",
        scene.name,
        scene.objects.len(),
        file.motions.len(),
        own.margin(),
        options.rate_hz,
        options.speed_deg_s,
        step.to_degrees()
    );

    // 한 번 데워 둔다 (첫 자세들의 캐시 손실을 빼려고)
    {
        let rules = Rules::default();
        let check = SceneCheck {
            own: &own,
            grip: &grips[0].1,
            scene: &scene,
            rules: &rules,
        };
        for motion in file.motions.iter().take(20) {
            let _ = check.clearance(&motion.poses[0].q_deg.map(f64::to_radians), WINDOW_MM);
        }
    }

    let mut pose_times = Vec::new();
    // 자세마다 (GJK, 부품 자리, 상자 짝): 기능 counters로 빌드했을 때만 찬다
    let mut pose_counts: Vec<[u64; 3]> = Vec::new();
    let mut pose_by_kind: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    let mut target_times = Vec::new();
    let mut results = Vec::with_capacity(file.motions.len());
    let (mut design_gap_mm, mut design_gap_deg) = (0.0f64, 0.0f64);
    let mut unsolved = Vec::new();
    for motion in &file.motions {
        let solved = match solve_path(motion, &kin, &nominal, &limits) {
            Ok(solved) => solved,
            Err(why) => {
                unsolved.push(why);
                continue;
            }
        };
        design_gap_mm = design_gap_mm.max(solved.design_mm);
        design_gap_deg = design_gap_deg.max(solved.design_deg);
        let path = solved.path;
        let grip = &grips
            .iter()
            .find(|(w, _)| *w == motion.fingers_mm)
            .expect("폭마다 만들었다")
            .1;
        let rules = Rules {
            touch: motion
                .touch
                .iter()
                .map(|name| (ArmSide::Fingers, OtherSide::Object(name.clone())))
                .collect(),
            margins: Vec::new(),
        };
        let check = SceneCheck {
            own: &own,
            grip,
            scene: &scene,
            rules: &rules,
        };
        let t = Instant::now();
        let result = check.polyline(&path[0], &path[1..]);
        let move_ms = ms(t);
        let (ok, report) = match result {
            Ok(report) => (true, report),
            Err(report) => (false, *report),
        };
        let mut times = Vec::new();
        let poses = walk(&check, &reach, &path, &mut times, &mut pose_counts);
        pose_times.extend_from_slice(&times);
        pose_by_kind
            .entry(motion.kind.clone())
            .or_default()
            .extend(times);
        let targets = stream_targets(&path, step);
        for pair in targets.windows(2) {
            let t = Instant::now();
            let _ = check.path(&pair[0], &pair[1]);
            target_times.push(ms(t));
        }
        let (passes_margin_mm, blocked_by) = widest_margin(&own, grip, &scene, &rules, &path);
        results.push(MotionResult {
            name: motion.name.clone(),
            kind: motion.kind.clone(),
            ok,
            samples: report.samples,
            move_ms,
            what: report.tightest.what.clone(),
            distance_mm: report.tightest.distance,
            at: report.at,
            poses,
            targets: targets.len(),
            passes_margin_mm,
            blocked_by,
            moved_deg: solved.moved_deg,
        });
    }

    let moved = results.iter().map(|r| r.moved_deg).fold(0.0, f64::max);
    println!(
        "설계 플랜지 자세 ↔ 로봇 모델의 기울기 없는 정기구학: 가장 큰 차이 {design_gap_mm:.4} mm, {design_gap_deg:.4}°. \
         보정 기구학으로 다시 푼 관절 각의 차이: 가장 큰 것 {moved:.2}°. 풀지 못한 동작 {}개",
        unsolved.len()
    );
    for why in &unsolved {
        println!("  {why}");
    }
    let pose = stats(&mut pose_times);
    let target = stats(&mut target_times);
    println!(
        "이동 검사의 자세 하나 [ms] (기준: 중간 5, 최악 50): 중간 {:.3}, 99% {:.3}, 최대 {:.3} ({}자세)",
        pose.median_ms, pose.p99_ms, pose.max_ms, pose.count
    );
    let by_kind: BTreeMap<String, Stats> = pose_by_kind
        .into_iter()
        .map(|(kind, mut times)| (kind, stats(&mut times)))
        .collect();
    for (kind, s) in &by_kind {
        println!(
            "  {kind}: 중간 {:.3}, 99% {:.3}, 최대 {:.3} ({}자세)",
            s.median_ms, s.p99_ms, s.max_ms, s.count
        );
    }
    if !pose_counts.is_empty() {
        for (k, what) in ["GJK", "자리를 셈한 부품", "견준 상자 짝"]
            .iter()
            .enumerate()
        {
            let mut values: Vec<u64> = pose_counts.iter().map(|c| c[k]).collect();
            values.sort_unstable();
            let at = |p: f64| values[((values.len() - 1) as f64 * p).round() as usize];
            let mean = values.iter().sum::<u64>() as f64 / values.len() as f64;
            println!(
                "  자세 하나의 {what}: 평균 {mean:.1}, 중간 {}, 99% {}, 최대 {}",
                at(0.5),
                at(0.99),
                values[values.len() - 1]
            );
        }
    }
    println!(
        "흐름 목표 하나 [ms] (기준: 99%가 10 안): 중간 {:.3}, 99% {:.3}, 최대 {:.3} ({}개)",
        target.median_ms, target.p99_ms, target.max_ms, target.count
    );
    if let Some(longest) = results
        .iter()
        .max_by(|a, b| a.move_ms.total_cmp(&b.move_ms))
    {
        println!(
            "이동 하나 통째: 가장 긴 것 {:.1} ms ({}, {}자세)",
            longest.move_ms, longest.name, longest.samples
        );
    }
    let kinds: Vec<&String> = by_kind.keys().collect();
    for kind in kinds {
        let mine: Vec<&MotionResult> = results.iter().filter(|r| &r.kind == kind).collect();
        let held = mine.iter().filter(|r| !r.ok).count();
        let mut margins: Vec<f32> = mine.iter().filter_map(|r| r.passes_margin_mm).collect();
        margins.sort_by(f32::total_cmp);
        let never = mine.iter().filter(|r| r.passes_margin_mm.is_none()).count();
        let tightest = mine
            .iter()
            .min_by(|a, b| {
                a.passes_margin_mm
                    .unwrap_or(-1.0)
                    .total_cmp(&b.passes_margin_mm.unwrap_or(-1.0))
            })
            .expect("종류마다 동작이 있다");
        println!(
            "{kind} {}개: 장면 여유로 막힘 {held}개. 지나는 물체 여유 가운데 {} mm, 가장 작은 것 {} ({}{}){}",
            mine.len(),
            margins
                .get(margins.len() / 2)
                .map_or("-".to_owned(), |m| format!("{m:.1}")),
            tightest
                .passes_margin_mm
                .map_or("여유 0에서도 막힘".to_owned(), |m| format!(
                    "{m:.1} mm"
                )),
            tightest.name,
            tightest
                .blocked_by
                .as_ref()
                .map_or(String::new(), |b| format!(", 막는 것 {b}")),
            if never > 0 {
                format!(". 여유 0에서도 막힘 {never}개")
            } else {
                String::new()
            }
        );
    }

    if let Some(out) = &options.out {
        let output = Output {
            scene: scene.name.clone(),
            objects: scene.objects.len(),
            speed_deg_s: options.speed_deg_s,
            rate_hz: options.rate_hz,
            pose,
            target,
            pose_by_kind: by_kind,
            design_gap_mm,
            design_gap_deg,
            unsolved,
            motions: results,
        };
        let text = serde_json::to_string_pretty(&output).map_err(|e| e.to_string())?;
        fs::write(out, text + "\n").map_err(|e| format!("{}: {e}", out.display()))?;
        println!("썼다: {}", out.display());
    }
    Ok(())
}

// ===== 옛 셈과 견주기 (--compare, build/optimization-2026-12-07/plan.md의 2.3 C0) =====

/// 견줄 꼴의 짝: (갈래, 번호 둘).
type ContactKey = Option<(u8, usize, usize)>;

fn contact_new(c: Option<horibot_collision::Contact>) -> ContactKey {
    c.map(|c| match c {
        horibot_collision::Contact::Parts(a, b) => (0, a, b),
        horibot_collision::Contact::Plane(a, b) => (1, a, b),
    })
}

fn contact_old(c: Option<old::Contact>) -> ContactKey {
    c.map(|c| match c {
        old::Contact::Parts(a, b) => (0, a, b),
        old::Contact::Plane(a, b) => (1, a, b),
    })
}

type ClearanceKey = (u32, u32, String, String, String, u32);

fn clearance_new(c: &horibot_collision::Clearance) -> ClearanceKey {
    let s = |v: f32| v.to_bits();
    (
        s(c.slack),
        s(c.distance),
        c.what.clone(),
        c.arm.clone(),
        c.other.clone(),
        s(c.margin),
    )
}

fn clearance_old(c: &old::Clearance) -> ClearanceKey {
    let s = |v: f32| v.to_bits();
    (
        s(c.slack),
        s(c.distance),
        c.what.clone(),
        c.arm.clone(),
        c.other.clone(),
        s(c.margin),
    )
}

type ReportKey = (bool, usize, ClearanceKey, u64, [u64; 6]);

fn report_new(r: Result<PathReport, Box<PathReport>>) -> ReportKey {
    let (ok, r) = match r {
        Ok(r) => (true, r),
        Err(r) => (false, *r),
    };
    (
        ok,
        r.samples,
        clearance_new(&r.tightest),
        r.at.to_bits(),
        r.q.map(f64::to_bits),
    )
}

fn report_old(r: Result<old::PathReport, Box<old::PathReport>>) -> ReportKey {
    let (ok, r) = match r {
        Ok(r) => (true, r),
        Err(r) => (false, *r),
    };
    (
        ok,
        r.samples,
        clearance_old(&r.tightest),
        r.at.to_bits(),
        r.q.map(f64::to_bits),
    )
}

/// 견준 수와 다른 수, 두 셈의 시간 [ms].
#[derive(Default)]
struct Tally {
    seen: usize,
    differ: usize,
    new_ms: f64,
    old_ms: f64,
}

impl Tally {
    fn add<T: PartialEq + std::fmt::Debug>(
        &mut self,
        what: &str,
        a: T,
        a_ms: f64,
        b: T,
        b_ms: f64,
    ) {
        self.seen += 1;
        self.new_ms += a_ms;
        self.old_ms += b_ms;
        if a != b {
            self.differ += 1;
            if self.differ <= 5 {
                eprintln!("다름 {what}:\n  새 {a:?}\n  옛 {b:?}");
            }
        }
    }

    fn line(&self, name: &str) -> String {
        format!(
            "{name}: {}개 가운데 다른 것 {}개, 시간 새 {:.1} ms · 옛 {:.1} ms ({:.2}배)",
            self.seen,
            self.differ,
            self.new_ms,
            self.old_ms,
            if self.new_ms > 0.0 {
                self.old_ms / self.new_ms
            } else {
                0.0
            }
        )
    }
}

#[derive(Deserialize)]
struct TaggedPose {
    q_deg: [f64; 6],
}

/// 옛 셈의 로봇 모델: 얼린 뒤에 더한 칸(관절마다 이동 한계)을 빼고, 쉬는 자세의 받침 칸은 옛 꼴([앉는 묶음,
/// 받침])로 돌려 읽는다 (부딪힘 판정과 상관없다).
fn old_robot_file(path: &std::path::Path) -> Result<old::RobotFile, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
    let mut value: serde_json::Value =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(object) = value.as_object_mut() {
        object.remove("motion");
    }
    if let Some(contact) = value["rest_contact"].as_object_mut()
        && let Some(on) = contact.remove("on")
        && let Some(groups) = contact["groups"].as_array_mut()
    {
        if groups.len() != 1 {
            return Err(format!(
                "{}: 옛 셈은 한 묶음이 다른 묶음에 앉는 쉬는 자세만 안다",
                path.display()
            ));
        }
        groups.push(on);
    }
    old::RobotFile::from_value(value).map_err(|e| format!("{}: {e}", path.display()))
}

/// 옛 셈과 견준다: 동작마다 길 검사(polyline), 같은 걸음의 자세 하나씩(clearance), 흐름 목표 사이의 길(path).
/// 자세 파일(`--poses`)이 있으면 자세마다 로봇 자신의 두 질문(nearest, first_within)과 이웃한 자세 사이의 관절
/// 이동(check_move). 하나라도 다르면 오류로 끝난다.
fn compare(options: &Options, file: &MotionFile) -> Result<(), String> {
    let robot = RobotFile::load(&options.model)?;
    let own = robot.model(&options.collision, Fingers::Swept)?;
    let robot_old = old_robot_file(&options.model)?;
    let own_old = robot_old.model(&options.collision, old::Fingers::Swept)?;
    let kin = robot.kinematics()?;
    let nominal = kin.untilted();
    let limits = robot.limits_rad.map(|[lower, upper]| (lower, upper));
    let scene = Scene::load(&options.scene)?;
    let scene_old = old::Scene::load(&options.scene)?;
    let reach = own.reach();
    let step = (options.speed_deg_s / options.rate_hz).to_radians();
    let (mut paths, mut poses, mut targets, mut queries, mut moves) = (
        Tally::default(),
        Tally::default(),
        Tally::default(),
        Tally::default(),
        Tally::default(),
    );
    for motion in &file.motions {
        let Ok(solved) = solve_path(motion, &kin, &nominal, &limits) else {
            continue;
        };
        let path = solved.path;
        let grip = own.with_fingers(Fingers::At(motion.fingers_mm))?;
        let grip_old = own_old.with_fingers(old::Fingers::At(motion.fingers_mm))?;
        let rules = Rules {
            touch: motion
                .touch
                .iter()
                .map(|name| (ArmSide::Fingers, OtherSide::Object(name.clone())))
                .collect(),
            margins: Vec::new(),
        };
        let rules_old = old::Rules {
            touch: motion
                .touch
                .iter()
                .map(|name| (old::ArmSide::Fingers, old::OtherSide::Object(name.clone())))
                .collect(),
            margins: Vec::new(),
        };
        let check = SceneCheck {
            own: &own,
            grip: &grip,
            scene: &scene,
            rules: &rules,
        };
        let check_old = old::SceneCheck {
            own: &own_old,
            grip: &grip_old,
            scene: &scene_old,
            rules: &rules_old,
        };
        let t = Instant::now();
        let a = report_new(check.polyline(&path[0], &path[1..]));
        let a_ms = ms(t);
        let t = Instant::now();
        let b = report_old(check_old.polyline(&path[0], &path[1..]));
        paths.add(&format!("{} polyline", motion.name), a, a_ms, b, ms(t));
        // 같은 걸음의 자세 하나씩 (걸음은 새 셈의 남는 거리로 간다: 다르면 이미 센다)
        let lengths: Vec<f64> = path
            .windows(2)
            .map(|w| {
                (0..6)
                    .map(|k| f64::from(reach[k]) * (w[1][k] - w[0][k]).abs())
                    .sum()
            })
            .collect();
        let total: f64 = lengths.iter().sum();
        let mut d = 0.0f64;
        loop {
            let q = at_distance(&path, &lengths, d);
            let t = Instant::now();
            let c = check.clearance(&q, WINDOW_MM);
            let a_ms = ms(t);
            let t = Instant::now();
            let c_old = check_old.clearance(&q, old::WINDOW_MM);
            let b_ms = ms(t);
            let slack = c.slack;
            poses.add(
                &format!("{} clearance {q:?}", motion.name),
                clearance_new(&c),
                a_ms,
                clearance_old(&c_old),
                b_ms,
            );
            if d >= total {
                break;
            }
            d = (d + f64::from(slack.max(MIN_STEP_MM))).min(total);
        }
        let stream = stream_targets(&path, step);
        for pair in stream.windows(2) {
            let t = Instant::now();
            let a = report_new(check.path(&pair[0], &pair[1]));
            let a_ms = ms(t);
            let t = Instant::now();
            let b = report_old(check_old.path(&pair[0], &pair[1]));
            targets.add(&format!("{} path", motion.name), a, a_ms, b, ms(t));
        }
    }
    println!("{}", paths.line("동작의 길 검사 (polyline)"));
    println!("{}", poses.line("자세 하나 (clearance)"));
    println!("{}", targets.line("흐름 목표 사이 (path)"));
    if let Some(path) = &options.poses {
        let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let list: Vec<TaggedPose> =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let margin = own.margin();
        let mut previous: Option<[f64; 6]> = None;
        for (n, pose) in list.iter().enumerate() {
            let q = pose.q_deg.map(f64::to_radians);
            let t = Instant::now();
            let a = own.nearest(&q, WINDOW_MM);
            let a_ms = ms(t);
            let t = Instant::now();
            let b = own_old.nearest(&q, old::WINDOW_MM);
            queries.add(
                &format!("{n} nearest"),
                (a.distance.to_bits(), contact_new(a.contact)),
                a_ms,
                (b.distance.to_bits(), contact_old(b.contact)),
                ms(t),
            );
            let t = Instant::now();
            let a = own.first_within(&q, margin);
            let a_ms = ms(t);
            let t = Instant::now();
            let b = own_old.first_within(&q, margin);
            queries.add(
                &format!("{n} first_within"),
                a.map(|x| (x.distance.to_bits(), contact_new(x.contact))),
                a_ms,
                b.map(|x| (x.distance.to_bits(), contact_old(x.contact))),
                ms(t),
            );
            if let Some(from) = previous {
                let t = Instant::now();
                let a = match own.check_move(&from, &q) {
                    Ok(r) => (
                        true,
                        r.samples,
                        r.nearest.distance.to_bits(),
                        contact_new(r.nearest.contact),
                        0,
                        [0; 6],
                    ),
                    Err(b) => (
                        false,
                        0,
                        b.nearest.distance.to_bits(),
                        contact_new(b.nearest.contact),
                        b.fraction.to_bits(),
                        b.q.map(f64::to_bits),
                    ),
                };
                let a_ms = ms(t);
                let t = Instant::now();
                let b = match own_old.check_move(&from, &q) {
                    Ok(r) => (
                        true,
                        r.samples,
                        r.nearest.distance.to_bits(),
                        contact_old(r.nearest.contact),
                        0,
                        [0; 6],
                    ),
                    Err(b) => (
                        false,
                        0,
                        b.nearest.distance.to_bits(),
                        contact_old(b.nearest.contact),
                        b.fraction.to_bits(),
                        b.q.map(f64::to_bits),
                    ),
                };
                moves.add(&format!("{n} check_move"), a, a_ms, b, ms(t));
            }
            previous = Some(q);
        }
        println!(
            "{}",
            queries.line("자세 파일의 로봇 자신 질문 (nearest, first_within)")
        );
        println!(
            "{}",
            moves.line("자세 파일의 이웃한 자세 사이 관절 이동 (check_move)")
        );
    }
    let differ = paths.differ + poses.differ + targets.differ + queries.differ + moves.differ;
    if differ > 0 {
        return Err(format!("옛 셈과 다른 답 {differ}개"));
    }
    println!("옛 셈과 모두 같다");
    Ok(())
}

// ===== 길 찾기 바닥값 (--search) =====

/// 잡기 물음 파일 (로봇 모듈 `path`의 물음 가운데 from·to가 관절 각 [°]인 것).
#[derive(Deserialize)]
struct GraspQueryFile {
    queries: Vec<GraspQuery>,
}

#[derive(Deserialize)]
struct GraspQuery {
    name: String,
    from: [f64; 6],
    to: [f64; 6],
}

/// `path.rs`의 `Rng`와 같은 수열 (SplitMix64).
struct SplitMix(u64);

impl SplitMix {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        (self.unit() * n as f64) as usize % n.max(1)
    }
}

struct SearchTree {
    nodes: Vec<[f64; 6]>,
    parent: Vec<usize>,
}

impl SearchTree {
    fn new(root: [f64; 6]) -> Self {
        Self {
            nodes: vec![root],
            parent: vec![0],
        }
    }

    fn chain(&self, mut index: usize) -> Vec<[f64; 6]> {
        let mut out = vec![self.nodes[index]];
        while index != 0 {
            index = self.parent[index];
            out.push(self.nodes[index]);
        }
        out
    }
}

enum Grow {
    Reached(usize),
    Advanced(usize),
    Trapped,
}

/// `path.rs`의 `Planner`를 베낀 것 (`plan`, `connect`, `extend`, `shortcut`). 단계마다 시간과 센 수를 낸다. 알고리즘은
/// 바꾸지 않았고, 같은 씨앗이면 `Planner::plan`과 같은 길을 낸다 (물음마다 견준다).
struct Replica<'a> {
    check: SceneCheck<'a>,
    strict: Model,
    limits: [[f64; 2]; 6],
    weights: [f64; 6],
    rng: SplitMix,
    /// 곧은 토막 검사(`free`) 횟수
    free_calls: u64,
}

/// 찾은 길: 경유 자세, 만든 자세 수, 곧은 길인지, 가장 빠듯한 여유와 거리.
type Found = (Vec<[f64; 6]>, usize, bool, f32, f32);

/// 베낀 길 찾기의 결과.
struct Replayed {
    found: Result<Found, String>,
    /// 지름길 전의 길 (찾지 못했거나 곧은 길이면 없다)
    raw: Option<Vec<[f64; 6]>>,
    /// 앞 검사(곧은 길 포함), 찾기, 지름길, 끝 다시 보기 [ms]
    ms: [f64; 4],
    /// 찾기와 지름길이 부른 곧은 토막 검사 수
    free_search: u64,
    free_shortcut: u64,
    /// 단계마다 (GJK, 부품 자리, 상자 짝): 기능 counters로 빌드했을 때만 찬다 [앞 검사, 찾기, 지름길, 끝]
    counts: [[u64; 3]; 4],
}

fn take_counts() -> [u64; 3] {
    #[cfg(feature = "counters")]
    return horibot_collision::counters::take();
    #[cfg(not(feature = "counters"))]
    [0; 3]
}

/// 단계 하나가 끝났다: 걸린 시간과 센 수를 적고 시계를 다시 맞춘다.
struct Stages {
    since: Instant,
    ms: [f64; 4],
    counts: [[u64; 3]; 4],
}

impl Stages {
    fn new() -> Self {
        take_counts();
        Self {
            since: Instant::now(),
            ms: [0.0; 4],
            counts: [[0; 3]; 4],
        }
    }

    fn done(&mut self, phase: usize) {
        self.ms[phase] += ms(self.since);
        let counts = take_counts();
        for (total, add) in self.counts[phase].iter_mut().zip(counts) {
            *total += add;
        }
        self.since = Instant::now();
    }

    fn fail(mut self, phase: usize, why: &str) -> Replayed {
        self.done(phase);
        Replayed {
            found: Err(why.to_owned()),
            raw: None,
            ms: self.ms,
            free_search: 0,
            free_shortcut: 0,
            counts: self.counts,
        }
    }
}

impl<'a> Replica<'a> {
    fn new(check: SceneCheck<'a>, limits: [[f64; 2]; 6], seed: u64) -> Self {
        let reach = check.own.reach();
        Self {
            strict: check.own.without_rest_contact(),
            check,
            limits,
            weights: reach.map(f64::from),
            rng: SplitMix(seed),
            free_calls: 0,
        }
    }

    fn strict(&self) -> SceneCheck<'_> {
        SceneCheck {
            own: &self.strict,
            ..self.check
        }
    }

    fn distance(&self, a: &[f64; 6], b: &[f64; 6]) -> f64 {
        (0..6).map(|k| self.weights[k] * (a[k] - b[k]).abs()).sum()
    }

    fn free(&mut self, a: &[f64; 6], b: &[f64; 6]) -> bool {
        self.free_calls += 1;
        self.strict().passes(a, b)
    }

    fn within_limits(&self, q: &[f64; 6]) -> bool {
        q.iter()
            .zip(&self.limits)
            .all(|(v, [lo, hi])| *v >= *lo - 1e-9 && *v <= *hi + 1e-9)
    }

    fn sample(&mut self) -> [f64; 6] {
        let limits = self.limits;
        std::array::from_fn(|k| limits[k][0] + (limits[k][1] - limits[k][0]) * self.rng.unit())
    }

    fn plan(&mut self, from: [f64; 6], to: [f64; 6]) -> Replayed {
        let mut stages = Stages::new();
        for q in [&from, &to] {
            if !self.within_limits(q) {
                return stages.fail(0, "한계 밖");
            }
        }
        if self.check.polyline(&from, &[]).is_err() {
            return stages.fail(0, "시작이 막혔다");
        }
        if self.check.clearance(&to, WINDOW_MM).slack < 0.0 {
            return stages.fail(0, "끝이 막혔다");
        }
        let model = self.check.own;
        let above = model.rest_path().map(|(_, above)| above);
        let via_above = |q: [f64; 6]| match above {
            Some(above) if model.on_rest_path(&q) => above,
            _ => q,
        };
        let (start, end) = (via_above(from), via_above(to));
        let mut raw = None;
        let (mut free_search, mut free_shortcut) = (0, 0);
        let (middle, nodes) = if start == end {
            (vec![start], 0)
        } else if self.strict().path(&start, &end).is_ok() {
            (vec![start, end], 0)
        } else {
            let strict = self.strict();
            if strict.polyline(&start, &[]).is_err() {
                return stages.fail(0, "시작 쪽이 막혔다");
            }
            if strict.clearance(&end, WINDOW_MM).slack < 0.0 {
                return stages.fail(0, "끝 쪽이 막혔다");
            }
            stages.done(0);
            let before = self.free_calls;
            let connected = self.connect(start, end);
            free_search = self.free_calls - before;
            stages.done(1);
            match connected {
                Ok((path, nodes)) => {
                    raw = Some(path.clone());
                    let before = self.free_calls;
                    let short = self.shortcut(path);
                    free_shortcut = self.free_calls - before;
                    stages.done(2);
                    (short, nodes)
                }
                Err(why) => {
                    return Replayed {
                        found: Err(why),
                        raw: None,
                        ms: stages.ms,
                        free_search,
                        free_shortcut: 0,
                        counts: stages.counts,
                    };
                }
            }
        };
        if raw.is_none() {
            stages.done(0);
        }
        let mut waypoints = Vec::with_capacity(middle.len() + 2);
        if start != from {
            waypoints.push(from);
        }
        waypoints.extend(middle);
        if end != to {
            waypoints.push(to);
        }
        let (first, rest) = waypoints.split_first().expect("자세가 있다");
        let report = self.check.polyline(first, rest);
        let Ok(report) = report else {
            return stages.fail(3, "다시 보니 막혔다");
        };
        stages.done(3);
        let direct = waypoints.len() <= 2 && nodes == 0;
        Replayed {
            found: Ok((
                waypoints,
                nodes,
                direct,
                report.tightest.slack,
                report.tightest.distance,
            )),
            raw,
            ms: stages.ms,
            free_search,
            free_shortcut,
            counts: stages.counts,
        }
    }

    fn connect(&mut self, from: [f64; 6], to: [f64; 6]) -> Result<(Vec<[f64; 6]>, usize), String> {
        let mut trees = [SearchTree::new(from), SearchTree::new(to)];
        let mut swapped = false;
        while trees[0].nodes.len() + trees[1].nodes.len() < horibot_robot_module::path::MAX_NODES {
            let target = if self.rng.unit() < 0.05 {
                trees[1].nodes[0]
            } else {
                self.sample()
            };
            if let Grow::Reached(a) | Grow::Advanced(a) = self.extend(&mut trees[0], &target) {
                let reached = trees[0].nodes[a];
                let mut result = self.extend(&mut trees[1], &reached);
                while let Grow::Advanced(_) = result {
                    result = self.extend(&mut trees[1], &reached);
                }
                if let Grow::Reached(b) = result {
                    let mut first = trees[0].chain(a);
                    first.reverse();
                    let second = trees[1].chain(b);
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
        Err("자세를 다 만들어도 못 찾았다".to_owned())
    }

    fn extend(&mut self, tree: &mut SearchTree, target: &[f64; 6]) -> Grow {
        let step_mm = horibot_robot_module::path::STEP_MM;
        let (near, distance) = tree
            .nodes
            .iter()
            .enumerate()
            .map(|(i, q)| (i, self.distance(q, target)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .expect("나무에는 뿌리가 있다");
        let start = tree.nodes[near];
        let (next, reached) = if distance <= step_mm {
            (*target, true)
        } else {
            let u = step_mm / distance;
            (
                std::array::from_fn(|k| start[k] + (target[k] - start[k]) * u),
                false,
            )
        };
        if !self.within_limits(&next) || !self.free(&start, &next) {
            return Grow::Trapped;
        }
        tree.nodes.push(next);
        tree.parent.push(near);
        let index = tree.nodes.len() - 1;
        if reached {
            Grow::Reached(index)
        } else {
            Grow::Advanced(index)
        }
    }

    /// `path.rs`의 `shorten`과 같다: 막힌 것으로 본 짝은 다시 검사하지 않는다.
    fn shortcut(&mut self, mut path: Vec<[f64; 6]>) -> Vec<[f64; 6]> {
        let mut blocked: Vec<([f64; 6], [f64; 6])> = Vec::new();
        for _ in 0..horibot_robot_module::path::SHORTCUT_TRIES {
            if path.len() <= 2 {
                break;
            }
            let i = self.rng.below(path.len() - 2);
            let j = i + 2 + self.rng.below(path.len() - i - 2);
            let pair = (path[i], path[j]);
            if blocked.contains(&pair) {
                continue;
            }
            if self.free(&path[i], &path[j]) {
                path.drain(i + 1..j);
            } else {
                blocked.push(pair);
            }
        }
        let mut out = vec![path[0]];
        let mut i = 0;
        while i < path.len() - 1 {
            let mut j = path.len() - 1;
            while j > i + 1
                && (blocked.contains(&(path[i], path[j])) || !self.free(&path[i], &path[j]))
            {
                j -= 1;
            }
            out.push(path[j]);
            i = j;
        }
        out
    }
}

/// 물음 하나·씨앗 하나의 값 (원본).
#[derive(Serialize)]
struct SearchRow {
    group: String,
    name: String,
    seed: u64,
    found: bool,
    /// 못 찾은 까닭 (찾았으면 없다)
    error: Option<String>,
    direct: bool,
    /// `Planner::plan` 한 번의 시간 [ms] (씨앗 1 ~ VERIFY_SEEDS) 또는 베낀 것의 단계 시간 합
    plan_ms: f64,
    /// 베낀 길 찾기의 단계 시간 [ms]: 앞 검사(곧은 길 포함), 찾기, 지름길, 끝 다시 보기
    pre_ms: f64,
    search_ms: f64,
    shortcut_ms: f64,
    post_ms: f64,
    /// 베낀 것이 `Planner::plan`과 같은 길과 만든 자세 수를 냈다 (씨앗 1 ~ VERIFY_SEEDS만 견준다)
    replica_same: Option<bool>,
    /// 두 나무에 만든 자세 수 (곧은 길이면 0)
    nodes: usize,
    /// 지름길 전의 경유 자세 수와 길의 길이 [mm]
    raw_points: usize,
    raw_length_mm: f64,
    /// 찾기·지름길이 부른 곧은 토막 검사 수
    free_search: u64,
    free_shortcut: u64,
    /// 경유 자세 수 (시작·끝 포함)
    waypoints: usize,
    /// 길의 길이 (`Planner::distance`의 합) [mm]와 시작에서 끝까지 곧게 잰 값
    length_mm: f64,
    straight_mm: f64,
    /// 관절마다 돈 각의 합 [°]와 시작에서 끝까지 곧게 잰 관절마다의 각 [°]
    joint_deg: [f64; 6],
    straight_joint_deg: [f64; 6],
    /// 길에서 가장 빠듯한 여유 (남는 거리) [mm]와 그 거리
    slack_mm: Option<f32>,
    distance_mm: Option<f32>,
    /// 단계마다 (GJK, 부품 자리, 상자 짝) [앞 검사, 찾기, 지름길, 끝]: 기능 counters로 빌드했을 때만 의미가 있다
    counts: [[u64; 3]; 4],
    /// `--blend`: 찾은 길을 경유 자세마다 서며 가는 시간 [s]
    stop_s: Option<f64>,
    /// `--blend`: 이동 검사를 지난 블렌드 [mm] (20 → 5 → 0의 차례, 0이면 경유 자세마다 선다), 그 시간 [s], 그 계획 시간
    /// [ms]
    blend_mm: Option<f64>,
    blend_s: Option<f64>,
    blend_plan_ms: Option<f64>,
    /// 길의 비용 [s] (`path::PathCost`: 관절마다의 한계로 잰 시간, 로봇 모델 파일의 이동 한계). 찾았을 때만
    cost_s: Option<f64>,
}

/// 블렌드 재기 (`--blend`, 0033): 컨트롤러의 셈으로 찾은 길을 계획한다.
struct BlendTiming {
    motion: horibot_controller::plan::MotionLimits,
    reach: [f64; 6],
}

/// 컨트롤러의 박자 [s] (100 Hz)
const CONTROLLER_PERIOD: f64 = 0.01;

impl BlendTiming {
    /// (경유 자세마다 서는 시간, 지난 블렌드, 그 시간, 그 계획 시간). 경유 자세가 시작·끝뿐이면 블렌드할 모서리가 없다.
    fn measure(&self, waypoints: &[[f64; 6]], moving: SceneCheck<'_>) -> (f64, f64, f64, f64) {
        use horibot_controller::plan::{move_blended, move_joints};
        let duration = |points: &[(f64, Vec<f64>)]| points.last().map_or(0.0, |(t, _)| *t);
        let stop: f64 = waypoints
            .windows(2)
            .map(|pair| {
                let leg = move_joints(&pair[0], &pair[1], &self.motion, CONTROLLER_PERIOD)
                    .expect("관절 이동");
                duration(&leg.points)
            })
            .sum();
        if waypoints.len() < 3 {
            return (stop, 0.0, stop, 0.0);
        }
        for blend in [20.0, 5.0] {
            let t = Instant::now();
            let blended = move_blended(
                &waypoints[0],
                &waypoints[1..],
                blend,
                &self.reach,
                &self.motion,
                CONTROLLER_PERIOD,
            )
            .expect("블렌드");
            let plan_ms = ms(t);
            let corners = &blended.corners;
            if moving.polyline(&corners[0], &corners[1..]).is_ok() {
                return (stop, blend, duration(&blended.trajectory.points), plan_ms);
            }
        }
        (stop, 0.0, stop, 0.0)
    }
}

/// 오가기 하나의 로봇 모듈과 같은 찾기 (`--best`).
#[derive(Serialize)]
struct BestRow {
    name: String,
    /// `path::plan_best` 한 번의 시간 [ms] (씨앗을 스레드로 나눠 돈다)
    best_ms: f64,
    found: bool,
    error: Option<String>,
    /// 고른 길의 경유 자세 수 (시작과 끝 포함)
    waypoints: usize,
    cost_s: Option<f64>,
    /// `--blend`: 경유 자세마다 서는 이동과 블렌드한 이동의 시간 [s]
    stop_s: Option<f64>,
    blend_s: Option<f64>,
    waypoints_deg: Vec<[f64; 6]>,
}

#[derive(Serialize)]
struct SearchOutput {
    scene: String,
    objects: usize,
    margin_mm: f32,
    planning_margin_mm: f32,
    counters: bool,
    seeds: u64,
    /// 오가기 가운데 장면 여유로 곧은 길이 막힌 수
    blocked_trips: usize,
    rows: Vec<SearchRow>,
    /// `--best`: 오가기마다 로봇 모듈과 같은 찾기
    best: Vec<BestRow>,
    /// IK 한 번(해 모두, 보정 기구학)의 시간 [µs]와 낸 해의 수
    ik_us: Vec<f64>,
    ik_solutions: Vec<usize>,
}

/// `Planner::plan`을 돌려 베낀 것과 견주는 씨앗 수 (찾는 데 씨앗마다 수 초가 걸려 모든 씨앗을 두 번 돌리지 않는다)
const VERIFY_SEEDS: u64 = 3;

struct SearchCase {
    group: &'static str,
    name: String,
    from: [f64; 6],
    to: [f64; 6],
}

fn run_search(
    out: &mut Vec<SearchRow>,
    case: &SearchCase,
    check: SceneCheck<'_>,
    limits: [[f64; 2]; 6],
    seeds: u64,
    cost: &horibot_robot_module::path::PathCost,
    timing: Option<(&BlendTiming, SceneCheck<'_>)>,
) {
    use horibot_robot_module::path::Planner;
    let begun = Instant::now();
    let before = out.len();
    for seed in 1..=seeds {
        let replayed = Replica::new(check, limits, seed).plan(case.from, case.to);
        // 베낀 것의 단계 시간 합: `Planner::plan`을 따로 돌리지 않은 씨앗의 한 번 시간
        let replica_ms: f64 = replayed.ms.iter().sum();
        // Planner::plan은 씨앗 1 ~ VERIFY_SEEDS에서만 돌려 베낀 것과 견주고 시간을 잰다 (찾는 데 수 초가 걸려서)
        let verified = seed <= VERIFY_SEEDS;
        let (real, plan_ms, replica_same) = if verified {
            let mut planner = Planner::new(check, limits, seed);
            let t = Instant::now();
            let real = planner.plan(case.from, case.to);
            let plan_ms = ms(t);
            let same = match (&real, &replayed.found) {
                (Ok(plan), Ok((waypoints, nodes, direct, _, _))) => {
                    plan.waypoints == *waypoints && plan.nodes == *nodes && plan.direct == *direct
                }
                (Err(_), Err(_)) => true,
                _ => false,
            };
            (Some(real), plan_ms, Some(same))
        } else {
            (None, replica_ms, None)
        };
        // 낸 값은 베낀 것에서 읽는다 (견준 씨앗은 같다고 확인한다)
        let detail = match (&real, &replayed.found) {
            (Some(Err(no)), _) => Some(no.detail.clone()),
            (_, Err(why)) => Some(why.clone()),
            _ => None,
        };
        let weights = check.own.reach().map(f64::from);
        let dist = |a: &[f64; 6], b: &[f64; 6]| -> f64 {
            (0..6).map(|k| weights[k] * (a[k] - b[k]).abs()).sum()
        };
        let length =
            |path: &[[f64; 6]]| -> f64 { path.windows(2).map(|w| dist(&w[0], &w[1])).sum() };
        let (waypoints, slack, distance, found, direct, nodes) = match &replayed.found {
            Ok((waypoints, nodes, direct, slack, distance)) => (
                waypoints.clone(),
                Some(*slack),
                Some(*distance),
                true,
                *direct,
                *nodes,
            ),
            Err(_) => (Vec::new(), None, None, false, false, 0),
        };
        eprintln!(
            "    {} 씨앗 {seed}: {plan_ms:.1} ms, {}",
            case.name,
            match &detail {
                None => format!("찾음 (자세 {nodes}개)"),
                Some(why) => format!("못 찾음: {why}"),
            }
        );
        let mut joint_deg = [0.0f64; 6];
        for w in waypoints.windows(2) {
            for k in 0..6 {
                joint_deg[k] += (w[1][k] - w[0][k]).abs().to_degrees();
            }
        }
        let blended = match timing {
            Some((timing, moving)) if found => Some(timing.measure(&waypoints, moving)),
            _ => None,
        };
        let cost_s = found.then(|| cost.of(&waypoints));
        out.push(SearchRow {
            group: case.group.to_owned(),
            name: case.name.clone(),
            seed,
            found,
            error: detail,
            direct,
            plan_ms,
            pre_ms: replayed.ms[0],
            search_ms: replayed.ms[1],
            shortcut_ms: replayed.ms[2],
            post_ms: replayed.ms[3],
            replica_same,
            nodes,
            raw_points: replayed.raw.as_ref().map_or(0, Vec::len),
            raw_length_mm: replayed.raw.as_ref().map_or(0.0, |p| length(p)),
            free_search: replayed.free_search,
            free_shortcut: replayed.free_shortcut,
            waypoints: waypoints.len(),
            length_mm: length(&waypoints),
            straight_mm: dist(&case.from, &case.to),
            joint_deg,
            straight_joint_deg: std::array::from_fn(|k| {
                (case.to[k] - case.from[k]).abs().to_degrees()
            }),
            slack_mm: slack,
            distance_mm: distance,
            counts: replayed.counts,
            stop_s: blended.map(|b| b.0),
            blend_mm: blended.map(|b| b.1),
            blend_s: blended.map(|b| b.2),
            blend_plan_ms: blended.map(|b| b.3),
            cost_s,
        });
    }
    let mine = &out[before..];
    eprintln!(
        "  {} / {}: {:.1} s, 못 찾음 {}",
        case.group,
        case.name,
        begun.elapsed().as_secs_f64(),
        mine.iter().filter(|r| !r.found).count()
    );
}

fn touch_rules(motion: &Motion) -> Rules {
    Rules {
        touch: motion
            .touch
            .iter()
            .map(|name| (ArmSide::Fingers, OtherSide::Object(name.clone())))
            .collect(),
        margins: Vec::new(),
    }
}

fn search(
    options: &Options,
    robot: &RobotFile,
    own: &Model,
    kin: &Kinematics,
    limits: &[(f64, f64); 6],
    scene: &Scene,
    file: &MotionFile,
) -> Result<(), String> {
    use horibot_robot_module::path::EXTRA_MARGIN_MM;
    let nominal = kin.untilted();
    let planning = own.with_margin(own.margin() + EXTRA_MARGIN_MM);
    let mut grips: Vec<(f64, Model)> = Vec::new();
    // (물음, 그 동작)
    let mut cases: Vec<(SearchCase, &Motion)> = Vec::new();
    for motion in file.motions.iter().filter(|m| {
        m.kind == "오가기"
            && options
                .only
                .as_ref()
                .is_none_or(|names| names.contains(&m.name))
    }) {
        let Ok(solved) = solve_path(motion, kin, &nominal, limits) else {
            continue;
        };
        let path = solved.path;
        if !grips.iter().any(|(w, _)| *w == motion.fingers_mm) {
            grips.push((
                motion.fingers_mm,
                own.with_fingers(Fingers::At(motion.fingers_mm))?,
            ));
        }
        let grip = &grips
            .iter()
            .find(|(w, _)| *w == motion.fingers_mm)
            .expect("폭마다 만들었다")
            .1;
        let rules = touch_rules(motion);
        // 곧은 길이 장면 여유로 막혔는지는 계획 여유 없이 (scene_bench의 판정과 같다)
        let check = SceneCheck {
            own,
            grip,
            scene,
            rules: &rules,
        };
        if check.polyline(&path[0], &path[1..]).is_ok() {
            continue;
        }
        cases.push((
            SearchCase {
                group: "오가기",
                name: motion.name.clone(),
                from: path[0],
                to: *path.last().expect("자세가 있다"),
            },
            motion,
        ));
    }
    let blocked_trips = cases.len();
    println!("곧은 길이 막힌 오가기 {blocked_trips}개");
    let timing = if options.blend {
        let data = std::path::Path::new("data");
        let (settings, _) = horibot_controller::settings::Settings::load_installed(
            &data.join("robot.toml"),
            &data.join("installation.toml"),
        )?;
        Some(BlendTiming {
            motion: horibot_controller::plan::MotionLimits::arm(&settings, false)?,
            reach: own.reach().map(f64::from),
        })
    } else {
        None
    };
    let limits_rad = robot.limits_rad;
    let cost = horibot_robot_module::path::PathCost::of_motion(&robot.motion);
    let mut rows = Vec::new();
    // 물음(여러 씨앗)마다 한 일이라 스레드로 나눈다. 시간은 나눈 만큼 같이 도는 일에 흔들린다
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done: std::sync::Mutex<Vec<(usize, Vec<SearchRow>)>> = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..options.threads.max(1) {
            scope.spawn(|| {
                loop {
                    let index = next.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    let Some((case, motion)) = cases.get(index) else {
                        break;
                    };
                    let grip = &grips
                        .iter()
                        .find(|(w, _)| *w == motion.fingers_mm)
                        .expect("폭마다 만들었다")
                        .1;
                    let rules = touch_rules(motion);
                    let check = SceneCheck {
                        own: &planning,
                        grip,
                        scene,
                        rules: &rules,
                    };
                    let moving = SceneCheck {
                        own,
                        grip,
                        scene,
                        rules: &rules,
                    };
                    let mut mine = Vec::new();
                    let timed = timing.as_ref().map(|timing| (timing, moving));
                    run_search(
                        &mut mine,
                        case,
                        check,
                        limits_rad,
                        options.seeds,
                        &cost,
                        timed,
                    );
                    done.lock().expect("잠금").push((index, mine));
                }
            });
        }
    });
    let mut done = done.into_inner().expect("잠금");
    done.sort_by_key(|(index, _)| *index);
    for (_, mine) in done {
        rows.extend(mine);
    }
    // 로봇 모듈과 같은 찾기: 물음 하나가 씨앗 수만큼의 스레드를 쓰므로 물음은 하나씩 차례로
    let mut best = Vec::new();
    if options.best {
        for (case, motion) in &cases {
            let grip = &grips
                .iter()
                .find(|(w, _)| *w == motion.fingers_mm)
                .expect("폭마다 만들었다")
                .1;
            let rules = touch_rules(motion);
            let check = SceneCheck {
                own: &planning,
                grip,
                scene,
                rules: &rules,
            };
            let t = Instant::now();
            let found = horibot_robot_module::path::plan_best(
                check, limits_rad, None, &cost, case.from, case.to,
            );
            let best_ms = ms(t);
            let moving = SceneCheck {
                own,
                grip,
                scene,
                rules: &rules,
            };
            let row = match &found {
                Ok(plan) => {
                    let blended = timing
                        .as_ref()
                        .map(|timing| timing.measure(&plan.waypoints, moving));
                    BestRow {
                        name: case.name.clone(),
                        best_ms,
                        found: true,
                        error: None,
                        waypoints: plan.waypoints.len(),
                        cost_s: Some(cost.of(&plan.waypoints)),
                        stop_s: blended.map(|b| b.0),
                        blend_s: blended.map(|b| b.2),
                        waypoints_deg: plan
                            .waypoints
                            .iter()
                            .map(|q| q.map(f64::to_degrees))
                            .collect(),
                    }
                }
                Err(no) => BestRow {
                    name: case.name.clone(),
                    best_ms,
                    found: false,
                    error: Some(no.detail.clone()),
                    waypoints: 0,
                    cost_s: None,
                    stop_s: None,
                    blend_s: None,
                    waypoints_deg: Vec::new(),
                },
            };
            eprintln!(
                "  가장 싼 길 {}: {best_ms:.0} ms, {}",
                row.name,
                match &row.cost_s {
                    Some(c) => format!("비용 {c:.2} s"),
                    None => "못 찾음".to_owned(),
                }
            );
            best.push(row);
        }
    }
    if let (Some(queries), Some(grasp_scene)) = (&options.grasp_queries, &options.grasp_scene) {
        let text =
            fs::read_to_string(queries).map_err(|e| format!("{}: {e}", queries.display()))?;
        let queries: GraspQueryFile =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", file_name(&text)))?;
        let scene = Scene::load(grasp_scene)?;
        // 로봇 모듈 path 명령처럼: 손가락 0 mm 한 모형에 계획 여유를 더해 own과 grip 모두로 본다
        let model = robot
            .model(&options.collision, Fingers::At(0.0))?
            .with_margin(own.margin() + EXTRA_MARGIN_MM);
        let rules = Rules::default();
        let check = SceneCheck {
            own: &model,
            grip: &model,
            scene: &scene,
            rules: &rules,
        };
        for query in &queries.queries {
            let case = SearchCase {
                group: "잡기",
                name: query.name.clone(),
                from: query.from.map(f64::to_radians),
                to: query.to.map(f64::to_radians),
            };
            run_search(
                &mut rows,
                &case,
                check,
                limits_rad,
                options.seeds,
                &cost,
                None,
            );
        }
    }
    // IK 한 번 (해 모두, 보정 기구학): 동작의 플랜지 자세마다 다섯 번
    let targets: Vec<Pose> = file
        .motions
        .iter()
        .flat_map(|m| m.poses.iter())
        .filter_map(|p| p.flange_m.as_ref().map(pose_of))
        .collect();
    for target in targets.iter().take(50) {
        let _ = kin.inverse(target);
    }
    let (mut ik_us, mut ik_solutions) = (Vec::new(), Vec::new());
    for target in &targets {
        for _ in 0..5 {
            let t = Instant::now();
            let solutions = kin.inverse(target);
            ik_us.push(t.elapsed().as_secs_f64() * 1e6);
            ik_solutions.push(solutions.len());
        }
    }
    let mismatched = rows
        .iter()
        .filter(|r| r.replica_same == Some(false))
        .count();
    let found = rows.iter().filter(|r| r.found).count();
    println!(
        "길 찾기 {}번 (찾음 {found}, 못 찾음 {}), 베낀 것과 다른 것 {mismatched}개, IK {}번",
        rows.len(),
        rows.len() - found,
        ik_us.len()
    );
    if let Some(out) = &options.out {
        let output = SearchOutput {
            scene: scene.name.clone(),
            objects: scene.objects.len(),
            margin_mm: own.margin(),
            planning_margin_mm: planning.margin(),
            counters: cfg!(feature = "counters"),
            seeds: options.seeds,
            blocked_trips,
            rows,
            best,
            ik_us,
            ik_solutions,
        };
        let text = serde_json::to_string_pretty(&output).map_err(|e| e.to_string())?;
        fs::write(out, text + "\n").map_err(|e| format!("{}: {e}", out.display()))?;
        println!("썼다: {}", out.display());
    }
    if mismatched > 0 {
        return Err(format!(
            "베낀 길 찾기가 Planner::plan과 다른 길을 낸 것 {mismatched}개"
        ));
    }
    Ok(())
}

fn file_name(text: &str) -> String {
    format!("잡기 물음 파일 ({}자)", text.len())
}
