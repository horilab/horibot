//! 로봇 모듈 명령 (docs/decisions/0046-software-foundation.md). 지금은 PC에서 순서 파일의 길을 찾고 검사하는 일만
//! 한다:
//!
//! ```text
//! horibot-robot-module path  --model <로봇 모델 파일> --queries <물음 파일> [--scene <장면 파일>]
//!                            [--collision data/collision] [--fingers swept|<열림 폭 mm>] [--seed 1]
//!                            [--extra-margin 2] [--out <답 파일>]
//! horibot-robot-module check (같은 인자, 길을 찾지 않고 곧은 길만 본다)
//! ```
//!
//! - 로봇 모델 파일은 컨트롤러가 로봇 설정과 설치 설정에서 쓴다 (`horibot-controller model --out <파일>`).
//! - 장면 파일은 설계 코드가 쓴다 (책상 위의 물체, `horibot_collision::Scene`).
//! - 물음 파일: `{"queries": [{"name": …, "from": "rest" 또는 [J1 … J6 (°)], "to": …, "ignore": [물체 이름…],
//!   "precise": true}]}`. 이름 붙은 자세를 부를 수 있다. ignore는 그 물음에서 닿아도 되는 물체다 (없어도 된다).
//! - 정밀하게 서는 자세 (`precise`, 운용 규칙, 2026-12-04 넷째 판): 길은 늘 같은 마지막 움직임으로 끝난다. J1 ~ J5를
//!   모두 [`APPROACH_DEG`] 아래인 자리까지 길을 찾고, 거기서 곧게 다가간다 (그 곧은 길도 검사한다). 같은 자리로 돌아올
//!   때의 흩어짐이 보드에서 0.88 → 0.26 mm로 줄었다. 그 자세가 서보가 헌팅하거나 위로·아래로 다르게 서는 버팀 토크
//!   띠에 들면 답에 알린다 (토크는 로봇 모델 파일의 무게 모형으로 셈한다).
//! - 답 파일: 물음마다 경유 자세(°), 곧은 길로 지났는지, 가장 빠듯한 짝과 남는 거리, 알림. 찾지 못하면 까닭.
//! - 손가락: 기본은 컨트롤러의 실행처럼 닫은 자리부터 다 연 자리까지 쓸고 간 모양이다. 닫고 움직이는 순서는 0을 준다.
//! - 계획 여유: path와 check 모두 로봇 자신·책상·벽 짝을 컨트롤러의 여유에 `--extra-margin`(기본
//!   [`EXTRA_MARGIN_MM`])을 더한 여유로 본다 (끝 자세도). 남는 거리는 그 여유를 넘은 거리다. 장면의 물체는 물체마다
//!   여유를 그대로 쓴다.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use horibot_collision::{Fingers, RobotFile, Scene};
use horibot_kinematics::statics::Masses;
use horibot_robot_module::path::{EXTRA_MARGIN_MM, Planner};
use serde::{Deserialize, Serialize};
use serde_json::json;

/// 같은 마지막 움직임: 정밀하게 서는 자세에는 J1 ~ J5를 모두 이만큼 [°] 아래인 자리에서 곧게 다가간다 (2026-12-04 넷째
/// 판: 같은 마지막 움직임으로 선 사진의 흩어짐이 보드에서 0.26 mm, 다른 마지막 움직임은 0.88 mm)
const APPROACH_DEG: f64 = 4.0;
/// J3이 헌팅하는 버팀 토크 띠 [N·m]: |τ3|가 이보다 작으면 0.44 ~ 0.62°를 0.25초 주기로 오갔다 (넷째 판, 설계 토크
/// −81 ~ +64 mN·m)
const J3_HUNTING_NM: f64 = 0.10;
/// J2가 위로·아래로 다가갈 때 0.5° 다르게 서는 버팀 토크 띠 [N·m] (넷째 판, 토크 0 둘레의 틈)
const J2_GAP_NM: (f64, f64) = (-0.15, 0.25);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct QueryFile {
    queries: Vec<Query>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Query {
    name: String,
    from: PoseRef,
    to: PoseRef,
    /// 이 물음에서 보지 않을 물체 이름 (닿아도 되는 물체)
    #[serde(default)]
    ignore: Vec<String>,
    /// 정밀하게 서는 자세: 같은 마지막 움직임으로 다가가고, 버팀 토크 띠를 알린다
    #[serde(default)]
    precise: bool,
}

/// 이름 붙은 자세 또는 관절 각 [°].
#[derive(Deserialize)]
#[serde(untagged)]
enum PoseRef {
    Named(String),
    Degrees([f64; 6]),
}

#[derive(Serialize)]
struct Answer {
    name: String,
    ok: bool,
    direct: bool,
    waypoints_deg: Vec<[f64; 6]>,
    slack_mm: Option<f32>,
    distance_mm: Option<f32>,
    what: String,
    nodes: usize,
    error: Option<String>,
    /// 알림 (정밀하게 서는 자세가 버팀 토크 띠에 든다 등)
    notes: Vec<String>,
}

/// 정밀하게 서는 자세에 다가가는 자리: J1 ~ J5를 [`APPROACH_DEG`] 아래로. 관절 한계 밖이면 없다.
fn approach_point(to: &[f64; 6], limits: &[[f64; 2]; 6]) -> Option<[f64; 6]> {
    let mut pre = *to;
    for (k, angle) in pre.iter_mut().enumerate().take(5) {
        *angle -= APPROACH_DEG.to_radians();
        if *angle < limits[k][0] {
            return None;
        }
    }
    Some(pre)
}

/// 정밀하게 서는 자세가 버팀 토크 띠에 드는지 (운용 규칙): 알릴 글.
fn band_notes(robot: &RobotFile, to: &[f64; 6]) -> Vec<String> {
    let Some(correction) = &robot.correction else {
        return vec!["로봇 모델 파일에 무게 모형이 없어 버팀 토크 띠를 보지 못했다".to_owned()];
    };
    let (Ok(kinematics), Ok(masses)) = (
        robot.kinematics(),
        Masses::new(
            correction.gravity_m_s2,
            correction.mass_kg,
            correction.center_m,
        ),
    ) else {
        return vec!["무게 모형을 읽지 못해 버팀 토크 띠를 보지 못했다".to_owned()];
    };
    let tau = masses.holding_torques(&kinematics, to, None);
    let mut notes = Vec::new();
    if tau[2].abs() < J3_HUNTING_NM {
        notes.push(format!(
            "J3 버팀 토크 {:+.0} mN·m가 헌팅 띠(±{:.0}) 안이다: 서 있는 동안 0.5°쯤 오간다",
            tau[2] * 1e3,
            J3_HUNTING_NM * 1e3
        ));
    }
    if J2_GAP_NM.0 < tau[1] && tau[1] < J2_GAP_NM.1 {
        notes.push(format!(
            "J2 버팀 토크 {:+.0} mN·m가 틈 띠({:+.0} ~ {:+.0}) 안이다: 다가가는 쪽에 따라 0.5° 다르게 선다",
            tau[1] * 1e3,
            J2_GAP_NM.0 * 1e3,
            J2_GAP_NM.1 * 1e3
        ));
    }
    notes
}

struct Options {
    command: String,
    model: PathBuf,
    collision: PathBuf,
    scene: Option<PathBuf>,
    queries: PathBuf,
    out: Option<PathBuf>,
    fingers: Fingers,
    seed: u64,
    /// 계획 여유 [mm]: 로봇 자신·책상·벽 짝의 여유에 더한다
    extra_margin: f32,
}

fn parse(args: &[String]) -> Result<Options, String> {
    let command = args.first().cloned().ok_or("명령이 없다 (path, check)")?;
    if command != "path" && command != "check" {
        return Err(format!("모르는 명령이다: {command} (path, check)"));
    }
    let mut model = None;
    let mut collision = PathBuf::from("data/collision");
    let mut scene = None;
    let mut queries = None;
    let mut out = None;
    let mut fingers = Fingers::Swept;
    let mut seed = 1u64;
    let mut extra_margin = EXTRA_MARGIN_MM;
    let mut rest = args[1..].iter();
    while let Some(flag) = rest.next() {
        let value = rest
            .next()
            .ok_or_else(|| format!("{flag} 뒤에 값이 없다"))?;
        match flag.as_str() {
            "--model" => model = Some(PathBuf::from(value)),
            "--collision" => collision = PathBuf::from(value),
            "--scene" => scene = Some(PathBuf::from(value)),
            "--queries" => queries = Some(PathBuf::from(value)),
            "--out" => out = Some(PathBuf::from(value)),
            "--fingers" => {
                fingers = if value == "swept" {
                    Fingers::Swept
                } else {
                    Fingers::At(
                        value
                            .parse()
                            .map_err(|_| format!("--fingers는 swept나 mm다: {value}"))?,
                    )
                }
            }
            "--seed" => {
                seed = value
                    .parse()
                    .map_err(|_| format!("--seed는 수다: {value}"))?
            }
            "--extra-margin" => {
                extra_margin = value
                    .parse()
                    .ok()
                    .filter(|v: &f32| v.is_finite() && *v >= 0.0)
                    .ok_or_else(|| format!("--extra-margin은 0 이상의 mm다: {value}"))?
            }
            other => return Err(format!("모르는 인자다: {other}")),
        }
    }
    Ok(Options {
        command,
        model: model.ok_or("--model이 없다")?,
        collision,
        scene,
        queries: queries.ok_or("--queries가 없다")?,
        out,
        fingers,
        seed,
        extra_margin,
    })
}

fn resolve(robot: &RobotFile, pose: &PoseRef) -> Result<[f64; 6], String> {
    match pose {
        PoseRef::Named(name) => robot
            .pose(name)
            .ok_or_else(|| format!("이름 붙은 자세 {name}가 없다")),
        PoseRef::Degrees(deg) => Ok(deg.map(f64::to_radians)),
    }
}

fn degrees(q: &[f64; 6]) -> [f64; 6] {
    q.map(|v| (v.to_degrees() * 1e4).round() / 1e4)
}

fn run(options: &Options) -> Result<bool, String> {
    let robot = RobotFile::load(&options.model)?;
    let model = robot.model(&options.collision, options.fingers)?;
    // 길과 검사는 컨트롤러의 여유에 계획 여유를 더해 본다
    let model = model.with_margin(model.margin() + options.extra_margin);
    let scene = match &options.scene {
        Some(path) => Scene::load(path)?,
        None => Scene::default(),
    };
    let text = std::fs::read_to_string(&options.queries)
        .map_err(|e| format!("{}을 읽지 못했다: {e}", options.queries.display()))?;
    let file: QueryFile =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", options.queries.display()))?;
    let mut resolved = Vec::with_capacity(file.queries.len());
    for query in &file.queries {
        resolved.push((
            query,
            resolve(&robot, &query.from)?,
            resolve(&robot, &query.to)?,
        ));
    }
    // 물음마다 따로 푼다 (코어마다 하나씩). 씨앗은 정한 씨앗과 물음 이름에서 내서, 물음을 더하거나 차례를 바꿔도
    // 같은 물음은 같은 길이 나온다
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let next = std::sync::atomic::AtomicUsize::new(0);
    let slots: Vec<std::sync::Mutex<Option<Answer>>> = resolved
        .iter()
        .map(|_| std::sync::Mutex::new(None))
        .collect();
    std::thread::scope(|scope| {
        for _ in 0..threads.min(resolved.len()) {
            scope.spawn(|| {
                loop {
                    let index = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some((query, from, to)) = resolved.get(index) else {
                        break;
                    };
                    let answer = answer(options, &model, &scene, &robot, query, *from, *to);
                    *slots[index].lock().expect("답 칸") = Some(answer);
                }
            });
        }
    });
    let mut answers = Vec::with_capacity(slots.len());
    let mut all_ok = true;
    for slot in slots {
        let answer = slot
            .into_inner()
            .expect("답 칸")
            .expect("모든 물음을 풀었다");
        all_ok &= answer.ok;
        print_answer(&answer);
        answers.push(answer);
    }
    if let Some(out) = &options.out {
        write_answers(out, &scene, options, &robot, model.margin(), &answers)?;
    }
    Ok(all_ok)
}

/// 물음 하나의 답: check는 곧은 길만 보고, path는 길을 찾는다.
fn answer(
    options: &Options,
    model: &horibot_collision::Model,
    scene: &Scene,
    robot: &RobotFile,
    query: &Query,
    from: [f64; 6],
    to: [f64; 6],
) -> Answer {
    let filtered;
    let scene = if query.ignore.is_empty() {
        scene
    } else {
        filtered = scene.without(&query.ignore);
        &filtered
    };
    let failed = |error: String, notes: Vec<String>| Answer {
        name: query.name.clone(),
        ok: false,
        direct: false,
        waypoints_deg: Vec::new(),
        slack_mm: None,
        distance_mm: None,
        what: String::new(),
        nodes: 0,
        error: Some(error),
        notes,
    };
    // 정밀하게 서는 자세: 다가가는 자리까지 길을 찾고, 거기서 곧게 간다
    let (notes, goal) = if query.precise {
        match approach_point(&to, &robot.limits_rad) {
            Some(pre) => (band_notes(robot, &to), pre),
            None => {
                return failed(
                    format!("다가가는 자리(J1 ~ J5 −{APPROACH_DEG}°)가 관절 한계 밖이다"),
                    Vec::new(),
                );
            }
        }
    } else {
        (Vec::new(), to)
    };
    let last = query.precise.then(|| {
        let (Ok(report) | Err(report)) = model.check_path(&goal, &to, scene);
        report
    });
    if options.command == "check" {
        let (Ok(report) | Err(report)) = model.check_path(&from, &goal, scene);
        let mut tightest = report.tightest.clone();
        let mut what = format!("{} (길의 {:.0}%)", report.tightest.what, report.at * 100.0);
        let mut waypoints = vec![degrees(&from), degrees(&goal)];
        if let Some(last) = &last {
            waypoints.push(degrees(&to));
            if last.tightest.slack < tightest.slack {
                tightest = last.tightest.clone();
                what = format!("{} (다가가는 마지막 길)", last.tightest.what);
            }
        }
        return Answer {
            name: query.name.clone(),
            ok: tightest.slack >= 0.0,
            direct: true,
            waypoints_deg: waypoints,
            slack_mm: Some(tightest.slack),
            distance_mm: Some(tightest.distance),
            what,
            nodes: 0,
            error: None,
            notes,
        };
    }
    if let Some(last) = &last
        && last.tightest.slack < 0.0
    {
        return failed(
            format!(
                "다가가는 마지막 곧은 길이 막힌다: {} {:.1} mm",
                last.tightest.what, last.tightest.distance
            ),
            notes,
        );
    }
    let seed = options.seed ^ name_hash(&query.name);
    match Planner::new(model, scene, robot.limits_rad, seed).plan(from, goal) {
        Ok(plan) => {
            let mut waypoints: Vec<[f64; 6]> = plan.waypoints.iter().map(degrees).collect();
            let (mut slack, mut distance, mut what) = (
                plan.tightest.slack,
                plan.tightest.distance,
                plan.tightest.what,
            );
            if let Some(last) = &last {
                waypoints.push(degrees(&to));
                if last.tightest.slack < slack {
                    slack = last.tightest.slack;
                    distance = last.tightest.distance;
                    what = format!("{} (다가가는 마지막 길)", last.tightest.what);
                }
            }
            Answer {
                name: query.name.clone(),
                ok: true,
                direct: plan.direct,
                waypoints_deg: waypoints,
                slack_mm: Some(slack),
                distance_mm: Some(distance),
                what,
                nodes: plan.nodes,
                error: None,
                notes,
            }
        }
        Err(error) => failed(error, notes),
    }
}

/// 물음 이름의 해시 (FNV-1a 64): 판이 바뀌어도 같은 값이라 씨앗에 쓴다.
fn name_hash(name: &str) -> u64 {
    name.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    })
}

fn print_answer(answer: &Answer) {
    let state = match (&answer.error, answer.ok, answer.direct) {
        (Some(error), _, _) => format!("못 찾음: {error}"),
        (None, false, _) => "막힘".to_owned(),
        (None, true, true) => "곧은 길".to_owned(),
        (None, true, false) => format!(
            "경유 {}개 (자세 {}개를 만들었다)",
            answer.waypoints_deg.len().saturating_sub(2),
            answer.nodes
        ),
    };
    let tight = match (answer.slack_mm, answer.distance_mm) {
        (Some(slack), Some(distance)) => {
            format!(
                ", 가장 빠듯: {} {distance:.1} mm (여유 넘어 {slack:.1})",
                answer.what
            )
        }
        _ => String::new(),
    };
    println!("- {}: {state}{tight}", answer.name);
    for note in &answer.notes {
        println!("  알림: {note}");
    }
}

fn write_answers(
    out: &Path,
    scene: &Scene,
    options: &Options,
    robot: &RobotFile,
    margin_mm: f32,
    answers: &[Answer],
) -> Result<(), String> {
    let body = json!({
        "command": options.command,
        "scene": scene.name,
        "seed": options.seed,
        // 로봇 자신·책상·벽 짝을 본 여유 (컨트롤러의 여유 + 계획 여유) [mm]
        "margin_mm": margin_mm,
        "extra_margin_mm": options.extra_margin,
        "kinematics_hash": robot.kinematics_hash,
        "fingers": match options.fingers {
            Fingers::Swept => json!("swept"),
            Fingers::At(width) => json!(width),
        },
        "answers": answers,
    });
    let text = serde_json::to_string_pretty(&body).map_err(|e| e.to_string())?;
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(out, text + "\n").map_err(|e| format!("{}: {e}", out.display()))
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let options = match parse(&args) {
        Ok(options) => options,
        Err(error) => {
            eprintln!("{error}");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}
