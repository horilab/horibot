//! 로봇 모듈 명령 (docs/decisions/0046-software-foundation.md, 0050-application-path.md): 버스의 다리와, PC에서 순서
//! 파일의 길을 찾고 검사하는 일.
//!
//! ```text
//! horibot-robot-module serve [--robot horibot] [--router tcp/127.0.0.1:7447] [--namespace <이름 공간>]
//!                            [--controller ws://127.0.0.1:5700/api] [--collision data/collision]
//! horibot-robot-module path  --model <로봇 모델 파일> --queries <물음 파일> [--scene <장면 파일>]
//!                            [--collision data/collision] [--fingers swept|<열림 폭 mm>] [--seed 1]
//!                            [--extra-margin 2] [--out <답 파일>]
//! horibot-robot-module check (같은 인자, 길을 찾지 않고 곧은 길만 본다)
//! ```
//!
//! `serve`는 Ctrl+C까지 돈다 ([`horibot_robot_module::serve`]). 판(로봇 이름, API 판, 부딪힘 형상 지문)이 맞지 않으면
//! 오류로 끝난다. 아래는 `path`와 `check`다.
//!
//! - `path`의 `ok`는 지나는 길이 있다는 뜻이고, 곧은 길이 막혔으면 비켜 가는 경유 자세를 낸다 (`direct`가 거짓).
//!   곧은 이동(관절 이동 하나, 직선)으로 보낼 것은 `check`로 보거나 `direct`를 본다 (2026-12-06 R1 도구가 `ok`만 보고
//!   곧은 이동을 보내 컨트롤러가 거절했다).
//! - 로봇 모델 파일은 컨트롤러가 로봇 설정과 설치 설정에서 쓴다 (`horibot-controller model --out <파일>`).
//! - 장면 파일은 설계 코드가 쓴다 (책상 위의 물체, `horibot_collision::Scene`).
//! - 물음 파일: `{"queries": [{"name": …, "from": "rest" 또는 [J1 … J6 (°)], "to": …, "ignore": [물체 이름…],
//!   "precise": true}]}`. 이름 붙은 자세를 부를 수 있다. ignore는 그 물음에서 닿아도 되는 물체다 (없어도 된다).
//!   자세는 플랜지 자세 `{"flange_m": 4×4 (베이스, m), "near_deg": [J1 … J6]}`로도 준다: 로봇 모델의
//!   기구학(보정한 축 기울기 포함)으로 풀어 `near_deg`에 가장 가까운 해로 간다 (컨트롤러가 자세로 갈 때와 같다).
//!   설계 코드의 관절 각은 축 기울기 없는 설계 기구학으로 푼 것이라 그대로 넘기면 실제 팔과 다른 자세를 본다
//!   (2026-12-07 재기 2: J1 축 기울기 1.2°로 탑 둘레 밀기 자세의 관절 각이 1.9 ~ 9.3° 달라졌다). 답의
//!   `waypoints_deg`는 푼 관절 각이다 (처음이 시작, 끝이 갈 곳). 풀지 못하면 그 물음만 까닭과 함께 막힌다.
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

use horibot_collision::{Fingers, RobotFile, Rules, Scene, SceneCheck};
use horibot_kinematics::precise::{self, APPROACH_DEG};
use horibot_kinematics::statics::Masses;
use horibot_kinematics::{Kinematics, Pose};
use horibot_robot_module::path::{EXTRA_MARGIN_MM, Planner};
use horibot_robot_module::serve;
use serde::{Deserialize, Serialize};
use serde_json::json;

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

/// 이름 붙은 자세, 관절 각 [°], 또는 플랜지 자세.
#[derive(Deserialize)]
#[serde(untagged)]
enum PoseRef {
    Named(String),
    Degrees([f64; 6]),
    Flange(FlangeRef),
}

/// 플랜지 자세: 로봇 모델의 기구학으로 풀어 `near_deg`에 가장 가까운 해로 간다.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FlangeRef {
    /// 베이스에서 본 플랜지 자세 (4×4, 행이 먼저, m)
    flange_m: [[f64; 4]; 4],
    /// 고를 해에 가까운 관절 각 [°]
    near_deg: [f64; 6],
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
    precise::approach_point(to, &limits.map(|[lower, _]| lower))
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
    precise::bands(&masses, &kinematics.untilted(), to, None)
        .iter()
        .map(precise::InBand::describe)
        .collect()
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
    let command = args
        .first()
        .cloned()
        .ok_or("명령이 없다 (serve, path, check)")?;
    if command != "path" && command != "check" {
        return Err(format!("모르는 명령이다: {command} (serve, path, check)"));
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

fn resolve(robot: &RobotFile, kinematics: &Kinematics, pose: &PoseRef) -> Result<[f64; 6], String> {
    match pose {
        PoseRef::Named(name) => robot
            .pose(name)
            .ok_or_else(|| format!("이름 붙은 자세 {name}가 없다")),
        PoseRef::Degrees(deg) => Ok(deg.map(f64::to_radians)),
        PoseRef::Flange(flange) => {
            let m = &flange.flange_m;
            let bottom = [0.0, 0.0, 0.0, 1.0];
            if m[3].iter().zip(bottom).any(|(a, b)| (a - b).abs() > 1e-9) {
                return Err(format!(
                    "플랜지 자세의 마지막 행이 [0, 0, 0, 1]이 아니다: {:?}",
                    m[3]
                ));
            }
            let target = Pose {
                rotation: std::array::from_fn(|r| std::array::from_fn(|c| m[r][c])),
                position: std::array::from_fn(|r| m[r][3]),
            };
            let limits = robot.limits_rad.map(|[lower, upper]| (lower, upper));
            kinematics
                .closest_solution(&target, &flange.near_deg.map(f64::to_radians), &limits)
                .ok_or_else(|| "플랜지 자세를 관절 한계 안에서 풀지 못했다".to_owned())
        }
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
    let kinematics = robot.kinematics()?;
    let resolved: Vec<_> = file
        .queries
        .iter()
        .map(|query| {
            (
                query,
                resolve(&robot, &kinematics, &query.from),
                resolve(&robot, &kinematics, &query.to),
            )
        })
        .collect();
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
                    let answer = match (from, to) {
                        (Ok(from), Ok(to)) => {
                            answer(options, &model, &scene, &robot, query, *from, *to)
                        }
                        (Err(error), _) | (_, Err(error)) => unresolved(query, error),
                    };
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
    let checked = |a: &[f64; 6], b: &[f64; 6]| match model.check_path(a, b, scene) {
        Ok(report) => report,
        Err(report) => *report,
    };
    let last = query.precise.then(|| checked(&goal, &to));
    if options.command == "check" {
        let report = checked(&from, &goal);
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
    // 명령 줄은 한 모형으로 본다: 장면의 물체와도 로봇 자신과 같은 손가락(--fingers)이다
    let rules = Rules::default();
    let check = SceneCheck {
        own: model,
        grip: model,
        scene,
        rules: &rules,
    };
    match Planner::new(check, robot.limits_rad, seed).plan(from, goal) {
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
        Err(error) => failed(error.detail, notes),
    }
}

/// 자세를 풀지 못한 물음의 답.
fn unresolved(query: &Query, error: &str) -> Answer {
    Answer {
        name: query.name.clone(),
        ok: false,
        direct: false,
        waypoints_deg: Vec::new(),
        slack_mm: None,
        distance_mm: None,
        what: String::new(),
        nodes: 0,
        error: Some(error.to_owned()),
        notes: Vec::new(),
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
            Fingers::Between(a, b) => json!([a, b]),
        },
        "answers": answers,
    });
    let text = serde_json::to_string_pretty(&body).map_err(|e| e.to_string())?;
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(out, text + "\n").map_err(|e| format!("{}: {e}", out.display()))
}

/// `serve`의 인자.
fn parse_serve(args: &[String]) -> Result<serve::Options, String> {
    let mut options = serve::Options {
        robot: "horibot".to_owned(),
        router: "tcp/127.0.0.1:7447".to_owned(),
        namespace: None,
        controller: horibot_client::DEFAULT_URL.to_owned(),
        collision: PathBuf::from("data/collision"),
    };
    let mut rest = args.iter();
    while let Some(flag) = rest.next() {
        let value = rest
            .next()
            .ok_or_else(|| format!("{flag} 뒤에 값이 없다"))?
            .clone();
        match flag.as_str() {
            "--robot" => options.robot = value,
            "--router" => options.router = value,
            "--namespace" => options.namespace = Some(value),
            "--controller" => options.controller = value,
            "--collision" => options.collision = PathBuf::from(value),
            other => return Err(format!("모르는 인자다: {other}")),
        }
    }
    Ok(options)
}

/// 버스의 다리를 Ctrl+C까지 돌린다.
fn run_serve(options: serve::Options) -> ExitCode {
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(e) => {
            eprintln!("실행기를 만들지 못했다: {e}");
            return ExitCode::from(2);
        }
    };
    println!(
        "{}: 로봇 {}, 라우터 {}, 컨트롤러 {}",
        serve::program(),
        options.robot,
        options.router,
        options.controller
    );
    let stop = async {
        let _ = tokio::signal::ctrl_c().await;
        println!("Ctrl+C: 끝낸다");
    };
    match runtime.block_on(serve::run(options, stop)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().is_some_and(|command| command == "serve") {
        return match parse_serve(&args[1..]) {
            Ok(options) => run_serve(options),
            Err(error) => {
                eprintln!("{error}");
                ExitCode::from(2)
            }
        };
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use horibot_controller::collision::robot_file;
    use horibot_controller::settings::Settings;

    /// 레포의 로봇 설정과 설치 설정, 관절 각 보정(축 기울기)으로 만든 로봇 모델 (컨트롤러의 `model`과 같다).
    fn robot() -> RobotFile {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let (settings, _) =
            Settings::load_installed(&data.join("robot.toml"), &data.join("installation.toml"))
                .unwrap();
        robot_file(&settings).unwrap()
    }

    fn flange_m(pose: &Pose) -> [[f64; 4]; 4] {
        std::array::from_fn(|r| {
            if r == 3 {
                [0.0, 0.0, 0.0, 1.0]
            } else {
                std::array::from_fn(|c| {
                    if c == 3 {
                        pose.position[r]
                    } else {
                        pose.rotation[r][c]
                    }
                })
            }
        })
    }

    /// 플랜지 자세는 로봇 모델의 기구학(보정한 축 기울기 포함)으로 풀려, 그 관절 각의 정기구학이 플랜지 자세에
    /// 온다. 설계 기구학(기울기 없음)으로 푼 관절 각은 축이 기울었으면 다른 자세다.
    #[test]
    fn a_flange_pose_is_solved_with_the_robot_models_kinematics() {
        let robot = robot();
        let kinematics = robot.kinematics().unwrap();
        // 젠가 4층 +1을 - 쪽으로 미는 줄의 30 mm 자세 (설계 코드, 2026-12-07)
        let design = [-94.946, -79.631, -31.977, 291.608, 85.054, -90.0].map(f64::to_radians);
        let flange = kinematics.untilted().forward(&design);
        let pose = PoseRef::Flange(FlangeRef {
            flange_m: flange_m(&flange),
            near_deg: design.map(f64::to_degrees),
        });
        let q = resolve(&robot, &kinematics, &pose).unwrap();
        let reached = kinematics.forward(&q);
        for k in 0..3 {
            assert!((reached.position[k] - flange.position[k]).abs() < 1e-6);
            for c in 0..3 {
                assert!((reached.rotation[k][c] - flange.rotation[k][c]).abs() < 1e-6);
            }
        }
        let tilted = kinematics.tilts().iter().flatten().any(|v| *v != 0.0);
        let moved = (0..6).map(|k| (q[k] - design[k]).abs()).fold(0.0, f64::max);
        assert_eq!(
            tilted,
            moved > 1e-6,
            "기울었으면 관절 각이 달라진다 ({moved} rad)"
        );
    }

    /// 풀지 못한 자세는 그 물음만 막히고 까닭이 답에 남는다.
    #[test]
    fn an_unreachable_flange_pose_fails_only_its_query() {
        let robot = robot();
        let kinematics = robot.kinematics().unwrap();
        let mut far = kinematics.forward(&[0.0; 6]);
        far.position[0] += 5.0;
        let pose = PoseRef::Flange(FlangeRef {
            flange_m: flange_m(&far),
            near_deg: [0.0; 6],
        });
        let error = resolve(&robot, &kinematics, &pose).unwrap_err();
        let query = Query {
            name: "먼 자세".to_owned(),
            from: PoseRef::Named("home".to_owned()),
            to: pose,
            ignore: Vec::new(),
            precise: false,
        };
        let answer = unresolved(&query, &error);
        assert!(!answer.ok);
        assert_eq!(
            answer.error.as_deref(),
            Some("플랜지 자세를 관절 한계 안에서 풀지 못했다")
        );
    }
}
