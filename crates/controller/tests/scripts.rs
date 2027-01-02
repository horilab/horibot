//! 순서 파일(data/scripts/)을 실물 전에 본다: 레포의 로봇 설정과 부딪힘 검사의 형상(0041)으로 순서를 읽어 쉬는 자세에서
//! 모든 이동을 거르고, 시뮬레이션 서버에서 실행 루프로 끝까지 돌린다. 처음 전원 순서(docs/decisions/0034의 처음 전원
//! 순서), 쉬는 자세로 가는 순서, 떨림·처짐 재기 순서(0042의 재는 법), 정밀도 재기 순서(0012), 손목 D405
//! 캘리브레이션 순서(0049)다. 정밀도 재기의 게이지·받침·기둥·카메라와 캘리브레이션의 보드는 컨트롤러가 모르는
//! 장면이라, 그 틈은 로봇 모듈의 길 찾기가 순서의 길을 찾으며 본다 (studies/precision.py와 studies/calibration.py의
//! paths, 답은 data/scripts/<순서>/paths.json). 영점을
//! 아직 재지 않은 관절은 시뮬레이션처럼 범위 가운데가 서보 값 2048로 읽히는 영점을 준다.

mod common;

use std::path::{Path, PathBuf};

use common::start_server;
use horibot_controller::check::Console;
use horibot_controller::collision::{self, Fingers};
use horibot_controller::installation::Installation;
use horibot_controller::joints::{Caps, Joints, Servo};
use horibot_controller::runloop::RunLoop;
use horibot_controller::runner::{Runner, Script, Status, Step};
use horibot_controller::settings::{JOINT_NAMES, Joint, RAD_PER_STEP, Settings};
use horibot_controller::trial::{self, Trials};
use horibot_servo::sim::{SimBus, SimServo};

const DT: f64 = 0.01;

fn data() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

/// 영점을 재기 전인 관절의 설계로 본 방향 (data/robot.toml의 관절마다 주석)
const DESIGN_DIRECTION: [(&str, i32); 2] = [("j3", 1), ("j4", -1)];

/// 레포의 로봇 설정에 설치 설정(안전 평면, 도구 끝점)을 단 것. 영점이 없는 관절에는 범위 가운데가 2048로 읽히는
/// 영점을 준다 (시뮬레이션 서보가 그렇게 달려 있다).
fn settings() -> Settings {
    let installation =
        Installation::load(&data().join("installation.toml")).unwrap_or_else(|e| panic!("{e}"));
    let mut text = std::fs::read_to_string(data().join("robot.toml")).unwrap();
    let plain = Settings::parse(&text).unwrap_or_else(|e| panic!("{e}"));
    for joint in &plain.joints {
        if joint.calibration.is_some() {
            continue;
        }
        let direction = DESIGN_DIRECTION
            .iter()
            .find(|(name, _)| *name == joint.name)
            .unwrap_or_else(|| panic!("{}의 설계 방향을 시험에 적는다", joint.name))
            .1;
        let middle = (joint.lower + joint.upper) / 2.0;
        let zero_raw = 2048.0 - f64::from(direction) * (middle - joint.pin) / RAD_PER_STEP;
        let header = format!("[joints.{}]", joint.name);
        text = text.replacen(
            &header,
            &format!(
                "{header}\nposition_offset = 0\nzero_raw = {}\ndirection = {direction}",
                zero_raw.round()
            ),
            1,
        );
    }
    Settings::parse(&text)
        .unwrap_or_else(|e| panic!("{e}"))
        .install(&installation)
}

/// 폴더의 순서: (파일 이름, 내용), 이름 순
/// 폴더의 순서 파일(.toml). 옆의 다른 파일(정밀도 재기의 찾은 길 paths.json)은 순서가 아니다.
fn scripts_in(folder: &str) -> Vec<(String, String)> {
    let mut found: Vec<(String, String)> = std::fs::read_dir(data().join("scripts").join(folder))
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|e| e == "toml"))
        .map(|path| {
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            (name, std::fs::read_to_string(&path).unwrap())
        })
        .collect();
    found.sort();
    found
}

/// 환경 변수 `HORIBOT_SCRIPT`가 있으면 파일 이름에 그 글자가 든 순서만 돌린다. 순서 하나를 고친 뒤 그것만 빨리 볼 때 쓴다:
/// `HORIBOT_SCRIPT=wrist-d405 cargo test -p horibot-controller --test scripts`. 없으면 모두 돌린다 (커밋 전에는 모두).
fn wanted(name: &str) -> bool {
    match std::env::var("HORIBOT_SCRIPT") {
        Ok(part) => name.contains(&part),
        Err(_) => true,
    }
}

/// 처음 전원의 순서 셋
fn first_power() -> Vec<(String, String)> {
    scripts_in("first-power")
}

/// 떨림·처짐 재기의 순서: J1 ~ J6 왕복 한 판, J1 ~ J3 왕복, 설정 여럿 견주기, 짐을 든 처짐, 느린 움직임(설정 여섯
/// 묶음), J4 ~ J6 왕복, 팔꿈치 균형 자세의 떨림 등
fn tuning() -> Vec<(String, String)> {
    scripts_in("tuning")
}

/// 정밀도 재기의 순서: 높이 반복 정밀도 (0012, studies/precision.py가 만든다)
fn precision() -> Vec<(String, String)> {
    scripts_in("precision")
}

/// 손목 D405 캘리브레이션의 순서 (0049): 셋째 판(studies/calibration.py), 넷째 판(studies/calibration_torque.py),
/// 확인 판과 세운 보드 확인 판(studies/calibration_check.py)이 만든다. ±5° 판은 손으로 짰다
fn calibration() -> Vec<(String, String)> {
    scripts_in("calibration")
}

fn parse(name: &str, text: &str, settings: &Settings) -> Script {
    Script::parse(text, settings).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
}

/// 순서의 움직이기 목표를 차례로 따라간 관절 각 (순서의 관절 순서)
fn poses_of(script: &Script, start: &[f64]) -> Vec<Vec<f64>> {
    let mut q = start.to_vec();
    let mut out = Vec::new();
    for step in &script.steps {
        if let Step::Move { targets, .. } = step {
            for &(index, angle) in targets {
                q[index] = angle;
            }
            out.push(q.clone());
        }
    }
    out
}

#[test]
fn the_script_folders_hold_the_known_scripts() {
    let (first, tuning, precision, calibration) =
        (first_power(), tuning(), precision(), calibration());
    let names = |scripts: &[(String, String)]| -> Vec<String> {
        scripts.iter().map(|(name, _)| name.clone()).collect()
    };
    assert_eq!(first.len(), 3, "{:?}", names(&first));
    assert_eq!(names(&precision), ["height.toml"], "정밀도 재기 순서");
    assert_eq!(
        names(&calibration),
        [
            "check-d405.toml",
            "check-stand-d405.toml",
            "joint-pm5.toml",
            "torque-d405.toml",
            "wrist-d405.toml"
        ],
        "캘리브레이션 순서"
    );
    assert_eq!(
        names(&tuning),
        [
            "all.toml",
            "arm.toml",
            "breakaway.toml",
            "compare.toml",
            "damping.toml",
            "elbow-balance-2.toml",
            "elbow-balance.toml",
            "j1-damping.toml",
            "limits.toml",
            "sag.toml",
            "slow.toml",
            "wrist.toml"
        ],
        "떨림·처짐 재기 순서"
    );
}

/// 순서마다 여섯 관절을 켜고, 쉬는 자세에서 쉬는 자세 위를 거쳐 떠나고 앉아 토크를 끄며, 모든 이동이 부딪힘 검사를
/// 지나는지. 폴더마다 시험을 나눠 같이 돌게 한다: 디버그 빌드의 부딪힘 계산이 느려 한 시험에서 차례로 보면 4분이
/// 넘었다 (2026-12-02).
fn leave_and_return_by_the_rest_pose_and_pass_the_collision_check(scripts: &[(String, String)]) {
    let settings = settings();
    let model = collision::load(&data().join("collision"), &settings, Fingers::Swept)
        .unwrap_or_else(|e| panic!("{e}"));
    let rest = *settings.pose("rest").unwrap();
    let above = *settings.pose("rest_above").unwrap();
    for (name, text) in scripts {
        if !wanted(name) {
            continue;
        }
        let started = std::time::Instant::now();
        let script = parse(name, text, &settings);
        // 여섯 관절을 다 켠다 (켜지 않은 관절은 힘없이 늘어진다)
        assert_eq!(
            script.joints,
            ["j1", "j2", "j3", "j4", "j5", "j6"],
            "{name}"
        );
        // 쉬는 자세에서 시작해, 쉬는 자세 위를 거쳐 떠나고 앉은 뒤 토크를 끈다
        let start = script
            .start
            .as_ref()
            .unwrap_or_else(|| panic!("{name}: 시작 자세"));
        assert!(same(&start.angles, &rest), "{name}: 시작 자세는 rest");
        let poses = poses_of(&script, &start.angles);
        assert!(same(&poses[0], &above), "{name}: 첫 이동은 rest_above");
        let n = poses.len();
        assert!(
            same(&poses[n - 2], &above) && same(&poses[n - 1], &rest),
            "{name}: 끝은 rest_above → rest"
        );
        assert_eq!(
            script.steps.last(),
            Some(&Step::Release),
            "{name}: 마지막은 토크 끄기"
        );
        let summary = script
            .check_collisions(&model, &rest)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        println!(
            "{name}: {summary} ({:.1} s)",
            started.elapsed().as_secs_f64()
        );
        // 짐을 드는 순서는 뜨거우면 홈 자세로 돌아가 짐을 빼고, 그 길도 검사했다
        if name.contains("shoulder") || name.contains("sag") {
            let target = script
                .hot_return
                .unwrap_or_else(|| panic!("{name}: hot_return"));
            assert!(
                matches!(&script.steps[target], Step::Move { .. }),
                "{name}: 돌아갈 곳은 움직이기"
            );
            assert!(summary.contains("뜨거울 때 돌아가는 길"), "{summary}");
        }
    }
}

#[test]
fn the_first_power_scripts_leave_and_return_by_the_rest_pose_and_pass_the_collision_check() {
    leave_and_return_by_the_rest_pose_and_pass_the_collision_check(&first_power());
}

#[test]
fn the_tuning_scripts_leave_and_return_by_the_rest_pose_and_pass_the_collision_check() {
    leave_and_return_by_the_rest_pose_and_pass_the_collision_check(&tuning());
}

#[test]
fn the_precision_script_leaves_and_returns_by_the_rest_pose_and_passes_the_collision_check() {
    leave_and_return_by_the_rest_pose_and_pass_the_collision_check(&precision());
}

#[test]
fn the_calibration_script_leaves_and_returns_by_the_rest_pose_and_passes_the_collision_check() {
    leave_and_return_by_the_rest_pose_and_pass_the_collision_check(&calibration());
}

/// 어깨 버티기를 중간에 세운 자리(짐을 뺀 뒤)와 떨림·처짐 재기를 세운 자리에서 쉬는 자세로 돌아가는 순서가 지난다:
/// 어깨 버티기는 쉬는 자세 위로 곧게(to-rest.toml), 떨림·처짐 재기는 그 길이나 홈 자세를 거치는 길
/// (to-rest-via-home.toml) 가운데 하나로 (손목을 홈 자세보다 더 돌린 자리에서는 곧은 길이 위팔을 스친다).
#[test]
fn the_way_back_to_rest_passes_from_the_holding_and_measuring_poses() {
    let settings = settings();
    let model = collision::load(&data().join("collision"), &settings, Fingers::Swept)
        .unwrap_or_else(|e| panic!("{e}"));
    let back = |name: &str| {
        let text = std::fs::read_to_string(data().join("scripts").join(name)).unwrap();
        let script = parse(name, &text, &settings);
        assert!(script.start.is_none(), "{name}: 어디서든 돈다");
        script
    };
    let (direct, via_home) = (back("to-rest.toml"), back("to-rest-via-home.toml"));
    let rest = *settings.pose("rest").unwrap();
    let above = *settings.pose("rest_above").unwrap();
    // 같은 자세는 한 번만 본다 (검사가 오래 걸린다)
    let mut seen: Vec<[f64; 6]> = Vec::new();
    let mut fresh = |q: &[f64]| {
        let at: [f64; 6] = std::array::from_fn(|k| q[k]);
        let new = !seen.iter().any(|known| same(known, &at));
        if new {
            seen.push(at);
        }
        new.then_some(at)
    };
    let (shoulder, hold) = &first_power()[0];
    assert!(shoulder.contains("shoulder"), "{shoulder}");
    for q in poses_of(&parse(shoulder, hold, &settings), &rest) {
        if let Some(at) = fresh(&q) {
            direct
                .check_collisions(&model, &at)
                .unwrap_or_else(|e| panic!("{shoulder}의 {:?}에서: {e}", at.map(f64::to_degrees)));
        }
    }
    for (name, text) in tuning() {
        for q in poses_of(&parse(&name, &text, &settings), &rest) {
            // 쉬는 자세와 쉬는 자세 위는 순서의 시작과 끝이다
            let Some(at) = fresh(&q).filter(|at| !same(at, &rest) && !same(at, &above)) else {
                continue;
            };
            if let Err(straight) = direct.check_collisions(&model, &at) {
                via_home.check_collisions(&model, &at).unwrap_or_else(|e| {
                    panic!(
                        "{name}의 {:?}에서 곧게도 ({straight}) 홈 자세를 거쳐서도 ({e}) 막힌다",
                        at.map(f64::to_degrees)
                    )
                });
            }
        }
    }
}

/// 전원이 꺼진 동안 누운 팔을 옆으로 밀고 J6을 돌려 둔 자리에서도 쉬는 자세로 돌아가는 순서(to-rest.toml)가 부딪힘
/// 검사를 지난다: 둘 다 책상까지의 높이를 바꾸지 않는다. 손목(J4)이 책상 쪽으로 돌아가 있으면 책상 닿음을 봐주지 않아
/// 막힌다 (손으로 책상에서 들어 올린 채 켠다).
#[test]
fn the_way_to_rest_passes_when_the_lying_arm_was_pushed_aside() {
    let settings = settings();
    let model = collision::load(&data().join("collision"), &settings, Fingers::Swept)
        .unwrap_or_else(|e| panic!("{e}"));
    let text = std::fs::read_to_string(data().join("scripts/to-rest.toml")).unwrap();
    let script = parse("to-rest.toml", &text, &settings);
    assert!(script.start.is_none(), "어디서든 돈다");
    let rest = *settings.pose("rest").unwrap();
    let mut pushed = rest;
    pushed[0] = (-12.7_f64).to_radians();
    pushed[5] = 92.4_f64.to_radians();
    let summary = script
        .check_collisions(&model, &pushed)
        .unwrap_or_else(|e| panic!("{e}"));
    println!("옆으로 민 자리에서 to-rest.toml: {summary}");
    let mut bent = rest;
    bent[3] -= 10.0_f64.to_radians();
    let blocked = script.check_collisions(&model, &bent).unwrap_err();
    assert!(blocked.contains("책상"), "{blocked}");
}

/// 왕복 순서(J1 ~ J3, J4 ~ J6, 둘을 이은 J1 ~ J6)는 홈 자세에서 관절 하나씩, 가운데(홈 자세에서 20° 안)에서
/// ±20°를 7.5°/s(25%)와 15°/s(50%)로 오가고, 끝마다 5초 버틴다 (0042의 재는 법). 분석(tools/run_metrics.py)은
/// 관절 하나만 움직인 움직이기로 떨림을 잰다.
#[test]
fn the_sweeps_move_one_joint_at_a_time_around_home() {
    let settings = settings();
    let home = *settings.pose("home").unwrap();
    let rest = *settings.pose("rest").unwrap();
    let swept: [(&str, &[usize]); 3] = [
        ("all.toml", &[0, 1, 2, 3, 4, 5]),
        ("arm.toml", &[0, 1, 2]),
        ("wrist.toml", &[3, 4, 5]),
    ];
    for (name, joints) in swept {
        let text = std::fs::read_to_string(data().join("scripts/tuning").join(name)).unwrap();
        let script = parse(name, &text, &settings);
        let poses = poses_of(&script, &rest);
        assert!(same(&poses[1], &home), "{name}: 두 번째 움직이기는 홈 자세");
        let moves: Vec<usize> = (0..script.steps.len())
            .filter(|&n| matches!(script.steps[n], Step::Move { .. }))
            .collect();
        // 쉬는 자세 위와 홈 자세 뒤부터 끝의 쉬는 자세 위 앞까지는 관절 하나씩 움직인다
        let measuring = &moves[2..moves.len() - 2];
        for &index in joints {
            // 이 관절의 움직이기: (단계 번호, 각 [°], 빠르기 [%])
            let mine: Vec<(usize, f64, i32)> = measuring
                .iter()
                .filter_map(|&n| match &script.steps[n] {
                    Step::Move { targets, speed } if targets[0].0 == index => {
                        assert_eq!(targets.len(), 1, "{name} {}번째 단계: 관절 하나만", n + 1);
                        Some((n, targets[0].1.to_degrees(), (speed * 100.0).round() as i32))
                    }
                    _ => None,
                })
                .collect();
            let ends: Vec<&(usize, f64, i32)> = mine
                .iter()
                .filter(|(n, ..)| script.steps[n + 1] == Step::Hold(5.0))
                .collect();
            let joint = format!("{name} j{}", index + 1);
            assert_eq!(ends.len(), 4, "{joint}: 끝에서 5초씩 네 번 버틴다");
            let speeds: Vec<i32> = ends.iter().map(|(_, _, percent)| *percent).collect();
            assert_eq!(speeds, [25, 25, 50, 50], "{joint}: 7.5°/s와 15°/s");
            let (high, low) = (ends[0].1, ends[1].1);
            assert!(
                (high - low - 40.0).abs() < 1e-9 && ends[2].1 == high && ends[3].1 == low,
                "{joint}: ±20°를 오간다: {ends:?}"
            );
            let middle = (high + low) / 2.0;
            let home_deg = home[index].to_degrees();
            assert!(
                (middle - home_deg).abs() <= 20.0 + 1e-9,
                "{joint}: 가운데 {middle}°는 홈 자세 {home_deg}°에서 20° 안"
            );
            // 끝이 아닌 움직이기는 가운데나 홈 자세로 간다
            for (n, angle, _) in &mine {
                let to_middle = (angle - middle).abs() < 1e-9 || (angle - home_deg).abs() < 1e-9;
                assert!(
                    to_middle || ends.iter().any(|end| end.0 == *n),
                    "{joint} {}번째 단계: {angle}°",
                    n + 1
                );
            }
        }
    }
}

/// 느린 움직임 재기(slow.toml)는 설정 묶음 여섯(trial 단계 다섯) 안에서 관절 하나씩 정한 빠르기(1, 2, 4, 7.5, 15,
/// 30°/s)로 움직이고, 묶음 끝마다 쉬는 자세 위 ↔ 홈을 오간다 (0042). 분석은 trial 단계로 묶음을 나누고, 관절 하나만
/// 움직인 움직이기로 섰다 뛰기를 잰다. 관절마다 가운데는 홈 자세에서 20° 안이고, 거기서 15°보다 멀리 가지 않는다.
#[test]
fn the_slow_script_moves_one_joint_at_known_speeds_in_six_settings() {
    let settings = settings();
    let home = *settings.pose("home").unwrap();
    let rest = *settings.pose("rest").unwrap();
    let text = std::fs::read_to_string(data().join("scripts/tuning/slow.toml")).unwrap();
    let script = parse("slow.toml", &text, &settings);
    let trials = script
        .steps
        .iter()
        .filter(|step| matches!(step, Step::Trial(_)))
        .count();
    assert_eq!(trials, 5, "설정 묶음 여섯");
    let max = settings.run_loop.max_speed.to_degrees();
    let mut q = rest.to_vec();
    let mut speeds_seen = std::collections::BTreeSet::new();
    for (n, step) in script.steps.iter().enumerate() {
        let Step::Move { targets, speed } = step else {
            continue;
        };
        for &(index, angle) in targets {
            q[index] = angle;
        }
        if targets.len() > 1 {
            // 이름 붙은 자세(쉬는 자세 위, 홈, 쉬는 자세)
            assert!(
                [&rest, &home, settings.pose("rest_above").unwrap()]
                    .iter()
                    .any(|pose| same(&q, *pose)),
                "{}번째 단계: 여러 관절은 이름 붙은 자세로만",
                n + 1
            );
            continue;
        }
        let (index, angle) = targets[0];
        let deg_per_s = (speed * max * 10.0).round() / 10.0;
        speeds_seen.insert((deg_per_s * 10.0) as i32);
        assert!(
            [1.0, 2.0, 4.0, 7.5, 15.0, 30.0].contains(&deg_per_s),
            "{}번째 단계: 빠르기 {deg_per_s}°/s",
            n + 1
        );
        let from_home = (angle - home[index]).to_degrees().abs();
        assert!(
            from_home <= 20.0 + 15.0 + 1e-9,
            "{}번째 단계: j{}가 홈 자세에서 {from_home}°",
            n + 1,
            index + 1
        );
    }
    assert_eq!(
        speeds_seen.into_iter().collect::<Vec<_>>(),
        [10, 20, 40, 75, 150, 300],
        "여섯 빠르기를 다 쓴다"
    );
}

/// 짐을 든 처짐은 어깨 버티기의 가장 힘든 자세(반지름 30 cm)에서 버틴다: 어깨 버티기의 자세가 설계로 바뀌면 같이
/// 바꾼다 (어깨 버티기는 tests/test_first_power_scripts.py가 설계의 IK 해와 견준다).
#[test]
fn the_sag_script_holds_the_hardest_shoulder_hold_pose() {
    let settings = settings();
    let rest = *settings.pose("rest").unwrap();
    let (name, text) = &first_power()[0];
    let shoulder = parse(name, text, &settings);
    // 어깨 버티기의 움직이기: 쉬는 자세 위, 홈, 반지름 16 ~ 30 cm 여섯, 홈, 쉬는 자세 위, 쉬는 자세
    let shoulder_poses = poses_of(&shoulder, &rest);
    assert_eq!(shoulder_poses.len(), 11, "{name}");
    let thirty = &shoulder_poses[7];
    let sag_text = std::fs::read_to_string(data().join("scripts/tuning/sag.toml")).unwrap();
    let sag = parse("sag.toml", &sag_text, &settings);
    let sag_poses = poses_of(&sag, &rest);
    assert!(
        same(&sag_poses[2], thirty),
        "sag.toml의 버티는 자세 {:?}는 어깨 버티기 30 cm {:?}와 같아야 한다",
        sag_poses[2]
            .iter()
            .map(|a| a.to_degrees())
            .collect::<Vec<_>>(),
        thirty.iter().map(|a| a.to_degrees()).collect::<Vec<_>>()
    );
    let holds: Vec<f64> = sag
        .steps
        .iter()
        .filter_map(|step| match step {
            Step::Hold(seconds) => Some(*seconds),
            _ => None,
        })
        .collect();
    assert_eq!(holds, [15.0], "버티기 하나");
}

/// 멈춤 단계에서만 Enter를 누르는 사람 (움직이거나 버티는 동안 누르면 순서가 끝난다).
#[derive(Default)]
struct Operator {
    said: Vec<String>,
    waiting: bool,
}

impl Console for Operator {
    fn say(&mut self, text: &str) {
        self.said.push(text.to_owned());
    }
    fn ask(&mut self, _question: &str) -> String {
        String::new()
    }
    fn begin_wait(&mut self, prompt: &str) {
        self.said.push(prompt.to_owned());
        self.waiting = true;
    }
    fn enter_pressed(&mut self) -> bool {
        std::mem::take(&mut self.waiting)
    }
    fn status(&mut self, _text: &str) {}
}

/// 순서를 시뮬레이션에서 실행 명령처럼 돌린다 (버티기는 2초로 줄인다). `heat`는 (서보 ID, 온도, 시뮬레이션 시간
/// [s]): 그 시간부터 그 서보가 그 온도로 읽힌다. `trials`는 실행 명령의 --trial처럼 토크를 켠 뒤 쓰고 끝나면
/// 되돌린다 (되돌린 값이 쓰기 전 값과 같은지 본다). `watch`는 박자마다 실행 루프를 본다. 끝난 상태, 끝의 목표
/// [rad], 말한 줄.
fn run_on_simulation(
    address: &str,
    settings: &Settings,
    mut script: Script,
    heat: Option<(u8, i32, f64)>,
    trials: &Trials,
    watch: &mut dyn FnMut(&RunLoop<SimBus>),
) -> (Status, Vec<f64>, Vec<String>) {
    // 시뮬레이션 서보에 맞춘다: 출발 밀어 주기와 목표 앞당김을 끈다 (실행 명령의 --sim과 같다)
    let (settings, _) = settings.simulated();
    let settings = &settings;
    script.cap_holds(2.0);
    let mut joints: Vec<&Joint> = script
        .joints
        .iter()
        .map(|name| settings.joint(name).unwrap())
        .collect();
    let gripper = settings.gripper.as_ref().filter(|_| script.uses_gripper());
    if let Some(gripper) = gripper {
        joints.push(&gripper.joint);
    }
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
    // 서버는 서보를 흉내 내므로, 팔 관절 여섯을 다 쓰는 순서는 관절 각 보정을 뺀 서보 각으로 시작한다 (실행 명령과 같다)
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
    let mut bus = SimBus::connect_at(
        address,
        std::time::Duration::from_secs_f64(DT),
        &sim,
        &start,
    )
    .unwrap();
    if let Some((id, celsius, at)) = heat {
        bus.heat(id, celsius, at).unwrap();
    }
    // 시뮬레이션은 메모리 표를 흉내 내지 않는다 (실행 명령과 같다)
    let servos: Vec<Servo> = joints
        .iter()
        .map(|joint| {
            let mut servo = Servo::from_joint(joint).unwrap();
            servo.eeprom.clear();
            servo
        })
        .collect();
    let named: Vec<(&str, u8)> = joints.iter().map(|joint| (joint.name, joint.id)).collect();
    let joints = Joints::open(bus, servos, Caps::for_loop(&settings.run_loop)).unwrap();
    let mut loop_settings = settings.run_loop;
    if let Some(gain) = trials.sag_gain {
        loop_settings.sag_gain = gain;
    }
    let mut run = RunLoop::start(joints, loop_settings, gripper).unwrap();
    // 관절 각 보정은 팔 관절 여섯을 다 쓰는 순서에만 단다 (실행 명령과 같다)
    if run.targets().len() == 6 {
        run.set_correction(settings.correction.clone(), settings.design())
            .unwrap();
    }
    let before = trial::servo_values(&mut run, &named);
    let applied = trials.apply(&mut run).unwrap();
    for servo in &trials.servos {
        let now = trial::servo_values(&mut run, &[(servo.joint, servo.id)]);
        for (register, value) in &servo.values {
            assert_eq!(
                now[servo.joint][register.name], *value,
                "{} {}",
                servo.joint, register.name
            );
        }
    }
    let mut runner = Runner::new(script, &settings.run_loop, DT);
    let mut operator = Operator::default();
    let mut tick = 0_u32;
    let status = loop {
        let now = f64::from(tick) * DT;
        run.tick(DT);
        watch(&run);
        let status = runner.tick(&mut run, &mut operator, now);
        if status != Status::Running {
            break status;
        }
        tick += 1;
        // 가장 긴 순서는 느린 움직임 재기(slow.toml, 45분쯤 = 27만 박자)다
        assert!(tick < 400_000, "끝나지 않는다: {:?}", operator.said);
    };
    assert!(
        status != Status::Done || runner.released(),
        "토크를 끄고 끝난다"
    );
    // 실행 명령처럼 순서의 trial 단계에서 쓴 것을 먼저, --trial을 뒤에 되돌린다
    if let Some(restored) = runner.restore_trials(&mut run) {
        restored.unwrap();
    }
    applied.restore(&mut run).unwrap();
    assert_eq!(
        trial::servo_values(&mut run, &named),
        before,
        "시험 값을 되돌렸다"
    );
    (status, run.targets()[..6].to_vec(), operator.said)
}

/// 이동 확인 판(limits.toml)의 시험 값: 순서 머리의 명령과 같다 (0032의 확인 판, J4 45°/s, J5 34°/s, J6 36°/s, 가속은
/// 속도 ÷ 0.5 s, 저크는 가속 ÷ 0.2 s, 빠를 때 앞당김 J1 ~ J5 0.2 s, J6 0.08 s, 15°/s 아래는 lead_s).
fn motion_check_trials() -> Vec<String> {
    let text = std::fs::read_to_string(data().join("scripts/tuning/limits.toml")).unwrap();
    // 머리의 명령 줄에서 --trial 값을 읽는다: 순서 파일과 시험이 같은 값을 본다
    let args: Vec<String> = text
        .lines()
        .take_while(|line| line.starts_with('#'))
        .flat_map(|line| line.split("--trial ").skip(1))
        .map(|part| part.split_whitespace().next().unwrap().to_owned())
        .collect();
    assert_eq!(args.len(), 12, "{args:?}");
    args
}

/// 이동 확인 판을 시뮬레이션에서 제 빠르기로 돌리면, 관절마다 목표 속도가 고른 한계를 넘지 않고 J4 ~ J6이 고른 빠르기에
/// 닿는다(시험 값이 들었다). 고른 앞당김은 이번 실행의 로봇 설정에 들고, 시뮬레이션은 앞당김을 끈다: 시뮬레이션 서보는
/// 거의 늦지 않아 앞당긴 만큼 앞서 간다 (0032의 만드는 순서 6.3).
#[test]
fn the_motion_check_keeps_each_joint_within_its_chosen_limits_on_the_simulation() {
    let (_server, address) = start_server();
    let base = settings();
    let text = std::fs::read_to_string(data().join("scripts/tuning/limits.toml")).unwrap();
    let joints = parse("limits.toml", &text, &base).joints;
    let trials = Trials::parse(&motion_check_trials(), &joints, &base).unwrap();
    let settings = trials.settings(&base).unwrap();
    let script = parse("limits.toml", &text, &settings);
    let limits = script.motion.velocity.clone();
    let mut previous: Option<Vec<f64>> = None;
    let mut fastest = [0.0f64; 6];
    let mut leads = Vec::new();
    let (status, _, said) =
        run_on_simulation(&address, &settings, script, None, &trials, &mut |run| {
            let now = run.targets()[..6].to_vec();
            if let Some(before) = &previous {
                for k in 0..6 {
                    fastest[k] = fastest[k].max((now[k] - before[k]).abs() / DT);
                }
            }
            previous = Some(now);
            if leads.is_empty() {
                leads = run.lead().iter().map(|lead| lead.fast).collect();
            }
        });
    assert_eq!(status, Status::Done, "{said:?}");
    for k in 0..6 {
        assert!(
            fastest[k] <= limits[k] * (1.0 + 1e-6),
            "J{}: {:.3}°/s > {:.3}°/s",
            k + 1,
            fastest[k].to_degrees(),
            limits[k].to_degrees()
        );
    }
    for (k, chosen) in [(3, 45.0f64), (4, 34.0), (5, 36.0)] {
        assert!((limits[k].to_degrees() - chosen).abs() < 1e-9, "J{}", k + 1);
        assert!(
            fastest[k] >= 0.99 * limits[k],
            "J{}이 고른 빠르기에 닿는다: {:.2}°/s",
            k + 1,
            fastest[k].to_degrees()
        );
    }
    // 고른 앞당김은 이번 실행의 로봇 설정에 들었고, 시뮬레이션에서는 끈다 (서보가 거의 늦지 않는다, Settings::simulated)
    let chosen: Vec<f64> = JOINT_NAMES
        .iter()
        .map(|name| {
            settings
                .run_loop
                .motion(&settings.joint(name).unwrap().limits)
                .lead
                .fast
        })
        .collect();
    assert_eq!(chosen, [0.2, 0.2, 0.2, 0.2, 0.2, 0.08]);
    assert!(leads[..6].iter().all(|&fast| fast == 0.0), "{leads:?}");
}

/// 순서들을 시뮬레이션 서버 하나에서 차례로 끝까지 돌린다. 폴더마다 시험을 나눠 같이 돌게 한다: 한 시험에서 모든
/// 순서를 차례로 돌리면 280초쯤이었다 (2026-12-02). 순서마다 걸린 시간을 찍는다 (`-- --nocapture`로 본다).
fn run_to_the_end(scripts: Vec<(String, String)>, fast: bool) {
    let scripts: Vec<(String, String)> = scripts
        .into_iter()
        .filter(|(name, _)| wanted(name))
        .collect();
    if scripts.is_empty() {
        return;
    }
    let (_server, address) = start_server();
    let base = settings();
    let rest = *base.pose("rest").unwrap();
    let none = Trials::default();
    for (name, text) in scripts {
        let started = std::time::Instant::now();
        // 이동 확인 판은 고른 한계(--trial)로 읽고 돈다
        let (settings, mut script) = if name == "limits.toml" {
            let joints = parse(&name, &text, &base).joints;
            let changed = Trials::parse(&motion_check_trials(), &joints, &base)
                .unwrap()
                .settings(&base)
                .unwrap();
            let script = parse(&name, &text, &changed);
            (changed, script)
        } else {
            (base.clone(), parse(&name, &text, &base))
        };
        // 떨림·처짐 재기, 정밀도 재기, 캘리브레이션은 길어서(느린 움직임 재기는 45분) 움직이기를 10배 빠르게 돌린다:
        // 길과 단계, 시험 값의 쓰고 되돌리기, 끝자리는 그대로 본다
        if fast {
            script.speed_up(10.0);
            // 시험 값으로 목표 앞당김을 주는 순서(앞당김 견주기)는 절반 빠르기까지만 올린다. 시험 값의 앞당김은 빠르기와
            // 상관없이 들고(0.15초까지), 시뮬레이션 서보는 거의 늦지 않아(0.02초) 서보가 목표를 그만큼 앞서 간다. 100 %
            // (J4 45°/s, 2026-12-08 로봇 설정)에서는 0.13 s × 45°/s ≈ 5.9°로 따라가기 기준 6°를 넘었다. 실물 서보는
            // 빠를 때 0.2 ~ 0.26초 늦어 이렇게 앞서지 않고, 이 순서가 실물에서 쓰는 가장 큰 빠르기도 50 %다.
            let leads = script.steps.iter().any(|step| {
                matches!(step, Step::Trial(trials) if trials.lead.is_some_and(|lead| lead > 0.0))
            });
            if leads {
                for step in &mut script.steps {
                    if let Step::Move { speed, .. } = step {
                        *speed = speed.min(0.5);
                    }
                }
            }
        }
        let pauses = script
            .steps
            .iter()
            .filter(|step| matches!(step, Step::Pause(_)))
            .count();
        // J1 ~ J3 왕복은 재는 날처럼 시험 값을 주고 돌린다
        let trials = if name == "arm.toml" {
            let args: Vec<String> = ["j2,j3:p_gain=48", "acceleration=0", "sag_gain_per_s=2"]
                .iter()
                .map(|arg| (*arg).to_owned())
                .collect();
            Trials::parse(&args, &script.joints, &settings).unwrap()
        } else if name == "limits.toml" {
            Trials::parse(&motion_check_trials(), &script.joints, &base).unwrap()
        } else {
            none.clone()
        };
        let (status, end, said) =
            run_on_simulation(&address, &settings, script, None, &trials, &mut |_| {});
        assert_eq!(status, Status::Done, "{name}: {said:?}");
        assert!(same(&end, &rest), "{name}: 쉬는 자세에서 끝난다");
        let waited = said.iter().filter(|line| line.contains("-pause] ")).count();
        assert_eq!(waited, pauses, "{name}: 멈춤마다 기다렸다");
        if name.contains("shoulder") || name.contains("sag") {
            assert!(
                said.iter().filter(|line| line.contains("닿았다")).count() == 4,
                "{name}: 그리퍼를 두 번 열고 닫았다: {said:?}"
            );
        }
        eprintln!("{name}: {:.1} s", started.elapsed().as_secs_f64());
    }
}

#[test]
fn the_first_power_scripts_run_to_the_end_on_the_simulation() {
    run_to_the_end(first_power(), false);
}

/// 순서를 이름 차례로 늘어놓고 `parts`개마다 하나씩 고른 묶음 `part`: 긴 순서 폴더를 시험 여럿으로 나눠 나란히
/// 돌린다 (한 시험이 폴더를 차례로 돌면 그 시험 하나가 nextest 전체 시간을 잡았다: 조율 142 s, 2026-12-08).
fn share(scripts: Vec<(String, String)>, part: usize, parts: usize) -> Vec<(String, String)> {
    scripts
        .into_iter()
        .enumerate()
        .filter(|(i, _)| i % parts == part)
        .map(|(_, script)| script)
        .collect()
}

#[test]
fn the_tuning_scripts_run_to_the_end_on_the_simulation_part_1() {
    run_to_the_end(share(tuning(), 0, 4), true);
}

#[test]
fn the_tuning_scripts_run_to_the_end_on_the_simulation_part_2() {
    run_to_the_end(share(tuning(), 1, 4), true);
}

#[test]
fn the_tuning_scripts_run_to_the_end_on_the_simulation_part_3() {
    run_to_the_end(share(tuning(), 2, 4), true);
}

#[test]
fn the_tuning_scripts_run_to_the_end_on_the_simulation_part_4() {
    run_to_the_end(share(tuning(), 3, 4), true);
}

#[test]
fn the_precision_script_runs_to_the_end_on_the_simulation() {
    run_to_the_end(precision(), true);
}

#[test]
fn the_calibration_script_runs_to_the_end_on_the_simulation_part_1() {
    run_to_the_end(share(calibration(), 0, 2), true);
}

#[test]
fn the_calibration_script_runs_to_the_end_on_the_simulation_part_2() {
    run_to_the_end(share(calibration(), 1, 2), true);
}

/// 어깨 버티기 도중 J2가 온도 알림 기준에 닿으면, 더 힘든 자세로 가지 않고 홈 자세로 돌아가 짐을 빼고 쉬는 자세에서
/// 토크를 끄고 끝난다 (0034). 시뮬레이션 시간 30초는 반지름 20 ~ 24 cm 자세 둘레다 (버티기는 2초로 줄였다).
#[test]
fn the_shoulder_hold_goes_back_home_when_a_servo_gets_warm() {
    let (_server, address) = start_server();
    let settings = settings();
    let rest = *settings.pose("rest").unwrap();
    let (name, text) = first_power()
        .into_iter()
        .find(|(name, _)| name.contains("shoulder"))
        .unwrap();
    let script = parse(&name, &text, &settings);
    let target = script.hot_return.unwrap();
    // 가장 힘든 자세(30 cm)로 가는 움직이기: 돌아갈 곳 앞의 마지막 움직이기
    let hardest = (0..target)
        .rev()
        .find(|&n| matches!(script.steps[n], Step::Move { .. }))
        .unwrap();
    let warm = settings.run_loop.temperature_warn as i32;
    let (status, end, said) = run_on_simulation(
        &address,
        &settings,
        script,
        Some((2, warm, 30.0)),
        &Trials::default(),
        &mut |_| {},
    );
    assert_eq!(status, Status::Done, "{said:?}");
    assert!(same(&end, &rest), "쉬는 자세에서 끝난다");
    let back = format!("{}번째 단계로 돌아간다", target + 1);
    assert!(said.iter().any(|line| line.contains(&back)), "{said:?}");
    let skipped = format!("[{}-move]", hardest + 1);
    assert!(
        !said.iter().any(|line| line.starts_with(&skipped)),
        "30 cm 자세로 가지 않는다: {said:?}"
    );
}
