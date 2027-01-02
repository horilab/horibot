//! 빠르게 고친 부딪힘 검사(horibot-collision)가 얼린 옛 셈(horibot-collision-reference)과 같은 답을 내는지
//! (build/optimization-2026-12-07/plan.md의 2.2): 같은 입력에 거리의 f32 비트, 짝, 검사한 자세 수, 길의 자리, 자세가
//! 모두 같아야 한다. 그래야 지금 거절하는 길은 새 셈도 거절하고, 지금 지나는 빠듯한 길이 새로 막히지 않는다.
//!
//! 입력은 레포의 형상 자료와 로봇 설정에, 씨앗을 고정한 무작위 자세·이동과 무작위 장면(팔 둘레의 상자, 붙인 블록,
//! 닿아도 되는 짝, 바꾼 여유, 여유 0, 처음부터 여유 안인 시작)이다. 빌드 폴더의 큰 입력(재기 2의 동작 216개, 부딪힘
//! 자세 2,777개)은 예제 `scene_bench --compare`가 본다.

use std::path::PathBuf;

use horibot_collision as new;
use horibot_collision_reference as old;
use horibot_controller::collision::robot_file;
use horibot_controller::settings::Settings;

/// 씨앗을 고정한 난수 (xorshift64*): 시험이 돌 때마다 같은 입력이다.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        items[(self.next() % items.len() as u64) as usize]
    }
}

fn data() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

/// 같은 로봇 모델 파일로 만든 새 모형과 옛 모형 (손가락은 쓸고 간 모양, 컨트롤러와 같다). 옛 셈은 한 묶음이 다른 묶음에
/// 앉는 것만 안다: 로봇 설정의 쉬는 자세는 손목이 책상(안전 평면)에 눕는 것이라, 둘 다 아래팔이 선반에 앉는 자세로 바꿔
/// 견준다.
struct Models {
    file: new::RobotFile,
    new: new::Model,
    old: old::Model,
}

fn models() -> Models {
    let (settings, _) = Settings::load_installed(
        &data().join("robot.toml"),
        &data().join("installation.toml"),
    )
    .unwrap();
    let mut file = robot_file(&settings).unwrap();
    for (name, deg) in [
        ("rest", [-55.0, 52.0, 154.0, 329.0, 17.5, 0.0_f64]),
        ("rest_above", [-55.0, 42.0, 154.0, 329.0, 0.0, 0.0]),
    ] {
        file.poses_rad
            .insert(name.to_owned(), deg.map(f64::to_radians));
    }
    let contact = file.rest_contact.as_mut().unwrap();
    contact.groups = vec!["아래팔".to_owned()];
    contact.on = Some("선반".to_owned());
    // 관절 원점의 비낌은 얼린 뒤에 더했다: 둘 다 비낌 없이 견준다 (원점의 값만 다르고 판정의 셈은 같다)
    file.shifts_m = [[0.0; 3]; 6];
    file.kinematics_hash = file.kinematics().unwrap().fingerprint();
    let mut value = serde_json::to_value(&file).unwrap();
    // 얼린 뒤에 더한 칸(관절마다 이동 한계, 원점의 비낌, 관절 각 보정의 새 몫)은 옛 모형이 모른다 (부딪힘 판정과
    // 상관없다)
    let fields = value.as_object_mut().unwrap();
    for added in ["motion", "shifts_m", "correction"] {
        fields.remove(added);
    }
    // 쉬는 자세의 받침 칸도 얼린 뒤에 더했다: 옛 꼴은 [앉는 묶음, 받침]이다
    let contact = value["rest_contact"].as_object_mut().unwrap();
    let on = contact.remove("on").unwrap();
    contact["groups"].as_array_mut().unwrap().push(on);
    let dir = data().join("collision");
    let new = file.model(&dir, new::Fingers::Swept).unwrap();
    let old = old::RobotFile::from_value(value)
        .unwrap()
        .model(&dir, old::Fingers::Swept)
        .unwrap();
    Models { file, new, old }
}

/// 짝을 견줄 꼴로: (갈래, 번호 둘).
fn contact_new(c: &Option<new::Contact>) -> Option<(u8, usize, usize)> {
    c.map(|c| match c {
        new::Contact::Parts(a, b) => (0, a, b),
        new::Contact::Plane(a, b) => (1, a, b),
    })
}

fn contact_old(c: &Option<old::Contact>) -> Option<(u8, usize, usize)> {
    c.map(|c| match c {
        old::Contact::Parts(a, b) => (0, a, b),
        old::Contact::Plane(a, b) => (1, a, b),
    })
}

fn nearest_new(n: &new::Nearest) -> (u32, Option<(u8, usize, usize)>) {
    (n.distance.to_bits(), contact_new(&n.contact))
}

fn nearest_old(n: &old::Nearest) -> (u32, Option<(u8, usize, usize)>) {
    (n.distance.to_bits(), contact_old(&n.contact))
}

fn bits6(q: &[f64; 6]) -> [u64; 6] {
    q.map(f64::to_bits)
}

/// 무작위 자세: 이름 붙은 자세 둘레(가까운 짝이 많다)와 관절 한계 안 아무 데나를 섞는다.
fn pose(rng: &mut Rng, file: &new::RobotFile) -> [f64; 6] {
    let names: Vec<&String> = file.poses_rad.keys().collect();
    let base = if rng.unit() < 0.6 {
        file.poses_rad[names[(rng.next() % names.len() as u64) as usize]]
    } else {
        std::array::from_fn(|k| rng.range(file.limits_rad[k][0], file.limits_rad[k][1]))
    };
    let spread = rng.pick(&[0.02, 0.1, 0.3, 0.8]);
    std::array::from_fn(|k| {
        let [lo, hi] = file.limits_rad[k];
        (base[k] + rng.range(-spread, spread)).clamp(lo, hi)
    })
}

/// 로봇 자신·책상·벽에서 여유 밖인 무작위 자세 (길의 시작: 시작부터 막힌 길만 보면 견줌이 얕다).
fn free_pose(rng: &mut Rng, m: &Models) -> [f64; 6] {
    for _ in 0..10_000 {
        let q = pose(rng, &m.file);
        if m.old.first_within(&q, m.old.margin()).is_none() {
            return q;
        }
    }
    panic!("여유 밖인 자세를 찾지 못했다");
}

/// 상자의 조각 하나 (꼭짓점 여덟).
fn cube(center: [f64; 3], half: [f64; 3]) -> Vec<[f64; 3]> {
    let mut out = Vec::with_capacity(8);
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                out.push([
                    center[0] + sx * half[0],
                    center[1] + sy * half[1],
                    center[2] + sz * half[2],
                ]);
            }
        }
    }
    out
}

/// 같은 장면 둘 (새, 옛)과 같은 규칙 둘: 팔(`at` 자세의 손목) 둘레의 상자, 가끔 붙인 블록.
fn scene(
    rng: &mut Rng,
    m: &Models,
    at: &[f64; 6],
) -> (new::Scene, old::Scene, new::Rules, old::Rules) {
    let (_, wrist) = m.new.link_pose(at, 6);
    let mut ns = new::Scene::default();
    let mut os = old::Scene::default();
    let count = 1 + (rng.next() % 4) as usize;
    let mut names = Vec::new();
    for o in 0..count {
        let center = std::array::from_fn(|k| wrist[k] + rng.range(-90.0, 90.0));
        let half = std::array::from_fn(|_| rng.range(4.0, 30.0));
        let margin = rng.pick(&[0.0, 2.0, 3.0, 5.0]);
        let group = (rng.unit() < 0.3).then_some("묶음");
        let name = format!("상자 {o}");
        let pieces = vec![cube(center, half)];
        ns.add_object(&name, group, margin, &pieces).unwrap();
        os.add_object(&name, group, margin, &pieces).unwrap();
        names.push(name);
    }
    let attached = rng.unit() < 0.4;
    if attached {
        // 손끝 둘레의 블록 (링크 6 좌표계)
        let pieces = vec![cube([0.0, 0.0, rng.range(80.0, 140.0)], [12.5, 37.5, 9.0])];
        ns.attach("든 블록", None, 0.0, &pieces).unwrap();
        os.attach("든 블록", None, 0.0, &pieces).unwrap();
    }
    let mut nr = new::Rules::default();
    let mut or = old::Rules::default();
    if rng.unit() < 0.4 {
        let target = names[(rng.next() % names.len() as u64) as usize].clone();
        nr.touch.push((
            new::ArmSide::Fingers,
            new::OtherSide::Object(target.clone()),
        ));
        or.touch
            .push((old::ArmSide::Fingers, old::OtherSide::Object(target)));
    }
    if attached && rng.unit() < 0.5 {
        nr.touch.push((
            new::ArmSide::Attached("든 블록".to_owned()),
            new::OtherSide::Plane("책상".to_owned()),
        ));
        or.touch.push((
            old::ArmSide::Attached("든 블록".to_owned()),
            old::OtherSide::Plane("책상".to_owned()),
        ));
    }
    if rng.unit() < 0.3 {
        let margin = rng.pick(&[0.0f32, 1.0, 8.0]);
        nr.margins.push(("묶음".to_owned(), margin));
        or.margins.push(("묶음".to_owned(), margin));
    }
    (ns, os, nr, or)
}

fn clearance_key(c: &new::Clearance) -> (u32, u32, String, String, String, u32) {
    (
        c.slack.to_bits(),
        c.distance.to_bits(),
        c.what.clone(),
        c.arm.clone(),
        c.other.clone(),
        c.margin.to_bits(),
    )
}

fn clearance_key_old(c: &old::Clearance) -> (u32, u32, String, String, String, u32) {
    (
        c.slack.to_bits(),
        c.distance.to_bits(),
        c.what.clone(),
        c.arm.clone(),
        c.other.clone(),
        c.margin.to_bits(),
    )
}

type ReportKey = (
    bool,
    usize,
    (u32, u32, String, String, String, u32),
    u64,
    [u64; 6],
);

fn report_new(r: Result<new::PathReport, Box<new::PathReport>>) -> ReportKey {
    let (ok, r) = match r {
        Ok(r) => (true, r),
        Err(r) => (false, *r),
    };
    (
        ok,
        r.samples,
        clearance_key(&r.tightest),
        r.at.to_bits(),
        bits6(&r.q),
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
        clearance_key_old(&r.tightest),
        r.at.to_bits(),
        bits6(&r.q),
    )
}

#[test]
fn a_pose_gives_the_same_nearest_and_first_contact() {
    let m = models();
    let mut rng = Rng(0x5eed_0001);
    let margin = m.new.margin();
    for n in 0..3000 {
        let q = pose(&mut rng, &m.file);
        let window = rng.pick(&[new::WINDOW_MM, 5.0, 60.0]);
        assert_eq!(
            nearest_new(&m.new.nearest(&q, window)),
            nearest_old(&m.old.nearest(&q, window)),
            "{n}: nearest {q:?}"
        );
        assert_eq!(
            m.new.first_within(&q, margin).map(|x| nearest_new(&x)),
            m.old.first_within(&q, margin).map(|x| nearest_old(&x)),
            "{n}: first_within {q:?}"
        );
        let mut a: Vec<_> = m
            .new
            .all_within(&q, 10.0)
            .into_iter()
            .map(|(c, d)| (contact_new(&Some(c)), d.to_bits()))
            .collect();
        let mut b: Vec<_> = m
            .old
            .all_within(&q, 10.0)
            .into_iter()
            .map(|(c, d)| (contact_old(&Some(c)), d.to_bits()))
            .collect();
        a.sort();
        b.sort();
        assert_eq!(a, b, "{n}: all_within {q:?}");
    }
}

#[test]
fn a_joint_move_gives_the_same_report() {
    let m = models();
    let mut rng = Rng(0x5eed_0002);
    let (mut passed, mut blocked) = (0, 0);
    for n in 0..250 {
        let from = free_pose(&mut rng, &m);
        let to = if rng.unit() < 0.5 {
            pose(&mut rng, &m.file)
        } else {
            let spread = rng.pick(&[0.05, 0.3]);
            std::array::from_fn(|k| from[k] + rng.range(-spread, spread))
        };
        let a = match m.new.check_move(&from, &to) {
            Ok(r) => (true, r.samples, nearest_new(&r.nearest), 0u64, [0u64; 6]),
            Err(b) => (
                false,
                0,
                nearest_new(&b.nearest),
                b.fraction.to_bits(),
                bits6(&b.q),
            ),
        };
        let b = match m.old.check_move(&from, &to) {
            Ok(r) => (true, r.samples, nearest_old(&r.nearest), 0u64, [0u64; 6]),
            Err(b) => (
                false,
                0,
                nearest_old(&b.nearest),
                b.fraction.to_bits(),
                bits6(&b.q),
            ),
        };
        if a.0 {
            passed += 1;
        } else {
            blocked += 1;
        }
        assert_eq!(a, b, "{n}: {from:?} → {to:?}");
        // 토막 둘로 나눠 앞 토막의 마지막 짝을 넘긴 것도 토막마다 옛 셈과 같다 (컨트롤러의 직선 계획 검사)
        let mid: [f64; 6] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * 0.4);
        let (first, hint) = m.new.check_move_after(&from, &mid, None);
        let (second, _) = m.new.check_move_after(&mid, &to, hint);
        for (piece, (a, b)) in [(first, (from, mid)), (second, (mid, to))]
            .into_iter()
            .enumerate()
        {
            let a = match a {
                Ok(r) => (true, r.samples, nearest_new(&r.nearest), 0u64, [0u64; 6]),
                Err(x) => (
                    false,
                    0,
                    nearest_new(&x.nearest),
                    x.fraction.to_bits(),
                    bits6(&x.q),
                ),
            };
            let b = match m.old.check_move(&b.0, &b.1) {
                Ok(r) => (true, r.samples, nearest_old(&r.nearest), 0u64, [0u64; 6]),
                Err(x) => (
                    false,
                    0,
                    nearest_old(&x.nearest),
                    x.fraction.to_bits(),
                    bits6(&x.q),
                ),
            };
            assert_eq!(a, b, "{n}: 토막 {piece}");
        }
    }
    eprintln!("지남 {passed}, 막힘 {blocked}");
    assert!(passed >= 50 && blocked >= 50, "{passed} {blocked}");
}

#[test]
fn a_scene_path_gives_the_same_report() {
    // own은 쓸고 간 손가락, grip은 그 길의 폭 (로봇 모듈의 이동과 같은 짝)
    let own = models();
    let grips: Vec<(new::Model, old::Model)> = [0.0, 10.0, 18.0]
        .iter()
        .map(|&w| {
            (
                own.new.with_fingers(new::Fingers::At(w)).unwrap(),
                own.old.with_fingers(old::Fingers::At(w)).unwrap(),
            )
        })
        .collect();
    let mut rng = Rng(0x5eed_0003);
    let (mut passed, mut blocked, mut held) = (0, 0, 0);
    for n in 0..300 {
        let grip = &grips[(rng.next() % grips.len() as u64) as usize];
        let from = free_pose(&mut rng, &own);
        let corners = 1 + (rng.next() % 3) as usize;
        let mut through = Vec::new();
        let mut last = from;
        for _ in 0..corners {
            let spread = rng.pick(&[0.02, 0.1, 0.4]);
            let next: [f64; 6] = std::array::from_fn(|k| last[k] + rng.range(-spread, spread));
            through.push(next);
            last = next;
        }
        // 시작에서 겹치지 않는 장면 (여유 안은 된다: 처음부터 여유 안인 짝의 규칙도 견준다)
        let (ns, os, nr, or) = loop {
            let made = scene(&mut rng, &own, &from);
            let start = old::SceneCheck {
                own: &own.old,
                grip: &grips[0].1,
                scene: &made.1,
                rules: &made.3,
            }
            .clearance(&from, old::WINDOW_MM);
            if start.distance > 0.0 {
                break made;
            }
        };
        let new_check = new::SceneCheck {
            own: &own.new,
            grip: &grip.0,
            scene: &ns,
            rules: &nr,
        };
        let old_check = old::SceneCheck {
            own: &own.old,
            grip: &grip.1,
            scene: &os,
            rules: &or,
        };
        let report = report_new(new_check.polyline(&from, &through));
        assert_eq!(
            report,
            report_old(old_check.polyline(&from, &through)),
            "{n}: polyline {from:?} → {through:?}"
        );
        if report.0 {
            passed += 1;
        } else {
            blocked += 1;
        }
        held += usize::from(!ns.attached.is_empty());
        for q in [from, last] {
            assert_eq!(
                clearance_key(&new_check.clearance(&q, new::WINDOW_MM)),
                clearance_key_old(&old_check.clearance(&q, old::WINDOW_MM)),
                "{n}: clearance {q:?}"
            );
        }
    }
    // 지나는 길, 막히는 길, 블록을 든 길을 고루 견줬다 (입력이 한쪽으로 쏠리면 견줌이 뜻을 잃는다)
    eprintln!("지남 {passed}, 막힘 {blocked}, 블록을 듦 {held}");
    assert!(
        passed >= 30 && blocked >= 30 && held >= 30,
        "{passed} {blocked} {held}"
    );
}
