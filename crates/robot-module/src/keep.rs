//! 든 물체의 방향 조건 (docs/decisions/0055-robot-module-paths.md의 2): 길을 따라 축 하나와 방향 하나 사이의 각을
//! 잰다.
//!
//! - 셈: 보정 기구학([`Kinematics::link_frames`], 축 기울기 포함)으로 링크 6의 회전을 내고, 링크 6에서 본 축을 돌려
//!   베이스 좌표계의 방향과 견준다. 부딪힘 검사가 부품과 붙인 물체를 놓는 기구학과 같다.
//! - 길을 따라 잴 때는 토막마다 관절이 돈 각의 합이 [`STEP_RAD`]를 넘지 않게 나눈다. 관절 하나가 δ 돌면 그 뒤의
//!   어떤 방향도 δ보다 더 돌지 않으므로, 잰 자세 사이에서 더 기울 수 있는 몫은 걸음의 절반 안이다.
//! - 손목 무리 ([`Family`]): 설계 기구학에서 J2 ~ J4 축은 나란하고 J1 축은 위를 향해, 축의 기울기는 J1(방향이 J1 축과
//!   나란할 때)과 J2·J3(J2+J3+J4를 둘 때)으로 바뀌지 않는다. 길 찾기는 표본을 무리 안에서 뽑는다. 무리가 두는 값은
//!   시작과 끝 사이를 곧게 잇는 값이다: 보정 기구학으로 푼 두 자세는 J5와 J2+J3+J4가 조금씩 달라 꼭 같은 값이 드물다.
//!   이 꼴도 두 자세를 섞으면 그대로라, 곧은 토막과 지름길이 무리를 벗어나지 않는다.

use std::f64::consts::PI;

use horibot_kinematics::{Kinematics, Mat3, Vec3};

/// 길을 따라 잴 때 자세 사이에 관절이 도는 각의 합 [rad] (0.2°): 그 사이에서 더 기울 수 있는 몫은 0.1° 안이다
pub const STEP_RAD: f64 = 0.2 * PI / 180.0;
/// 무리 안의 표본에서 J4가 한계 밖이면 다시 뽑는 횟수
const SAMPLE_TRIES: usize = 100;

/// 방향 조건 하나: 링크 6에서 본 축과 베이스 좌표계의 방향.
#[derive(Debug, Clone)]
pub struct Upright {
    kinematics: Kinematics,
    /// 링크 6 좌표계에서 본 축 (단위)
    axis: Vec3,
    /// 베이스 좌표계에서 본 방향 (단위)
    toward: Vec3,
    /// 받는 각 [rad]
    max: f64,
    /// 받는 각 [°] (받은 값 그대로, 답에 쓴다)
    max_deg: f64,
}

/// 길에서 가장 기운 곳.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Leaning {
    /// 기운 각 [rad]
    pub angle: f64,
    /// 그 자세 [rad]
    pub q: [f64; 6],
    /// 길의 몫: 0(시작) ~ 1(끝). 장면 검사(`PathReport::at`)와 같이 관절마다의 무게로 잰다
    pub at: f64,
}

/// 손목 무리 (0055의 2의 표): 무리 안의 자세는 설계 기구학에서 축의 기울기가 같고, 두 자세를 섞어도 무리 안이다.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// 도구 축: 축이 J6 축과 나란하다. J5와 J2+J3+J4를 두고 J1, J2, J3, J6이 자유다
    ToolAxis,
    /// 눕힌 도구: J5 축이 방향과 나란하다. J6과 J2+J3+J4를 두고 J1, J2, J3, J5가 자유다
    Lying,
    /// 손목 고정: J5, J6, J2+J3+J4를 두고 J1, J2, J3이 자유다
    Wrist,
}

fn dot(a: &Vec3, b: &Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: &Vec3, b: &Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn turn(m: &Mat3, v: &Vec3) -> Vec3 {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// 단위 벡터. 0이거나 수가 아니면 없다.
fn unit(v: Vec3) -> Option<Vec3> {
    let length = dot(&v, &v).sqrt();
    (length.is_finite() && length > 1e-12).then(|| v.map(|c| c / length))
}

/// 두 단위 벡터 사이의 각 [rad] (작은 각에서도 정확하다).
fn between(a: &Vec3, b: &Vec3) -> f64 {
    let c = cross(a, b);
    dot(&c, &c).sqrt().atan2(dot(a, b))
}

/// 두 직선(단위 벡터) 사이의 각 [rad]: 0 ~ π/2.
fn line_angle(a: &Vec3, b: &Vec3) -> f64 {
    let angle = between(a, b);
    angle.min(PI - angle)
}

/// 곧은 토막을 나누는 수: 관절이 돈 각의 합이 [`STEP_RAD`]를 넘지 않게.
fn pieces(a: &[f64; 6], b: &[f64; 6]) -> usize {
    let turned: f64 = (0..6).map(|k| (b[k] - a[k]).abs()).sum();
    ((turned / STEP_RAD).ceil() as usize).max(1)
}

fn lerp(a: &[f64; 6], b: &[f64; 6], u: f64) -> [f64; 6] {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * u)
}

impl Upright {
    /// `axis`는 링크 6 좌표계, `toward`는 베이스 좌표계의 0이 아닌 벡터다. `max_deg`는 0 초과 180 이하.
    pub fn new(
        kinematics: Kinematics,
        axis: Vec3,
        toward: Vec3,
        max_deg: f64,
    ) -> Result<Self, String> {
        let axis = unit(axis).ok_or(format!("방향 조건의 축이 0이거나 수가 아니다: {axis:?}"))?;
        let toward = unit(toward).ok_or(format!(
            "방향 조건의 방향이 0이거나 수가 아니다: {toward:?}"
        ))?;
        if !(max_deg.is_finite() && max_deg > 0.0 && max_deg <= 180.0) {
            return Err(format!("방향 조건의 각은 0 초과 180 이하의 °다: {max_deg}"));
        }
        Ok(Self {
            kinematics,
            axis,
            toward,
            max: max_deg.to_radians(),
            max_deg,
        })
    }

    /// 받는 각 [rad].
    pub fn max(&self) -> f64 {
        self.max
    }

    /// 받는 각 [°] (받은 값 그대로).
    pub fn max_deg(&self) -> f64 {
        self.max_deg
    }

    /// 자세 하나에서 축과 방향 사이의 각 [rad].
    pub fn angle(&self, q: &[f64; 6]) -> f64 {
        let link6 = self.kinematics.link_frames(q)[5].rotation;
        between(&turn(&link6, &self.axis), &self.toward)
    }

    /// 길(꼭짓점, 시작 포함, 하나 이상)을 따라 잰 가장 기운 곳 (같으면 앞). `reach`는 길의 몫을 재는 관절마다의
    /// 무게다 (장면 검사의 것을 주면 막힌 곳의 `at`과 같은 잣대).
    pub fn measure(&self, corners: &[[f64; 6]], reach: &[f32; 6]) -> Leaning {
        let first = corners.first().copied().unwrap_or([0.0; 6]);
        let mut worst = Leaning {
            angle: self.angle(&first),
            q: first,
            at: 0.0,
        };
        let length = |a: &[f64; 6], b: &[f64; 6]| -> f64 {
            (0..6)
                .map(|k| f64::from(reach[k]) * (b[k] - a[k]).abs())
                .sum()
        };
        let total: f64 = corners.windows(2).map(|w| length(&w[0], &w[1])).sum();
        let mut before = 0.0;
        for w in corners.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            let n = pieces(a, b);
            let here = length(a, b);
            for k in 1..=n {
                let u = k as f64 / n as f64;
                let q = lerp(a, b, u);
                let angle = self.angle(&q);
                if angle > worst.angle {
                    worst = Leaning {
                        angle,
                        q,
                        at: if total > 0.0 {
                            (before + here * u) / total
                        } else {
                            0.0
                        },
                    };
                }
            }
            before += here;
        }
        worst
    }

    /// 곧은 토막이 조건을 지키는가 (처음 넘는 자세에서 멈춘다).
    pub fn segment_ok(&self, a: &[f64; 6], b: &[f64; 6]) -> bool {
        let n = pieces(a, b);
        (0..=n).all(|k| self.angle(&lerp(a, b, k as f64 / n as f64)) <= self.max)
    }

    /// 길 찾기가 표본을 뽑을 무리. 무리마다 자유인 관절이 더할 수 있는 기울기가 남는 몫(받는 각 − 시작·끝 가운데 큰
    /// 기울기) 안일 때 쓴다:
    ///
    /// - J1은 방향과 J1 축 사이 각의 두 배까지 기울기를 바꾼다. 이것이 남는 몫을 넘으면 무리로 찾지 않는다 (없다).
    /// - 도구 축: 축이 J6 축과 이루는 각 γ의 두 배까지 (J6이 축을 그만한 원뿔로 돌린다).
    /// - 눕힌 도구: J5 축이 방향과 이루는 각 ε(시작과 끝 가운데 큰 것)의 두 배까지.
    /// - 손목 고정: 늘 쓴다.
    ///
    /// 보정 기구학의 몫(축 기울기)은 길 찾기가 토막마다 재어 거른다 ([`Upright::segment_ok`]).
    pub fn family(&self, start: &[f64; 6], goal: &[f64; 6]) -> Option<Family> {
        let room = self.max - self.angle(start).max(self.angle(goal));
        let axes = self.kinematics.axes();
        let j1 = turn(&self.kinematics.link_frames(start)[0].rotation, &axes[0]);
        if 2.0 * line_angle(&j1, &self.toward) > room {
            return None;
        }
        if 2.0 * line_angle(&self.axis, &axes[5]) <= room {
            return Some(Family::ToolAxis);
        }
        let j5 = |q: &[f64; 6]| {
            let axis = turn(&self.kinematics.link_frames(q)[4].rotation, &axes[4]);
            line_angle(&axis, &self.toward)
        };
        if 2.0 * j5(start).max(j5(goal)) <= room {
            return Some(Family::Lying);
        }
        Some(Family::Wrist)
    }
}

impl Family {
    /// 무리 안의 자세 하나: 무리가 두는 값(J5, J6, J2+J3+J4 가운데)은 `start`와 `goal` 사이를 곧게 잇는 값에서, 자유인
    /// 관절은 한계 안에서 고르게 뽑는다 (`unit`은 [0, 1)의 마구 수). J4는 J2+J3+J4에서 나오고, 한계 밖이면 다시
    /// 뽑는다. [`SAMPLE_TRIES`]번 안에 못 뽑으면 없다.
    pub fn sample(
        self,
        start: &[f64; 6],
        goal: &[f64; 6],
        limits: &[[f64; 2]; 6],
        mut unit: impl FnMut() -> f64,
    ) -> Option<[f64; 6]> {
        let sum = |q: &[f64; 6]| q[1] + q[2] + q[3];
        for _ in 0..SAMPLE_TRIES {
            let t = unit();
            let mut free = |k: usize| limits[k][0] + (limits[k][1] - limits[k][0]) * unit();
            let (q1, q2, q3) = (free(0), free(1), free(2));
            let q5 = match self {
                Family::Lying => free(4),
                _ => start[4] + (goal[4] - start[4]) * t,
            };
            let q6 = match self {
                Family::ToolAxis => free(5),
                _ => start[5] + (goal[5] - start[5]) * t,
            };
            let q4 = sum(start) + (sum(goal) - sum(start)) * t - q2 - q3;
            if q4 >= limits[3][0] && q4 <= limits[3][1] {
                return Some([q1, q2, q3, q4, q5, q6]);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 지금 팔과 같은 꼴의 기구학 (path.rs 시험과 같다)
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

    /// 축마다 0.3° 안팎의 기울기 (보정 결과의 크기)
    fn tilts() -> [Vec3; 6] {
        let r = |x: f64, y: f64, z: f64| [x.to_radians(), y.to_radians(), z.to_radians()];
        [
            r(0.2, -0.1, 0.0),
            r(0.3, 0.0, 0.1),
            r(-0.2, 0.0, 0.3),
            r(-0.1, 0.0, 0.27),
            r(0.25, 0.2, 0.0),
            r(0.1, 0.0, -0.2),
        ]
    }

    fn tilted_arm() -> Kinematics {
        arm().with_tilts(tilts()).expect("기운 팔")
    }

    /// 기운 팔에서 무리 안의 기울기가 바뀔 수 있는 상한 [°]: 기울기 τ를 하나 끼울 때마다 회전이 τ보다 더 바뀌지
    /// 않으므로, 어느 자세든 축은 설계 기구학의 축에서 Στ 안이고 두 자세 사이는 2Στ 안이다.
    fn tilt_bound_deg() -> f64 {
        2.0 * tilts()
            .iter()
            .map(|t| dot(t, t).sqrt().to_degrees())
            .sum::<f64>()
    }

    const UP: Vec3 = [0.0, 0.0, 1.0];
    /// 링크 6에서 본 도구 축 (플랜지 z): 이 팔에서는 J6 축(y)이다
    const TOOL_AXIS: Vec3 = [0.0, 1.0, 0.0];
    /// 링크 6에서 본 플랜지 x: 끝 물기에서 블록 윗면 법선
    const FLANGE_X: Vec3 = [0.0, 0.0, 1.0];

    fn limits() -> [[f64; 2]; 6] {
        let r = |d: f64| d.to_radians();
        [
            [r(-170.0), r(170.0)],
            [r(-90.0), r(90.0)],
            [r(0.0), r(150.0)],
            [r(-270.0), r(270.0)],
            [r(-170.0), r(170.0)],
            [r(-170.0), r(170.0)],
        ]
    }

    /// 도구가 아래를 보는 자세 (홈 잡기): J5 = 90°, J2+J3+J4 = −90°
    fn groove(j1: f64, j2: f64, j3: f64, j6: f64) -> [f64; 6] {
        let r = f64::to_radians;
        [r(j1), r(j2), r(j3), r(-90.0 - j2 - j3), r(90.0), r(j6)]
    }

    /// 끝 물기 자세: J2+J3+J4 = 0°, J6 = 0° (플랜지 x가 위)
    fn pinch(j1: f64, j2: f64, j3: f64, j5: f64) -> [f64; 6] {
        let r = f64::to_radians;
        [r(j1), r(j2), r(j3), r(-j2 - j3), r(j5), 0.0]
    }

    /// 가짜 마구 수 (SplitMix64의 위쪽 53비트)
    fn units(seed: u64) -> impl FnMut() -> f64 {
        let mut state = seed;
        move || {
            state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    #[test]
    fn the_angle_is_zero_when_the_axis_points_the_way() {
        let tool_down = Upright::new(arm(), TOOL_AXIS, [0.0, 0.0, -1.0], 4.0).expect("조건");
        let q = groove(10.0, 30.0, 60.0, 0.0);
        assert!(tool_down.angle(&q).to_degrees() < 1e-9);
        // J4만 20° 돌리면 도구 축이 20° 기운다
        let mut tipped = q;
        tipped[3] += 20f64.to_radians();
        assert!((tool_down.angle(&tipped).to_degrees() - 20.0).abs() < 1e-9);
        // 링크 6의 축 방향만 보고 길이는 상관없다
        let long = Upright::new(arm(), [0.0, 5.0, 0.0], [0.0, 0.0, -3.0], 4.0).expect("조건");
        assert!((long.angle(&tipped) - tool_down.angle(&tipped)).abs() < 1e-12);
    }

    #[test]
    fn wrong_conditions_are_refused() {
        assert!(Upright::new(arm(), [0.0; 3], UP, 4.0).is_err());
        assert!(Upright::new(arm(), UP, [f64::NAN, 0.0, 1.0], 4.0).is_err());
        for max in [0.0, -1.0, 181.0, f64::INFINITY] {
            assert!(Upright::new(arm(), UP, UP, max).is_err(), "{max}");
        }
        assert!(Upright::new(arm(), UP, UP, 180.0).is_ok());
    }

    /// 무리 안의 자세는 설계 기구학에서 기울기가 같다 (2026-12-08 로봇 모델로 잰 0.000°와 같은 성질). 축이 기운
    /// 팔에서는 [`tilt_bound_deg`] 안에서 바뀐다.
    #[test]
    fn a_family_keeps_the_tilt() {
        let cases = [
            (Family::ToolAxis, TOOL_AXIS, groove(0.0, 20.0, 70.0, 0.0)),
            (Family::Lying, FLANGE_X, pinch(0.0, 20.0, 70.0, 0.0)),
            (
                Family::Wrist,
                [0.3, 0.5, 0.8],
                groove(0.0, 20.0, 70.0, 30.0),
            ),
        ];
        for (family, axis, base) in cases {
            for (kinematics, bound) in [(arm(), 1e-9), (tilted_arm(), tilt_bound_deg())] {
                let keep = Upright::new(kinematics, axis, UP, 180.0).expect("조건");
                let first = keep.angle(&base).to_degrees();
                let mut unit = units(7);
                let mut spread = 0.0f64;
                for _ in 0..500 {
                    let q = family
                        .sample(&base, &base, &limits(), &mut unit)
                        .expect("무리 안의 표본");
                    spread = spread.max((keep.angle(&q).to_degrees() - first).abs());
                }
                assert!(spread < bound, "{family:?}: {spread}°");
            }
        }
    }

    #[test]
    fn samples_mix_the_held_values_and_keep_joint_limits() {
        let start = groove(-30.0, 10.0, 80.0, 0.0);
        let mut goal = groove(40.0, 30.0, 60.0, 0.0);
        goal[4] += 2f64.to_radians();
        let sum = |q: &[f64; 6]| q[1] + q[2] + q[3];
        let mut unit = units(3);
        for _ in 0..200 {
            let q = Family::Wrist
                .sample(&start, &goal, &limits(), &mut unit)
                .expect("표본");
            // J5와 J2+J3+J4는 같은 t로 시작과 끝 사이에 있다
            let t = (q[4] - start[4]) / (goal[4] - start[4]);
            assert!((-1e-12..=1.0 + 1e-12).contains(&t));
            assert!((sum(&q) - (sum(&start) + (sum(&goal) - sum(&start)) * t)).abs() < 1e-9);
            assert_eq!(q[5], start[5]);
            assert!(
                q.iter()
                    .zip(limits())
                    .all(|(v, [lo, hi])| *v >= lo && *v <= hi)
            );
        }
    }

    #[test]
    fn the_measure_finds_the_most_tilted_place() {
        let keep = Upright::new(arm(), TOOL_AXIS, [0.0, 0.0, -1.0], 4.0).expect("조건");
        let a = groove(0.0, 20.0, 70.0, 0.0);
        let mut b = a;
        b[3] += 10f64.to_radians();
        let reach = [1.0f32; 6];
        // a → b → a: 가운데 꼭짓점에서 10°, 길의 절반
        let worst = keep.measure(&[a, b, a], &reach);
        assert!((worst.angle.to_degrees() - 10.0).abs() < 1e-9, "{worst:?}");
        assert!((worst.at - 0.5).abs() < 1e-9);
        assert!(worst.q.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12));
        // 자세 하나
        let still = keep.measure(&[a], &reach);
        assert_eq!((still.at, still.q), (0.0, a));
        assert!(!keep.segment_ok(&a, &b));
        let mut small = a;
        small[3] += 3f64.to_radians();
        assert!(keep.segment_ok(&a, &small));
    }

    #[test]
    fn the_family_follows_the_axis_and_the_wrist() {
        let r = f64::to_radians;
        // 홈 잡기: 도구 축
        let tool = Upright::new(arm(), TOOL_AXIS, [0.0, 0.0, -1.0], 4.0).expect("조건");
        let (a, b) = (
            groove(-30.0, 10.0, 80.0, 0.0),
            groove(40.0, 30.0, 60.0, 0.0),
        );
        assert_eq!(tool.family(&a, &b), Some(Family::ToolAxis));
        // 끝 물기: 플랜지 x가 위이고 J5 축이 수직
        let lying = Upright::new(arm(), FLANGE_X, UP, 4.0).expect("조건");
        let (c, d) = (
            pinch(-30.0, 10.0, 80.0, 20.0),
            pinch(40.0, 30.0, 60.0, -50.0),
        );
        assert_eq!(lying.family(&c, &d), Some(Family::Lying));
        // J4를 3° 돌리면 J5 축과 블록 윗면이 같이 3° 기운다. 남는 몫이 1°라 J5를 풀면(6°까지) 넘을 수 있어 손목 고정이다
        let mut e = d;
        e[3] += r(3.0);
        assert!((lying.angle(&e).to_degrees() - 3.0).abs() < 1e-9);
        assert_eq!(lying.family(&c, &e), Some(Family::Wrist));
        // 방향이 옆이면 J1이 기울기를 바꾸므로 무리로 찾지 않는다
        let side = Upright::new(arm(), TOOL_AXIS, [1.0, 0.0, 0.0], 180.0).expect("조건");
        assert_eq!(side.family(&a, &b), None);
    }
}
