//! 팔의 기구학 (docs/decisions/0033-planning-and-simulation.md의 만드는 순서 2): 정기구학과 닫힌 해 IK.
//!
//! 로봇 기술은 설계(`horibot_design.robot`)와 같다: 영점 자세에서 모든 링크 좌표계가 베이스와 같은 방향이고,
//! 관절마다 부모 좌표계에서 본 원점과 축이 있다. 정기구학은 원점으로 옮기고 축으로 돌리기를 관절마다 거듭한
//! 뒤 플랜지(J6 좌표계에서 본 회전과 위치)를 붙인다. 단위는 m와 rad다.
//!
//! IK는 이 팔의 꼴(UR형)만 푼다: J1 z, J2·J3·J4 y(나란함), J5 z, J6 y. J6의 원점은 J5 축 위여야 하고(옆으로
//! 비키면 J1의 식이 바뀐다), J3과 J4의 원점은 x가 0이어야 한다 (평면 두 링크). 해는 최대 8개다: J1 둘(어깨
//! 왼쪽·오른쪽) × J5 둘(손목 위·아래) × J3 둘(팔꿈치 위·아래). 각은 -π~π로 내고, 관절 한계는 보지 않는다.
//! 맞는지는 설계의 EAIK와 많은 자세로 견준다 (컨트롤러의 `tests/ik_eaik.rs`).
//!
//! 컨트롤러와 로봇 모듈이 같이 쓰려고 컨트롤러에서 떼어 낸 크레이트다 (docs/decisions/0046-software-foundation.md의
//! 7): 로봇 모듈이 같은 모델로 계산하고 같은 지문으로 견준다.

use std::f64::consts::{PI, TAU};

use sha2::{Digest, Sha256};

pub mod precise;
pub mod statics;

/// 글의 짧은 지문: 줄바꿈을 LF로 맞춘 글의 SHA-256 앞 8자리. 로봇 모델, 설치 설정의 지문이 이 꼴이다 (0044의 4,
/// 0047의 7).
pub fn short_hash(text: &str) -> String {
    let digest = Sha256::digest(text.replace("\r\n", "\n").as_bytes());
    digest.iter().take(4).map(|b| format!("{b:02x}")).collect()
}

pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];

const X: Vec3 = [1.0, 0.0, 0.0];
const Y: Vec3 = [0.0, 1.0, 0.0];
const Z: Vec3 = [0.0, 0.0, 1.0];
const IDENTITY: Mat3 = [X, Y, Z];
/// 이 IK가 푸는 축 배치 (J1~J6)
const AXES: [Vec3; 6] = [Z, Y, Y, Y, Z, Y];
/// 구조를 볼 때와 특이 자세를 가를 때의 허용 차이
const EPS: f64 = 1e-9;

/// 플랜지 자세: 베이스에서 본 회전과 위치 [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub rotation: Mat3,
    pub position: Vec3,
}

/// 회전 행렬 → 단위 사원수 [x, y, z, w] (w ≥ 0으로 맞춘다). API의 자세(`quat_xyzw`)에 쓴다.
pub fn quaternion(m: &Mat3) -> [f64; 4] {
    let trace = m[0][0] + m[1][1] + m[2][2];
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        ]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        [
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        ]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        [
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        ]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        [
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
            (m[1][0] - m[0][1]) / s,
        ]
    };
    let size = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    let sign = if q[3] < 0.0 { -1.0 } else { 1.0 };
    q.map(|v| sign * v / size)
}

/// 단위 사원수 [x, y, z, w] → 회전 행렬. 크기가 1이 아니면 맞춘다. 크기가 0이거나 수가 아니면 없다.
pub fn rotation(q: [f64; 4]) -> Option<Mat3> {
    let size = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !(size.is_finite() && size > 1e-9) {
        return None;
    }
    let [x, y, z, w] = q.map(|v| v / size);
    Some([
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ])
}

/// 팔의 기구학 값.
#[derive(Debug, Clone, PartialEq)]
pub struct Kinematics {
    /// 관절마다 부모 좌표계에서 본 설계 원점 [m]
    design_origins: [Vec3; 6],
    /// 관절마다 원점이 설계에서 비낀 만큼 [m] (보정 결과, 0049의 5): 부모 좌표계에서 본 옮김. 설계 값은 모두 0이다
    shifts: [Vec3; 6],
    /// 실제 원점 [m]: 설계 원점 + 비낌
    origins: [Vec3; 6],
    /// 관절마다 축의 작은 기울기: 부모 좌표계에서 본 회전 벡터 [rad] (보정 결과, 0049의 5). 관절의 원점으로 옮긴
    /// 뒤 이만큼 돌리고 관절 축으로 돈다: 그 링크부터 끝까지가 같이 기운다. 설계 값은 모두 0이다
    tilts: [Vec3; 6],
    /// `tilts`의 회전 (기울기가 없으면 단위 행렬)
    tilt_rotations: [Mat3; 6],
    /// 플랜지: J6 좌표계에서 본 회전과 위치 [m]
    flange_rotation: Mat3,
    flange_position: Vec3,
    /// 지금 단 도구의 끝점(TCP): 플랜지 좌표계에서 본 위치 [m] (0044의 4: 로봇 모델 한 곳). 없으면 플랜지다
    tool: Vec3,
}

/// 축 기울기가 이보다 크면 받지 않는다 [rad]: 단위를 잘못 적은 값을 막는다 (보정은 0.3° 안팎)
const MAX_TILT: f64 = 0.05;
/// 원점의 비낌이 이보다 크면 받지 않는다 [m]: 단위를 잘못 적은 값을 막는다 (보정은 1 mm 안팎)
const MAX_SHIFT: f64 = 0.005;
/// 보정한 모형의 IK를 다듬는 뉴턴 걸음의 수와 멈추는 차 (자리 [m], 방향 [rad])
const REFINE_ROUNDS: usize = 20;
const REFINE_TOLERANCE: f64 = 1e-12;

impl Kinematics {
    /// 축 배치와 원점이 이 IK가 푸는 꼴인지 보고 만든다.
    pub fn new(
        origins: [Vec3; 6],
        axes: [Vec3; 6],
        flange_rotation: Mat3,
        flange_position: Vec3,
    ) -> Result<Self, String> {
        for (index, (axis, want)) in axes.iter().zip(AXES).enumerate() {
            if !axis.iter().zip(want).all(|(a, b)| (a - b).abs() < EPS) {
                return Err(format!(
                    "J{}의 축이 {want:?}가 아니라 {axis:?}다 (이 IK는 z, y, y, y, z, y만 푼다)",
                    index + 1
                ));
            }
        }
        if origins[2][0].abs() > EPS || origins[3][0].abs() > EPS {
            return Err("J3과 J4의 원점은 x가 0이어야 한다 (평면 두 링크)".to_owned());
        }
        if origins[5][0].abs() > EPS || origins[5][1].abs() > EPS {
            return Err("J6의 원점은 J5 축(z) 위여야 한다".to_owned());
        }
        Ok(Self {
            design_origins: origins,
            shifts: [[0.0; 3]; 6],
            origins,
            tilts: [[0.0; 3]; 6],
            tilt_rotations: [IDENTITY; 6],
            flange_rotation,
            flange_position,
            tool: [0.0; 3],
        })
    }

    /// 도구 끝점(플랜지 좌표계에서 본 위치 [m])을 단다.
    pub fn with_tool(mut self, tool: Vec3) -> Self {
        self.tool = tool;
        self
    }

    /// 관절마다 축의 작은 기울기(부모 좌표계에서 본 회전 벡터 [rad], 보정 결과)를 단다. 관절 축에 나란한 성분은
    /// 관절 각과 같아 받지 않는다.
    pub fn with_tilts(mut self, tilts: [Vec3; 6]) -> Result<Self, String> {
        for (k, (tilt, axis)) in tilts.iter().zip(AXES).enumerate() {
            if !tilt.iter().all(|v| v.is_finite()) {
                return Err(format!("J{}의 축 기울기에 수가 아닌 값이 있다", k + 1));
            }
            if dot(*tilt, axis).abs() > EPS {
                return Err(format!(
                    "J{}의 축 기울기는 축에 수직이어야 한다 (나란한 몫은 영점이다): {tilt:?}",
                    k + 1
                ));
            }
            if dot(*tilt, *tilt).sqrt() > MAX_TILT {
                return Err(format!(
                    "J{}의 축 기울기가 {:.2}°를 넘는다: {tilt:?} rad",
                    k + 1,
                    MAX_TILT.to_degrees()
                ));
            }
        }
        self.tilts = tilts;
        self.tilt_rotations = tilts.map(|tilt| {
            let angle = dot(tilt, tilt).sqrt();
            if angle < 1e-15 {
                IDENTITY
            } else {
                rot(tilt.map(|v| v / angle), angle)
            }
        });
        Ok(self)
    }

    /// 관절마다 축의 기울기 (부모 좌표계에서 본 회전 벡터 [rad]).
    pub fn tilts(&self) -> [Vec3; 6] {
        self.tilts
    }

    /// 관절마다 원점이 설계에서 비낀 만큼(부모 좌표계에서 본 옮김 [m], 보정 결과)을 단다: 뽑은 부품의 길이와 축의 자리가
    /// 설계와 조금씩 다르다.
    pub fn with_shifts(mut self, shifts: [Vec3; 6]) -> Result<Self, String> {
        for (k, shift) in shifts.iter().enumerate() {
            if !shift.iter().all(|v| v.is_finite()) {
                return Err(format!("J{}의 원점 비낌에 수가 아닌 값이 있다", k + 1));
            }
            if dot(*shift, *shift).sqrt() > MAX_SHIFT {
                return Err(format!(
                    "J{}의 원점 비낌이 {:.0} mm를 넘는다: {shift:?} m",
                    k + 1,
                    MAX_SHIFT * 1e3
                ));
            }
        }
        self.shifts = shifts;
        self.origins = std::array::from_fn(|k| add(self.design_origins[k], shifts[k]));
        Ok(self)
    }

    /// 관절마다 원점이 설계에서 비낀 만큼 (부모 좌표계에서 본 옮김 [m]).
    pub fn shifts(&self) -> [Vec3; 6] {
        self.shifts
    }

    /// 관절마다 축 기울기의 회전 행렬 (행이 먼저): 정기구학은 원점으로 옮긴 뒤 이만큼 돌리고 관절 축으로 돈다
    /// ([`Kinematics::link_frames`]). 부딪힘 검사가 같은 셈으로 링크를 놓는다.
    pub fn tilt_rotations(&self) -> [Mat3; 6] {
        self.tilt_rotations
    }

    /// 축 기울기와 원점 비낌을 뺀 설계 기구학 (관절 각 보정의 버팀 토크를 셈한다, 0049의 5).
    pub fn design(&self) -> Self {
        Self {
            tilts: [[0.0; 3]; 6],
            tilt_rotations: [IDENTITY; 6],
            shifts: [[0.0; 3]; 6],
            origins: self.design_origins,
            ..self.clone()
        }
    }

    fn tilted(&self) -> bool {
        self.tilts.iter().flatten().any(|v| *v != 0.0)
    }

    fn shifted(&self) -> bool {
        self.shifts.iter().flatten().any(|v| *v != 0.0)
    }

    /// 도구 끝점 (플랜지 좌표계에서 본 위치 [m]).
    pub fn tool(&self) -> Vec3 {
        self.tool
    }

    /// 로봇 모델의 지문 (API 인사의 답과 상태의 `kinematics_hash`, 0044의 4): 관절 원점, 플랜지의 회전과 위치,
    /// 도구 끝점 [m]을 이 차례의 JSON 배열로 쓴 글의 SHA-256 앞 8자리. 숫자는 serde_json의 가장 짧은 글이라 같은
    /// 값이면 어디서 계산해도 같다. 보정이 들어오면 원점(비낌)과 기울기가 바뀌어 지문도 바뀐다. 로봇 모듈이 같은 기구학
    /// 크레이트로 견준다 (0046의 5).
    pub fn fingerprint(&self) -> String {
        let text = if self.tilted() {
            // 축 기울기는 기울었을 때만 넣는다: 설계 모형의 지문이 그대로 남는다
            let model = (
                &self.origins,
                &self.flange_rotation,
                &self.flange_position,
                &self.tool,
                &self.tilts,
            );
            serde_json::to_string(&model)
        } else {
            let model = (
                &self.origins,
                &self.flange_rotation,
                &self.flange_position,
                &self.tool,
            );
            serde_json::to_string(&model)
        };
        short_hash(&text.unwrap_or_default())
    }

    /// 도구 끝점의 자세: 회전은 플랜지와 같고, 위치는 도구 끝점이다.
    pub fn tool_pose(&self, q: &[f64; 6]) -> Pose {
        let flange = self.forward(q);
        Pose {
            position: add(flange.position, mat_vec(&flange.rotation, &self.tool)),
            rotation: flange.rotation,
        }
    }

    /// 도구 끝점의 자세 → 그 끝점을 내는 플랜지 자세 ([`Kinematics::tool_pose`]의 거꾸로, IK에 준다).
    pub fn flange_for_tool(&self, tool: &Pose) -> Pose {
        Pose {
            position: sub(tool.position, mat_vec(&tool.rotation, &self.tool)),
            rotation: tool.rotation,
        }
    }

    /// 도구 끝점의 속도 [vx, vy, vz, wx, wy, wz] (베이스 좌표계) → 같은 몸의 플랜지 속도: 각속도는 같고, 선속도는
    /// v_플랜지 = v_끝점 - ω × r (r은 플랜지에서 끝점까지). 끝점을 둔 채 돌리면 플랜지가 그 둘레를 돈다.
    pub fn flange_twist(&self, q: &[f64; 6], tool_twist: &[f64; 6]) -> [f64; 6] {
        let r = mat_vec(&self.forward(q).rotation, &self.tool);
        let w = [tool_twist[3], tool_twist[4], tool_twist[5]];
        let turn = cross(w, r);
        let mut out = *tool_twist;
        for k in 0..3 {
            out[k] -= turn[k];
        }
        out
    }

    /// 도구 끝점을 베이스 좌표계로 `step`([dx, dy, dz] m와 회전 벡터 [rx, ry, rz] rad)만큼 옮기고 끝점 둘레로 돌린
    /// 자세의 관절 각 (정밀 조그의 한 걸음, 0043). IK 해 가운데 관절마다의 차이(가장 큰 것)가 지금 각 `q`에서 가장
    /// 작은 것을 고르고, 각은 `q`에 가까운 쪽으로 낸다 (J4처럼 π를 넘어 쓰는 관절). 닿지 않으면 없다.
    pub fn moved_tool(&self, q: &[f64; 6], step: &[f64; 6]) -> Option<[f64; 6]> {
        let now = self.tool_pose(q);
        let w = [step[3], step[4], step[5]];
        let angle = dot(w, w).sqrt();
        let turn = if angle < EPS {
            IDENTITY
        } else {
            rot(w.map(|c| c / angle), angle)
        };
        let rotation = mat_mul(&turn, &now.rotation);
        let position = add(now.position, [step[0], step[1], step[2]]);
        let flange = Pose {
            position: sub(position, mat_vec(&rotation, &self.tool)),
            rotation,
        };
        let spread = |s: &[f64; 6]| {
            s.iter()
                .zip(q)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max)
        };
        self.inverse(&flange)
            .into_iter()
            .map(|s| std::array::from_fn(|k| q[k] + wrap(s[k] - q[k])))
            .min_by(|a, b| spread(a).total_cmp(&spread(b)))
    }

    /// 관절마다 부모 좌표계에서 본 원점 [m]: 비낌까지 더한 실제 자리. 관절 k의 원점이 링크 k 좌표계의 원점이다.
    pub fn origins(&self) -> &[Vec3; 6] {
        &self.origins
    }

    /// 관절마다 부모 좌표계에서 본 설계 원점 [m] (비낌을 뺀 것).
    pub fn design_origins(&self) -> &[Vec3; 6] {
        &self.design_origins
    }

    /// 관절마다의 축 (링크 좌표계에서, 영점 자세에서는 베이스 좌표계와 같다).
    pub fn axes(&self) -> [Vec3; 6] {
        AXES
    }

    /// 플랜지의 회전: J6 좌표계에서 본 플랜지 좌표계 (행이 먼저).
    pub fn flange_rotation(&self) -> Mat3 {
        self.flange_rotation
    }

    /// 플랜지의 위치: J6 좌표계에서 본 위치 [m].
    pub fn flange_position(&self) -> Vec3 {
        self.flange_position
    }

    /// 관절 각에서 링크 1 ~ 6 좌표계의 자세: 베이스에서 본 회전과 원점 [m] (부딪힘 검사가 부품을 놓는다, 0041).
    pub fn link_frames(&self, q: &[f64; 6]) -> [Pose; 6] {
        let mut rotation = IDENTITY;
        let mut position = [0.0; 3];
        let mut out = [Pose {
            rotation: IDENTITY,
            position: [0.0; 3],
        }; 6];
        for k in 0..6 {
            position = add(position, mat_vec(&rotation, &self.origins[k]));
            rotation = mat_mul(
                &mat_mul(&rotation, &self.tilt_rotations[k]),
                &rot(AXES[k], q[k]),
            );
            out[k] = Pose { rotation, position };
        }
        out
    }

    /// 정기구학: 관절 각에서의 플랜지 자세.
    pub fn forward(&self, q: &[f64; 6]) -> Pose {
        let last = self.link_frames(q)[5];
        Pose {
            position: add(
                last.position,
                mat_vec(&last.rotation, &self.flange_position),
            ),
            rotation: mat_mul(&last.rotation, &self.flange_rotation),
        }
    }

    /// 역기구학: 플랜지 자세에 맞는 관절 각을 모두 낸다 (-π~π). 닿지 않으면 비어 있다. 손목 특이 자세(J5 = 0,
    /// π)에서는 J6를 0으로 둔 해 하나씩만 낸다. 축이 기울거나 비낀 모형(보정 결과)은 설계 모형의 닫힌 해에서 시작해 뉴턴
    /// 걸음으로 다듬고, 다듬어지지 않은 해는 뺀다.
    pub fn inverse(&self, target: &Pose) -> Vec<[f64; 6]> {
        let seeds = self.closed_form(target);
        if !self.tilted() && !self.shifted() {
            return seeds;
        }
        let mut solutions: Vec<[f64; 6]> = Vec::new();
        for seed in seeds {
            let Some(solution) = self.refine(target, seed) else {
                continue;
            };
            let duplicate = solutions.iter().any(|known| {
                known
                    .iter()
                    .zip(&solution)
                    .all(|(a, b)| wrap(a - b).abs() < 1e-7)
            });
            if !duplicate {
                solutions.push(solution);
            }
        }
        solutions
    }

    /// IK의 해 가운데 관절 한계 안이고 `current`에 가장 가까운 해 ([`Self::solutions_near`]의 첫 해). 컨트롤러의
    /// 자세로 가기와 로봇 모듈의 이동·길 물음이 같이 쓴다.
    pub fn closest_solution(
        &self,
        target: &Pose,
        current: &[f64; 6],
        limits: &[(f64, f64); 6],
    ) -> Option<[f64; 6]> {
        self.solutions_near(target, current, limits)
            .into_iter()
            .next()
    }

    /// IK의 해 가운데 관절 한계 안인 것을 `near`에 가까운 차례로 (관절마다 각 차의 제곱 합). UR의
    /// `get_inverse_kin(x, qnear)`의 `qnear`와 같다 (0055). 한계가 ±π를 넘는 관절은 2π 차이 나는 각도 보고 `near`에
    /// 가까운 쪽을 쓴다 (예: J4의 80° ~ 235°에서 -160°는 200°다).
    pub fn solutions_near(
        &self,
        target: &Pose,
        near: &[f64; 6],
        limits: &[(f64, f64); 6],
    ) -> Vec<[f64; 6]> {
        let distance = |q: &[f64; 6]| {
            q.iter()
                .zip(near)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
        };
        let mut solutions: Vec<[f64; 6]> = self
            .inverse(target)
            .into_iter()
            .filter_map(|solution| {
                let mut chosen = [0.0; 6];
                for i in 0..6 {
                    let (low, high) = limits[i];
                    chosen[i] = [-TAU, 0.0, TAU]
                        .map(|turn| solution[i] + turn)
                        .into_iter()
                        .filter(|angle| (low..=high).contains(angle))
                        .min_by(|a, b| (a - near[i]).abs().total_cmp(&(b - near[i]).abs()))?;
                }
                Some(chosen)
            })
            .collect();
        // 같은 거리면 앞 해가 먼저다 (안정 정렬): 바꾸기 전 `min_by`가 고르던 해와 같다
        solutions.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
        solutions
    }

    /// 설계 모형의 닫힌 해에서 보정한 모형의 해로 뉴턴 걸음을 간다. 닿지 않으면 없다.
    fn refine(&self, target: &Pose, seed: [f64; 6]) -> Option<[f64; 6]> {
        let mut q = seed;
        for _ in 0..REFINE_ROUNDS {
            let now = self.forward(&q);
            let shift = sub(target.position, now.position);
            let (axis, angle) = axis_angle(&mat_mul(&target.rotation, &transpose(&now.rotation)));
            let turn = axis.map(|v| v * angle);
            let error = [shift[0], shift[1], shift[2], turn[0], turn[1], turn[2]];
            if error.iter().all(|e| e.abs() < REFINE_TOLERANCE) {
                return Some(q.map(wrap));
            }
            let step = solve6(self.jacobian(&q), error)?;
            for k in 0..6 {
                q[k] += step[k];
            }
        }
        None
    }

    /// 설계 모형(축 기울기와 비낌 없음)의 닫힌 해.
    fn closed_form(&self, target: &Pose) -> Vec<[f64; 6]> {
        let o = &self.design_origins;
        // J6 좌표계의 회전과 원점
        let r06 = mat_mul(&target.rotation, &transpose(&self.flange_rotation));
        let p6 = sub(target.position, mat_vec(&r06, &self.flange_position));
        // J1: 나란한 축(J2~J4) 방향으로 본 J6 원점까지의 거리는 관절과 상관없이 d다:
        // (R01 y)·(p6 - p1) = -v_x sin θ1 + v_y cos θ1 = d
        let d = o[1][1] + o[2][1] + o[3][1] + o[4][1];
        let v = sub(p6, o[0]);
        let r = v[0].hypot(v[1]);
        if r < d.abs() || r < EPS {
            return Vec::new(); // J1 축에 너무 가깝다 (어깨 특이 자세 안쪽)
        }
        let phi = v[1].atan2(v[0]);
        let a = (d / r).asin();
        let mut solutions: Vec<[f64; 6]> = Vec::new();
        for theta1 in [phi - a, phi - PI + a] {
            let r01 = rot(Z, theta1);
            let parallel = mat_vec(&r01, &Y);
            // J5: cos θ5 = (R01 y)·(R06 y)
            let c5 = dot(parallel, mat_vec(&r06, &Y)).clamp(-1.0, 1.0);
            for theta5 in [c5.acos(), -c5.acos()] {
                let s5 = theta5.sin();
                // J6: R06ᵀ(R01 y) = (s5 c6, c5, s5 s6)
                let w = mat_vec(&transpose(&r06), &parallel);
                let theta6 = if s5.abs() < EPS {
                    0.0
                } else {
                    (w[2] / s5).atan2(w[0] / s5)
                };
                // J2 + J3 + J4: Ry(θ234) = R01ᵀ R06 Ry(θ6)ᵀ Rz(θ5)ᵀ
                let m = mat_mul(
                    &mat_mul(
                        &mat_mul(&transpose(&r01), &r06),
                        &transpose(&rot(Y, theta6)),
                    ),
                    &transpose(&rot(Z, theta5)),
                );
                let theta234 = m[0][2].atan2(m[0][0]);
                // J4의 원점 = p6 - R05 p56 - R04 p45, J2의 원점 = p1 + R01 p12
                let r04 = mat_mul(&r01, &rot(Y, theta234));
                let r05 = mat_mul(&r04, &rot(Z, theta5));
                let p4 = sub(sub(p6, mat_vec(&r05, &o[5])), mat_vec(&r04, &o[4]));
                let p2 = add(o[0], mat_vec(&r01, &o[1]));
                // 평면 두 링크 (J1 좌표계의 x-z 평면): q = Ry(θ2) p23 + Ry(θ2 + θ3) p34
                let q = mat_vec(&transpose(&r01), &sub(p4, p2));
                let (l2, l3) = (o[2][2], o[3][2]);
                let c3 = (q[0] * q[0] + q[2] * q[2] - l2 * l2 - l3 * l3) / (2.0 * l2 * l3);
                if c3.abs() > 1.0 + EPS {
                    continue; // 팔이 닿지 않는다
                }
                let t3 = c3.clamp(-1.0, 1.0).acos();
                for theta3 in [t3, -t3] {
                    let theta2 =
                        q[0].atan2(q[2]) - (l3 * theta3.sin()).atan2(l2 + l3 * theta3.cos());
                    let theta4 = theta234 - theta2 - theta3;
                    let solution = [theta1, theta2, theta3, theta4, theta5, theta6].map(wrap);
                    let duplicate = solutions.iter().any(|known| {
                        known
                            .iter()
                            .zip(&solution)
                            .all(|(a, b)| wrap(a - b).abs() < EPS)
                    });
                    if !duplicate {
                        solutions.push(solution);
                    }
                }
            }
        }
        solutions
    }
}

impl Kinematics {
    /// 야코비안: 관절 속도 → 플랜지의 선속도 [m/s]와 각속도 [rad/s] (베이스 좌표계). 행은 vx, vy, vz, wx, wy, wz이고
    /// 열은 관절이다.
    pub fn jacobian(&self, q: &[f64; 6]) -> [[f64; 6]; 6] {
        let mut rotation = IDENTITY;
        let mut position = [0.0; 3];
        let mut axes = [[0.0; 3]; 6];
        let mut points = [[0.0; 3]; 6];
        for i in 0..6 {
            position = add(position, mat_vec(&rotation, &self.origins[i]));
            rotation = mat_mul(&rotation, &self.tilt_rotations[i]);
            axes[i] = mat_vec(&rotation, &AXES[i]);
            points[i] = position;
            rotation = mat_mul(&rotation, &rot(AXES[i], q[i]));
        }
        let tip = add(position, mat_vec(&rotation, &self.flange_position));
        let mut jacobian = [[0.0; 6]; 6];
        for i in 0..6 {
            let linear = cross(axes[i], sub(tip, points[i]));
            for row in 0..3 {
                jacobian[row][i] = linear[row];
                jacobian[row + 3][i] = axes[i][row];
            }
        }
        jacobian
    }

    /// 관절 속도 `qd`에서 도구 끝점의 빠르기 [m/s] (선속도의 크기: 플랜지 선속도 + ω × 플랜지에서 끝점까지).
    pub fn tool_speed(&self, q: &[f64; 6], qd: &[f64; 6]) -> f64 {
        let j = self.jacobian(q);
        let twist: [f64; 6] = std::array::from_fn(|row| (0..6).map(|k| j[row][k] * qd[k]).sum());
        let r = mat_vec(&self.forward(q).rotation, &self.tool);
        let v = add(
            [twist[0], twist[1], twist[2]],
            cross([twist[3], twist[4], twist[5]], r),
        );
        dot(v, v).sqrt()
    }

    /// 손끝 속도 [vx, vy, vz, wx, wy, wz]에 맞는 관절 속도 (감쇠 최소 제곱: q̇ = Jᵀ (J Jᵀ + λ² I)⁻¹ x). 특이 자세
    /// 가까이에서는 손끝 속도를 다 맞추지 못하는 대신 관절 속도가 터지지 않는다.
    pub fn joint_velocity(&self, q: &[f64; 6], twist: &[f64; 6], damping: f64) -> [f64; 6] {
        let j = self.jacobian(q);
        let mut a = [[0.0; 6]; 6];
        for (r, row) in a.iter_mut().enumerate() {
            for (c, value) in row.iter_mut().enumerate() {
                *value = (0..6).map(|k| j[r][k] * j[c][k]).sum::<f64>();
                if r == c {
                    *value += damping * damping;
                }
            }
        }
        let y = solve6(a, *twist).unwrap_or([0.0; 6]);
        std::array::from_fn(|k| (0..6).map(|r| j[r][k] * y[r]).sum())
    }
}

/// 두 플랜지 자세 사이의 곧은 길 (직선 이동): 위치는 곧은 선을 따라가고, 방향은 가장 짧은 회전으로 고르게
/// 바뀐다. `u`는 0(시작)에서 1(끝)까지다.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseLine {
    start: Pose,
    /// 위치 변화 [m]
    shift: Vec3,
    /// 시작 자세의 좌표계에서 본 회전 축 (단위 벡터)
    axis: Vec3,
    /// 도는 각 [rad] (0~π)
    angle: f64,
}

impl PoseLine {
    pub fn new(start: &Pose, end: &Pose) -> Self {
        let relative = mat_mul(&transpose(&start.rotation), &end.rotation);
        let (axis, angle) = axis_angle(&relative);
        Self {
            start: *start,
            shift: sub(end.position, start.position),
            axis,
            angle,
        }
    }

    /// 곧은 선의 길이 [m]
    pub fn length(&self) -> f64 {
        dot(self.shift, self.shift).sqrt()
    }

    /// 도는 각 [rad] (0~π)
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// 길 위의 자세 (u = 0이면 시작, 1이면 끝).
    pub fn at(&self, u: f64) -> Pose {
        Pose {
            position: add(self.start.position, self.shift.map(|v| v * u)),
            rotation: mat_mul(&self.start.rotation, &rot(self.axis, self.angle * u)),
        }
    }
}

/// 6×6 연립 방정식 (부분 피벗 가우스 소거). 풀 수 없으면 없다.
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let pivot = (col..6).max_by(|&x, &y| a[x][col].abs().total_cmp(&a[y][col].abs()))?;
        if a[pivot][col].abs() < 1e-15 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..6 {
            let factor = a[row][col] / a[col][col];
            let pivot_row = a[col];
            for (k, value) in a[row].iter_mut().enumerate().skip(col) {
                *value -= factor * pivot_row[k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let rest: f64 = (row + 1..6).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - rest) / a[row][row];
    }
    Some(x)
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// 각을 -π~π로 맞춘다.
pub fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// 두 벡터의 내적.
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn mat_vec(m: &Mat3, v: &Vec3) -> Vec3 {
    [dot(m[0], *v), dot(m[1], *v), dot(m[2], *v)]
}

fn transpose(m: &Mat3) -> Mat3 {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let t = transpose(b);
    [
        [dot(a[0], t[0]), dot(a[0], t[1]), dot(a[0], t[2])],
        [dot(a[1], t[0]), dot(a[1], t[1]), dot(a[1], t[2])],
        [dot(a[2], t[0]), dot(a[2], t[1]), dot(a[2], t[2])],
    ]
}

/// 회전 행렬의 축(단위 벡터)과 각 (0~π). 사원수를 거치고 대각 성분이 가장 큰 쪽에서 계산해, 각이 π 가까이에서도
/// 정확하다. 돌지 않으면 축은 x다.
fn axis_angle(m: &Mat3) -> (Vec3, f64) {
    let trace = m[0][0] + m[1][1] + m[2][2];
    let [w, x, y, z] = if trace > 0.0 {
        let s = 2.0 * (1.0 + trace).sqrt();
        [
            0.25 * s,
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
        ]
    } else if m[0][0] >= m[1][1] && m[0][0] >= m[2][2] {
        let s = 2.0 * (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt();
        [
            (m[2][1] - m[1][2]) / s,
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
        ]
    } else if m[1][1] >= m[2][2] {
        let s = 2.0 * (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt();
        [
            (m[0][2] - m[2][0]) / s,
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
        ]
    } else {
        let s = 2.0 * (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt();
        [
            (m[1][0] - m[0][1]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
        ]
    };
    // 가장 짧은 회전 (w ≥ 0)
    let sign = if w < 0.0 { -1.0 } else { 1.0 };
    let v = [x * sign, y * sign, z * sign];
    let size = dot(v, v).sqrt();
    if size < 1e-15 {
        return (X, 0.0);
    }
    (v.map(|c| c / size), 2.0 * size.atan2(w * sign))
}

/// 단위 축 둘레로 angle만큼 도는 회전 (로드리게스).
fn rot(axis: Vec3, angle: f64) -> Mat3 {
    let (s, c) = angle.sin_cos();
    let [x, y, z] = axis;
    let t = 1.0 - c;
    [
        [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
        [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
        [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 설계의 지금 값과 같은 꼴 (params/arm.toml: 160, 220, 180, 63, 63, 50 mm)
    fn arm() -> Kinematics {
        let mm = |x: f64, y: f64, z: f64| [x * 1e-3, y * 1e-3, z * 1e-3];
        let flange = mat_mul(&rot(X, -PI / 2.0), &rot(Z, -PI / 2.0));
        Kinematics::new(
            [
                mm(0.0, 0.0, 0.0),
                mm(0.0, 0.0, 160.0),
                mm(0.0, 0.0, 220.0),
                mm(0.0, 0.0, 180.0),
                mm(0.0, 63.0, 0.0),
                mm(0.0, 0.0, 63.0),
            ],
            AXES,
            flange,
            mm(0.0, 50.0, 0.0),
        )
        .unwrap()
    }

    fn same_pose(a: &Pose, b: &Pose) -> bool {
        let rotation = a
            .rotation
            .iter()
            .flatten()
            .zip(b.rotation.iter().flatten())
            .all(|(x, y)| (x - y).abs() < 1e-9);
        let position = a
            .position
            .iter()
            .zip(&b.position)
            .all(|(x, y)| (x - y).abs() < 1e-9);
        rotation && position
    }

    /// 로봇 모델의 지문: 같은 값이면 같고, 도구 끝점이나 원점이 바뀌면 다르다.
    #[test]
    fn the_fingerprint_follows_the_model() {
        let first = arm().fingerprint();
        assert_eq!(first.len(), 8);
        assert_eq!(arm().fingerprint(), first);
        assert_ne!(arm().with_tool([0.0, 0.0, 0.0904]).fingerprint(), first);
        let mut moved = arm();
        moved.origins[2][2] += 1e-6;
        assert_ne!(moved.fingerprint(), first);
    }

    /// 사원수와 회전 행렬은 서로 바꿔도 같고(API의 자세), 알려진 값이 맞다.
    #[test]
    fn quaternions_and_rotations_convert_both_ways() {
        assert_eq!(quaternion(&IDENTITY), [0.0, 0.0, 0.0, 1.0]);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let about_z = quaternion(&rot(Z, PI / 2.0));
        for (got, expected) in about_z.iter().zip([0.0, 0.0, half, half]) {
            assert!((got - expected).abs() < 1e-12, "{about_z:?}");
        }
        assert!(rotation([0.0; 4]).is_none() && rotation([f64::NAN, 0.0, 0.0, 1.0]).is_none());
        // 크기가 1이 아니어도 맞춰 읽는다
        let scaled = rotation([0.0, 0.0, 2.0, 2.0]).unwrap();
        assert!(same_pose(
            &Pose {
                rotation: scaled,
                position: [0.0; 3]
            },
            &Pose {
                rotation: rot(Z, PI / 2.0),
                position: [0.0; 3]
            }
        ));
        // 여러 자세(대각합이 음수인 갈래들 포함)에서 돌아온다
        let kinematics = arm();
        for q in [
            [0.3, 0.4, 1.2, 0.5, 1.1, 0.2],
            [-2.9, 1.0, -0.4, 3.0, -1.5, 2.8],
            [PI, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, PI / 2.0, 0.0, 0.0, PI, 0.0],
        ] {
            let pose = kinematics.forward(&q);
            let back = rotation(quaternion(&pose.rotation)).unwrap();
            assert!(
                same_pose(
                    &Pose {
                        rotation: back,
                        position: pose.position
                    },
                    &pose
                ),
                "{q:?}"
            );
            assert!(quaternion(&pose.rotation)[3] >= 0.0);
        }
    }

    /// 도구 끝점은 플랜지에서 도구 축을 따라 있고, 끝점을 둔 채 돌리는 속도를 플랜지 속도로 바꿔 관절을 움직이면
    /// 끝점이 그 자리에 있다 (직교 조그의 돌리기와 기울이기, 0043).
    #[test]
    fn turning_about_the_tool_point_keeps_it_in_place() {
        let kinematics = arm().with_tool([0.0, 0.0, 0.0904]);
        let mut q = [0.3, 0.4, 1.2, 0.5, 1.1, 0.2];
        let start = kinematics.tool_pose(&q);
        let flange = kinematics.forward(&q);
        let axis = mat_vec(&flange.rotation, &Z);
        let gap = sub(start.position, flange.position);
        assert!(
            (0..3).all(|k| (gap[k] - 0.0904 * axis[k]).abs() < 1e-12),
            "{gap:?}"
        );
        // 끝점을 둔 채 세 축 둘레로 조금씩 돌린다
        let twist = [0.0, 0.0, 0.0, 0.2, -0.1, 0.3];
        for _ in 0..100 {
            let qd = kinematics.joint_velocity(&q, &kinematics.flange_twist(&q, &twist), 1e-6);
            for k in 0..6 {
                q[k] += qd[k] * 0.001;
            }
        }
        let moved = sub(kinematics.tool_pose(&q).position, start.position);
        assert!(
            moved.iter().all(|v| v.abs() < 1e-5),
            "끝점이 {moved:?} m 움직였다"
        );
        // 도구가 없으면 플랜지다
        assert_eq!(arm().tool_pose(&q), arm().forward(&q));
        assert_eq!(arm().flange_twist(&q, &twist), twist);
    }

    /// 정밀 조그의 한 걸음 (0043): 끝점을 베이스 좌표계로 옮기면 방향은 그대로이고, 돌리면 끝점이 그 자리에 있다.
    /// 해는 지금 각에 가장 가까운 것이고, π를 넘어 쓰는 관절은 그 쪽으로 낸다.
    #[test]
    fn a_tool_step_moves_the_tool_point_and_keeps_the_branch() {
        let kinematics = arm().with_tool([0.0, 0.0, 0.0904]);
        let q = [0.3, 0.4, 1.2, 0.5 + 2.0 * PI, 1.1, 0.2];
        let start = kinematics.tool_pose(&q);
        let shifted = kinematics
            .moved_tool(&q, &[0.002, -0.001, 0.0005, 0.0, 0.0, 0.0])
            .unwrap();
        let after = kinematics.tool_pose(&shifted);
        let moved = sub(after.position, start.position);
        assert!(
            [0.002, -0.001, 0.0005]
                .iter()
                .zip(moved)
                .all(|(a, b)| (a - b).abs() < 1e-9),
            "{moved:?}"
        );
        assert!(same_pose(
            &Pose {
                position: start.position,
                rotation: after.rotation
            },
            &start
        ));
        // 가까운 해: 관절마다 몇 도 안이고, J4는 2π 넘은 쪽 그대로다
        assert!(
            shifted.iter().zip(&q).all(|(a, b)| (a - b).abs() < 0.05),
            "{shifted:?}"
        );
        // 끝점 둘레로 0.5° 돌리기 (베이스 z 둘레)
        let turned = kinematics
            .moved_tool(&q, &[0.0, 0.0, 0.0, 0.0, 0.0, 0.5f64.to_radians()])
            .unwrap();
        let after = kinematics.tool_pose(&turned);
        let gap = sub(after.position, start.position);
        assert!(gap.iter().all(|v| v.abs() < 1e-9), "{gap:?}");
        let want = mat_mul(&rot(Z, 0.5f64.to_radians()), &start.rotation);
        assert!(same_pose(
            &after,
            &Pose {
                position: after.position,
                rotation: want
            }
        ));
        // 닿지 않는 걸음은 없다
        assert!(
            kinematics
                .moved_tool(&q, &[5.0, 0.0, 0.0, 0.0, 0.0, 0.0])
                .is_none()
        );
    }

    #[test]
    fn zero_pose_stands_up() {
        let pose = arm().forward(&[0.0; 6]);
        // 160 + 220 + 180 + 63 = 623 mm 위, 63 + 50 = 113 mm 옆
        assert!(same_pose(
            &pose,
            &Pose {
                position: [0.0, 0.113, 0.623],
                rotation: pose.rotation,
            }
        ));
    }

    #[test]
    fn inverse_finds_solutions_that_all_reach_the_pose() {
        let arm = arm();
        let q = [0.3, -0.5, 1.1, 0.4, 0.8, -1.2];
        let target = arm.forward(&q);
        let solutions = arm.inverse(&target);
        // 이 자세는 어깨를 뒤집은 갈래가 닿지 않아 해가 넷이다 (해의 수는 EAIK 대조 시험이 본다)
        assert_eq!(solutions.len(), 4, "{solutions:?}");
        for solution in &solutions {
            assert!(same_pose(&arm.forward(solution), &target), "{solution:?}");
        }
        assert!(
            solutions
                .iter()
                .any(|s| s.iter().zip(&q).all(|(a, b)| wrap(a - b).abs() < 1e-9))
        );
    }

    #[test]
    fn solutions_come_nearest_first_and_the_nearest_is_the_closest_solution() {
        let arm = arm();
        let limits = [(-PI, PI); 6];
        let q = [0.3, -0.5, 1.1, 0.4, 0.8, -1.2];
        let target = arm.forward(&q);
        let distance =
            |a: &[f64; 6], b: &[f64; 6]| a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f64>();
        for near in [q, [0.0; 6], [-1.0, 0.5, -0.5, 2.0, -1.0, 1.0]] {
            let solutions = arm.solutions_near(&target, &near, &limits);
            assert_eq!(solutions.len(), 4, "{solutions:?}");
            for pair in solutions.windows(2) {
                assert!(distance(&pair[0], &near) <= distance(&pair[1], &near));
            }
            assert_eq!(
                arm.closest_solution(&target, &near, &limits),
                solutions.first().copied()
            );
        }
        // 기준이 그 해면 그 해가 첫 해다 (UR의 qnear)
        for solution in arm.solutions_near(&target, &[0.0; 6], &limits) {
            let first = arm.solutions_near(&target, &solution, &limits)[0];
            assert!(
                distance(&first, &solution) < 1e-18,
                "{first:?} {solution:?}"
            );
        }
    }

    #[test]
    fn unreachable_pose_has_no_solution() {
        let arm = arm();
        let mut target = arm.forward(&[0.0; 6]);
        target.position = [0.0, 0.0, 2.0]; // 팔 길이보다 멀다
        assert!(arm.inverse(&target).is_empty());
    }

    #[test]
    fn jacobian_matches_finite_differences() {
        let arm = arm();
        let q = [0.3, -0.5, 1.1, 0.4, 0.8, -1.2];
        let jacobian = arm.jacobian(&q);
        let h = 1e-6;
        let base = arm.forward(&q);
        for i in 0..6 {
            let mut moved = q;
            moved[i] += h;
            let pose = arm.forward(&moved);
            for (row, (moved_at, base_at)) in pose.position.iter().zip(&base.position).enumerate() {
                let numeric = (moved_at - base_at) / h;
                assert!((numeric - jacobian[row][i]).abs() < 1e-5, "v{row} q{i}");
            }
            // 각속도: R(q + h) R(q)ᵀ ≈ I + [ω]× h
            let d = mat_mul(&pose.rotation, &transpose(&base.rotation));
            let omega = [
                (d[2][1] - d[1][2]) / (2.0 * h),
                (d[0][2] - d[2][0]) / (2.0 * h),
                (d[1][0] - d[0][1]) / (2.0 * h),
            ];
            for (row, w) in omega.iter().enumerate() {
                assert!((w - jacobian[row + 3][i]).abs() < 1e-5, "w{row} q{i}");
            }
        }
    }

    #[test]
    fn joint_velocity_gives_the_asked_tool_velocity() {
        let arm = arm();
        let q = [0.3, -0.5, 1.1, 0.4, 0.8, -1.2];
        let twist = [0.02, -0.01, 0.005, 0.0, 0.1, -0.05];
        let qd = arm.joint_velocity(&q, &twist, 1e-6);
        let jacobian = arm.jacobian(&q);
        for row in 0..6 {
            let got: f64 = (0..6).map(|k| jacobian[row][k] * qd[k]).sum();
            assert!((got - twist[row]).abs() < 1e-6, "{row}: {got}");
        }
    }

    #[test]
    fn pose_line_goes_straight_and_turns_evenly() {
        let arm = arm();
        let start = arm.forward(&[0.3, -0.5, 1.1, 0.4, 0.8, -1.2]);
        let end = arm.forward(&[0.1, -0.3, 0.9, 0.7, 1.0, -0.6]);
        let line = PoseLine::new(&start, &end);
        assert!(same_pose(&line.at(0.0), &start));
        assert!(same_pose(&line.at(1.0), &end));
        let middle = line.at(0.5);
        for i in 0..3 {
            let half_way = (start.position[i] + end.position[i]) / 2.0;
            assert!((middle.position[i] - half_way).abs() < 1e-12);
        }
        // 가운데는 시작에서 절반만큼 돌았고, 나머지 절반은 같은 축으로 돈다
        let first = PoseLine::new(&start, &middle);
        assert!((first.angle() - line.angle() / 2.0).abs() < 1e-9);
        assert!((first.length() - line.length() / 2.0).abs() < 1e-12);
        assert!(same_pose(&first.at(2.0), &end));
    }

    #[test]
    fn pose_line_reaches_half_turns_and_no_turn() {
        let size = (0.3f64 * 0.3 + 0.5 * 0.5 + 0.8 * 0.8).sqrt();
        let axis = [0.3 / size, -0.5 / size, 0.8 / size];
        let start = Pose {
            rotation: rot(Z, 0.4),
            position: [0.0; 3],
        };
        for angle in [PI, PI - 1e-7, 2.0, 1e-9, 0.0] {
            let end = Pose {
                rotation: mat_mul(&start.rotation, &rot(axis, angle)),
                position: [0.1, 0.0, 0.0],
            };
            let line = PoseLine::new(&start, &end);
            assert!(same_pose(&line.at(1.0), &end), "{angle}");
            assert!(
                (line.angle() - angle).abs() < 1e-7,
                "{angle}: {}",
                line.angle()
            );
        }
    }

    #[test]
    fn other_axis_layouts_are_refused() {
        let mut axes = AXES;
        axes[4] = X;
        let message = Kinematics::new([[0.0; 3]; 6], axes, IDENTITY, [0.0; 3]).unwrap_err();
        assert!(message.contains("J5의 축"), "{message}");
    }

    /// 보정 결과의 J4 축 기울기 (2026-12-04: x, z 둘레 −0.109°, +0.274°)
    fn tilted_arm() -> Kinematics {
        let mut tilts = [[0.0; 3]; 6];
        tilts[3] = [(-0.109f64).to_radians(), 0.0, 0.274f64.to_radians()];
        arm().with_tilts(tilts).unwrap()
    }

    /// 축 기울기: 기운 링크부터 끝까지가 같이 돌고, 설계 모형의 지문은 그대로이며, 기울면 지문이 바뀐다. 나란한
    /// 성분이나 너무 큰 값은 받지 않는다.
    #[test]
    fn tilted_axes_turn_the_links_after_them() {
        let (plain, tilted) = (arm(), tilted_arm());
        assert_eq!(
            plain
                .clone()
                .with_tilts([[0.0; 3]; 6])
                .unwrap()
                .fingerprint(),
            plain.fingerprint()
        );
        assert_ne!(tilted.fingerprint(), plain.fingerprint());
        assert_eq!(tilted.design().fingerprint(), plain.fingerprint());
        let q = [0.3, 0.4, 1.2, 0.5, 1.1, 0.2];
        let (a, b) = (plain.link_frames(&q), tilted.link_frames(&q));
        for k in 0..3 {
            assert!(same_pose(&a[k], &b[k]), "링크 {}", k + 1);
        }
        // 링크 4의 원점은 그대로이고 방향만 기울었다
        assert!((0..3).all(|i| (a[3].position[i] - b[3].position[i]).abs() < 1e-15));
        let (_, angle) = axis_angle(&mat_mul(&transpose(&a[3].rotation), &b[3].rotation));
        assert!(
            (angle - 0.2949f64.to_radians()).abs() < 1e-4,
            "{}",
            angle.to_degrees()
        );
        let mut along = [[0.0; 3]; 6];
        along[3] = [0.0, 0.001, 0.0];
        assert!(arm().with_tilts(along).unwrap_err().contains("수직"));
        let mut big = [[0.0; 3]; 6];
        big[3] = [0.1, 0.0, 0.0];
        assert!(arm().with_tilts(big).unwrap_err().contains("넘는다"));
    }

    /// 원점이 비낀 팔 (보정 결과의 크기: 축의 자리와 링크 길이가 1 mm 안에서 다르다)
    fn shifts() -> [Vec3; 6] {
        let mut shifts = [[0.0; 3]; 6];
        shifts[1] = [0.0006, 0.0001, -0.0005];
        shifts[3] = [0.0003, 0.0002, -0.001];
        shifts
    }

    /// 원점 비낌: 비낀 링크부터 끝까지가 부모 좌표계에서 본 만큼 옮겨가고 방향은 그대로다. 설계 모형(버팀 토크를
    /// 셈한다)은 그대로이고, 비끼면 지문이 바뀐다. 너무 큰 값은 받지 않는다.
    #[test]
    fn shifted_origins_move_the_links_after_them() {
        let plain = arm();
        let shifted = plain.clone().with_shifts(shifts()).unwrap();
        assert_ne!(shifted.fingerprint(), plain.fingerprint());
        assert_eq!(shifted.design().fingerprint(), plain.fingerprint());
        assert_eq!(shifted.design_origins(), plain.origins());
        let q = [0.3, 0.4, 1.2, 0.5, 1.1, 0.2];
        let (a, b) = (plain.link_frames(&q), shifted.link_frames(&q));
        // J2의 원점은 링크 1에서, J4의 원점은 링크 3에서 본 만큼 옮겨간다
        let first = mat_vec(&a[0].rotation, &shifts()[1]);
        let both = add(first, mat_vec(&a[2].rotation, &shifts()[3]));
        for (k, want) in [[0.0; 3], first, first, both, both, both]
            .into_iter()
            .enumerate()
        {
            let moved = sub(b[k].position, a[k].position);
            assert!(
                (0..3).all(|i| (moved[i] - want[i]).abs() < 1e-15),
                "링크 {}: {moved:?} {want:?}",
                k + 1
            );
            assert_eq!(a[k].rotation, b[k].rotation);
        }
        let mut big = [[0.0; 3]; 6];
        big[2] = [0.0, 0.0, 0.006];
        assert!(
            arm()
                .with_shifts(big)
                .unwrap_err()
                .contains("J3의 원점 비낌")
        );
    }

    /// 보정한 모형(기운 것, 기울고 비낀 것)의 IK: 해마다 그 자세에 닿고(1e-12 m), 처음 자세가 해 가운데 있다.
    /// 야코비안은 수치 미분과 같다.
    #[test]
    fn corrected_inverse_reaches_the_pose() {
        for kinematics in [tilted_arm(), tilted_arm().with_shifts(shifts()).unwrap()] {
            inverse_reaches_the_pose(&kinematics);
        }
    }

    fn inverse_reaches_the_pose(kinematics: &Kinematics) {
        for q in [
            [0.3, 0.4, 1.2, 0.5, 1.1, 0.2],
            [-1.0, -0.3, 1.9, 2.6, 1.5, 0.0],
            [2.0, 0.9, 0.5, 3.0, -1.2, -2.5],
        ] {
            let target = kinematics.forward(&q);
            let solutions = kinematics.inverse(&target);
            assert!(!solutions.is_empty(), "{q:?}");
            for s in &solutions {
                let pose = kinematics.forward(s);
                assert!(
                    (0..3).all(|i| (pose.position[i] - target.position[i]).abs() < 1e-10),
                    "{q:?} → {s:?}"
                );
                let (_, angle) = axis_angle(&mat_mul(&transpose(&pose.rotation), &target.rotation));
                assert!(angle < 1e-9, "{q:?} → {s:?}");
            }
            assert!(
                solutions
                    .iter()
                    .any(|s| s.iter().zip(&q).all(|(a, b)| wrap(a - b).abs() < 1e-8)),
                "{q:?}: {solutions:?}"
            );
            let j = kinematics.jacobian(&q);
            let h = 1e-7;
            for k in 0..6 {
                let mut moved = q;
                moved[k] += h;
                let (p0, p1) = (kinematics.forward(&q), kinematics.forward(&moved));
                for (row, column) in j.iter().enumerate().take(3) {
                    let numeric = (p1.position[row] - p0.position[row]) / h;
                    assert!((numeric - column[k]).abs() < 1e-6, "J{} 행 {row}", k + 1);
                }
            }
        }
    }

    /// 버팀 토크: 링크 2에 단 1 kg이 J2에서 x로 0.2 m 떨어지면 J2는 1 × 9.81 × 0.2를 y 둘레로 버틴다. J1(z 축)은
    /// 중력을 버티지 않고, 든 짐은 링크 6과 같이 더해진다. 축 기울기와 원점 비낌은 보지 않는다. 모멘트는 앞 링크에서 본
    /// 벡터다: J1에는 팔이 향한 쪽(0.4 rad)으로 돈 x, y 성분이 걸린다.
    #[test]
    fn holding_torques_follow_the_lever() {
        use crate::statics::{Masses, Payload};
        let mut center = [[0.0; 3]; 6];
        center[1] = [0.2, 0.0, 0.0];
        let mut mass = [0.0; 6];
        mass[1] = 1.0;
        let masses = Masses::new(9.81, mass, center).unwrap();
        let q = [0.4, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tau = masses.holding_torques(&arm(), &q, None);
        // 힘 (0, 0, −9.81)이 x 0.2 m에 걸리면 y 둘레 모멘트 r × F = +1.962이고, 버티는 토크는 그 반대다
        assert!((tau[1] + 1.962).abs() < 1e-12, "{tau:?}");
        assert!(tau[0].abs() < 1e-12 && tau[2].abs() < 1e-12, "{tau:?}");
        let moments = masses.holding_moments(&arm(), &q, None);
        let at_base = [1.962 * 0.4f64.sin(), -1.962 * 0.4f64.cos(), 0.0];
        for (got, want) in [(moments[0], at_base), (moments[1], [0.0, -1.962, 0.0])] {
            assert!(
                (0..3).all(|i| (got[i] - want[i]).abs() < 1e-12),
                "{moments:?}"
            );
        }
        // J2를 90° 세우면(무게 중심이 J2 바로 위) 버틸 것이 없다
        let up = masses.holding_torques(&arm(), &[0.0, -PI / 2.0, 0.0, 0.0, 0.0, 0.0], None);
        assert!(up[1].abs() < 1e-12, "{up:?}");
        let payload = Payload {
            mass: 0.1,
            center: [0.0, 0.05, 0.0],
        };
        let with = masses.holding_torques(&arm(), &[0.0, 0.5, 0.3, 0.2, 0.0, 0.0], Some(payload));
        let without = masses.holding_torques(&arm(), &[0.0, 0.5, 0.3, 0.2, 0.0, 0.0], None);
        assert!((with[1] - without[1]).abs() > 0.01);
        assert_eq!(
            masses.holding_torques(&tilted_arm().with_shifts(shifts()).unwrap(), &q, None),
            masses.holding_torques(&arm(), &q, None)
        );
        assert!(Masses::new(9.81, [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0], center).is_err());
    }
}
