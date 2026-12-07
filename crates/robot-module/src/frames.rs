//! 셀 좌표계와 베이스 좌표계 (docs/decisions/0050-application-path.md의 3): 버스의 자세와 장면은 셀 좌표계이고,
//! 컨트롤러 API와 부딪힘 검사는 이 로봇의 베이스 좌표계다. 바꾸는 값은 컨트롤러 인사의 `base`(셀 좌표계에서 본 베이스
//! 자세, 설치 설정의 `[base]`)다.

use horibot_api::Pose;
use horibot_kinematics::{Mat3, Vec3, quaternion, rotation};

/// 강체 변환: 회전(행이 먼저)과 옮김 [mm]. `a.then(b)`가 아니라 행렬처럼 `a * b`의 차례로 잇는다 ([`Rigid::compose`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid {
    pub rotation: Mat3,
    pub translation_mm: Vec3,
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid {
        rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        translation_mm: [0.0; 3],
    };

    /// API의 자세에서. 사원수가 틀리면 (크기 0, 수가 아님) 없다.
    pub fn from_pose(pose: &Pose) -> Option<Self> {
        if !pose.xyz_mm.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(Self {
            rotation: rotation(pose.quat_xyzw)?,
            translation_mm: pose.xyz_mm,
        })
    }

    /// API의 자세로.
    pub fn to_pose(&self) -> Pose {
        Pose {
            xyz_mm: self.translation_mm,
            quat_xyzw: quaternion(&self.rotation),
        }
    }

    /// `self * other`: `other`가 가리키는 좌표계를 `self`의 좌표계에서 본다.
    pub fn compose(&self, other: &Rigid) -> Rigid {
        Rigid {
            rotation: multiply(&self.rotation, &other.rotation),
            translation_mm: self.apply(&other.translation_mm),
        }
    }

    pub fn inverse(&self) -> Rigid {
        let rotation = transpose(&self.rotation);
        let t = rotate(&rotation, &self.translation_mm);
        Rigid {
            rotation,
            translation_mm: t.map(|v| -v),
        }
    }

    /// 점을 옮긴다 [mm].
    pub fn apply(&self, p: &Vec3) -> Vec3 {
        let r = rotate(&self.rotation, p);
        std::array::from_fn(|i| r[i] + self.translation_mm[i])
    }

    /// 방향을 돌린다 (옮기지 않는다).
    pub fn turn(&self, v: &Vec3) -> Vec3 {
        rotate(&self.rotation, v)
    }
}

/// 셀 좌표계에서 본 베이스 자세.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellFrame {
    /// 베이스 좌표계 → 셀 좌표계
    base_in_cell: Rigid,
}

impl CellFrame {
    /// 셀과 베이스가 같다 (설치 설정에 `[base]`가 없을 때와 같다).
    pub const IDENTITY: CellFrame = CellFrame {
        base_in_cell: Rigid::IDENTITY,
    };

    /// 인사의 `base`에서. 사원수가 틀리면 (크기 0, 수가 아님) 없다.
    pub fn new(base: &Pose) -> Option<Self> {
        Some(Self {
            base_in_cell: Rigid::from_pose(base)?,
        })
    }

    /// 베이스 좌표계의 점 → 셀 좌표계 [mm].
    pub fn point_to_cell(&self, p: &Vec3) -> Vec3 {
        self.base_in_cell.apply(p)
    }

    /// 셀 좌표계의 점 → 베이스 좌표계 [mm].
    pub fn point_to_base(&self, p: &Vec3) -> Vec3 {
        self.base_in_cell.inverse().apply(p)
    }

    /// 베이스 좌표계의 자세 → 셀 좌표계.
    pub fn to_cell(&self, pose: &Pose) -> Pose {
        match Rigid::from_pose(pose) {
            Some(rigid) => self.base_in_cell.compose(&rigid).to_pose(),
            None => pose.clone(),
        }
    }

    /// 셀 좌표계의 자세 → 베이스 좌표계. 사원수가 틀리면 없다.
    pub fn to_base(&self, pose: &Pose) -> Option<Pose> {
        Some(self.rigid_to_base(&Rigid::from_pose(pose)?).to_pose())
    }

    /// 셀 좌표계의 변환 → 베이스 좌표계.
    pub fn rigid_to_base(&self, rigid: &Rigid) -> Rigid {
        self.base_in_cell.inverse().compose(rigid)
    }

    /// 베이스 좌표계의 변환 → 셀 좌표계.
    pub fn rigid_to_cell(&self, rigid: &Rigid) -> Rigid {
        self.base_in_cell.compose(rigid)
    }

    /// 셀 좌표계의 방향(옮김) → 베이스 좌표계.
    pub fn direction_to_base(&self, v: &Vec3) -> Vec3 {
        self.base_in_cell.inverse().turn(v)
    }
}

fn rotate(m: &Mat3, v: &Vec3) -> Vec3 {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

fn multiply(a: &Mat3, b: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

fn transpose(m: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 셀에서 베이스가 z 둘레로 90° 돌고 (100, 200, 10) mm에 있다.
    fn frame() -> CellFrame {
        let half = std::f64::consts::FRAC_PI_4;
        CellFrame::new(&Pose {
            xyz_mm: [100.0, 200.0, 10.0],
            quat_xyzw: [0.0, 0.0, half.sin(), half.cos()],
        })
        .unwrap()
    }

    #[test]
    fn a_point_goes_to_the_cell_and_back() {
        let f = frame();
        // 베이스의 +x는 셀의 +y다
        let cell = f.point_to_cell(&[50.0, 0.0, 0.0]);
        assert!((cell[0] - 100.0).abs() < 1e-9 && (cell[1] - 250.0).abs() < 1e-9);
        let back = f.point_to_base(&cell);
        assert!((back[0] - 50.0).abs() < 1e-9 && back[1].abs() < 1e-9 && back[2].abs() < 1e-9);
    }

    #[test]
    fn a_pose_goes_to_the_cell_and_back() {
        let f = frame();
        let pose = Pose {
            xyz_mm: [10.0, 20.0, 30.0],
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let cell = f.to_cell(&pose);
        // 돌지 않은 자세는 셀에서 베이스만큼 돌았다
        let half = std::f64::consts::FRAC_PI_4;
        assert!((cell.quat_xyzw[2] - half.sin()).abs() < 1e-9);
        let back = f.to_base(&cell).unwrap();
        for (a, b) in back.xyz_mm.iter().zip(pose.xyz_mm) {
            assert!((a - b).abs() < 1e-9);
        }
        assert!((back.quat_xyzw[3] - 1.0).abs() < 1e-9);
        // 셀과 베이스가 같으면 그대로다
        let same = CellFrame::IDENTITY.to_cell(&pose);
        assert_eq!(same.xyz_mm, pose.xyz_mm);
    }

    #[test]
    fn a_rigid_and_its_inverse_cancel() {
        let half = 0.4f64;
        let a = Rigid::from_pose(&Pose {
            xyz_mm: [5.0, -7.0, 12.0],
            quat_xyzw: [half.sin() * 0.6, 0.0, half.sin() * 0.8, half.cos()],
        })
        .unwrap();
        let p = [3.0, 4.0, 5.0];
        let back = a.inverse().apply(&a.apply(&p));
        for (x, y) in back.iter().zip(p) {
            assert!((x - y).abs() < 1e-9);
        }
        let id = a.compose(&a.inverse());
        assert!(id.translation_mm.iter().all(|v| v.abs() < 1e-9));
    }
}
