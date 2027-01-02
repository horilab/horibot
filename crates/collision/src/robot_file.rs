//! 로봇 모델 파일: 컨트롤러가 로봇 설정과 설치 설정에서 꺼내 PC의 모듈에 내주는 값 (docs/decisions/0046의 5, 9,
//! 0023의 1). 로봇 모듈(장면과 길 찾기)과 카메라 캘리브레이션 모듈이 이 파일 하나로 같은 로봇 모델을 쓴다:
//! 모듈이 로봇 설정을 따로 읽으면 모델이 두 벌이 된다.
//!
//! 컨트롤러의 `model` 명령이 쓴다 (`cargo run -p horibot-controller -- model --out <파일>`). 길이는 m, 각은 rad,
//! 여유와 평면은 mm다. 컨트롤러에 붙은 모듈은 같은 값을 API의 로봇 모델 받기로 받는다 (0050의 1).

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use horibot_kinematics::Kinematics;
use serde::{Deserialize, Serialize};

use crate::{CollisionSettings, Fingers, Model, RestContact, Robot, SafetyPlane};

/// 로봇 모델 파일.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotFile {
    /// 기구학의 지문 (API 인사의 `kinematics_hash`와 같다)
    pub kinematics_hash: String,
    /// 관절마다 부모 좌표계에서 본 설계 원점 [m] (영점 자세에서 모든 링크 좌표계가 베이스와 같은 방향)
    pub origins_m: [[f64; 3]; 6],
    /// 관절마다 원점이 설계에서 비낀 만큼 [m]: 부모 좌표계에서 본 옮김 (보정 결과, 0049의 5). 실제 원점은 둘의 합이다.
    /// 없으면 0이다
    #[serde(default)]
    pub shifts_m: [[f64; 3]; 6],
    /// 관절 축 (부모 좌표계)
    pub axes: [[f64; 3]; 6],
    /// 관절마다 축의 작은 기울기: 부모 좌표계에서 본 회전 벡터 [rad] (보정 결과, 0049의 5). 원점으로 옮긴 뒤 이만큼
    /// 돌리고 관절 축으로 돈다. 없으면 0이다
    #[serde(default)]
    pub tilts_rad: [[f64; 3]; 6],
    /// 플랜지: J6 좌표계에서 본 회전(행이 먼저)과 위치 [m]
    pub flange_rotation: [[f64; 3]; 3],
    pub flange_position_m: [f64; 3],
    /// 도구 끝점: 플랜지 좌표계에서 본 위치 [m] (설치 설정)
    pub tool_m: [f64; 3],
    /// 관절마다 소프트 한계 [아래, 위] [rad]
    pub limits_rad: [[f64; 2]; 6],
    /// 관절마다 이동 한계: 로봇 모듈이 찾은 길의 비용(관절마다의 한계로 잰 시간, 0055의 3)을 잰다
    pub motion: MotionFile,
    /// 이름 붙은 자세 [rad]
    pub poses_rad: BTreeMap<String, [f64; 6]>,
    /// 부딪힘 검사의 여유 [mm]
    pub margin_mm: f64,
    /// 안전 평면 (설치 설정)
    pub planes: Vec<PlaneFile>,
    /// 쉬는 자세의 닿음
    pub rest_contact: Option<RestContactFile>,
    /// 달린 그리퍼의 다 벌린 열림 폭 [mm]. 그리퍼가 없으면 없다
    pub gripper_max_width_mm: Option<f64>,
    /// 관절 각 보정 (0049의 5): 서보가 읽은 각 → 실제 관절 각. 보정이 없으면 없다
    #[serde(default)]
    pub correction: Option<CorrectionFile>,
}

/// 관절 J1 ~ J6의 이동 한계: 빠르기 몫 100 %의 값 (로봇 설정의 `[joints.<이름>]`, 없으면 `[run_loop]`, 0032의 관절마다
/// 이동 한계). 컨트롤러가 관절 이동을 계획하는 한계와 같다.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotionFile {
    /// 속도 [rad/s]
    pub speed_rad_s: [f64; 6],
    /// 가속 [rad/s²]
    pub acceleration_rad_s2: [f64; 6],
    /// 저크 [rad/s³]
    pub jerk_rad_s3: [f64; 6],
}

/// 관절 각 보정: 실제 각 = 읽은 각 + 표(버팀 토크) + 한결같은 몫 + 주기(읽은 각) + 옆 무게의 몫. 버팀 토크와 옆 무게는 이
/// 무게 모형이 설계 기구학(축 기울기와 원점 비낌 없이)으로 읽은 각에서 낸다 (컨트롤러의 `correction`, 카메라
/// 캘리브레이션 모듈의 `correction`과 같은 셈).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CorrectionFile {
    /// 보정 결과 파일과 무게 모형의 지문
    pub fingerprint: String,
    pub gravity_m_s2: f64,
    /// 링크 1 ~ 6의 질량 [kg]과 링크 좌표계에서 본 무게 중심 [m]
    pub mass_kg: [f64; 6],
    pub center_m: [[f64; 3]; 6],
    /// 관절마다 한결같은 몫 [rad]
    pub offsets_rad: [f64; 6],
    /// 관절마다 버팀 토크 [N·m] → 더할 각 [rad]의 마디 (마디 사이는 곧게, 끝 밖은 끝 값). 표가 없는 관절은 없다
    pub tables: [Option<TableFile>; 6],
    /// 관절마다 읽은 각 q를 따라 되풀이되는 몫 [rad]: [s1, c1, s2, c2, …] → Σ(s_n·sin nq + c_n·cos nq)
    #[serde(default)]
    pub waves_rad: [Vec<f64>; 6],
    /// 관절마다 옆 무게의 몫 [rad/(N·m)]: 버티는 모멘트(앞 링크에서 본 x, y, z)와의 내적을 더한다. 관절 축 성분은 0이다
    #[serde(default)]
    pub sides_rad_per_nm: [[f64; 3]; 6],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TableFile {
    pub torque_nm: Vec<f64>,
    pub add_rad: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlaneFile {
    pub name: String,
    pub normal: [f64; 3],
    pub offset_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RestContactFile {
    /// 앉는 묶음
    pub groups: Vec<String>,
    /// 받침 (묶음이나 안전 평면의 이름). 2027-01-02 전의 파일에는 이 칸이 없고 `groups`가 [앉는 묶음, 받침]이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on: Option<String>,
    pub to: String,
    pub within_rad: f64,
}

impl RestContactFile {
    fn contact(&self) -> RestContact {
        let mut groups = self.groups.clone();
        // 옛 꼴은 받침이 묶음 목록의 끝이다
        let on = self.on.clone().or_else(|| groups.pop());
        RestContact {
            groups,
            on: on.unwrap_or_default(),
            to: self.to.clone(),
            within: self.within_rad,
        }
    }
}

impl RobotFile {
    /// 기구학, 부딪힘 검사의 기준, 한계, 이동 한계, 자세, 그리퍼 폭으로 만든다 (컨트롤러가 부른다).
    pub fn new(
        kinematics: &Kinematics,
        collision: &CollisionSettings,
        limits: [[f64; 2]; 6],
        motion: MotionFile,
        poses: &BTreeMap<String, [f64; 6]>,
        gripper_max_width: Option<f64>,
    ) -> Self {
        Self {
            kinematics_hash: kinematics.fingerprint(),
            origins_m: *kinematics.design_origins(),
            shifts_m: kinematics.shifts(),
            axes: kinematics.axes(),
            tilts_rad: kinematics.tilts(),
            flange_rotation: kinematics.flange_rotation(),
            flange_position_m: kinematics.flange_position(),
            tool_m: kinematics.tool(),
            limits_rad: limits,
            motion,
            poses_rad: poses.clone(),
            margin_mm: collision.margin_mm,
            planes: collision
                .planes
                .iter()
                .map(|p| PlaneFile {
                    name: p.name.clone(),
                    normal: p.normal,
                    offset_mm: p.offset_mm,
                })
                .collect(),
            rest_contact: collision.rest_contact.as_ref().map(|c| RestContactFile {
                groups: c.groups.clone(),
                on: Some(c.on.clone()),
                to: c.to.clone(),
                within_rad: c.within,
            }),
            gripper_max_width_mm: gripper_max_width,
            correction: None,
        }
    }

    /// 관절 각 보정을 싣는다.
    pub fn with_correction(mut self, correction: Option<CorrectionFile>) -> Self {
        self.correction = correction;
        self
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        let file: Self =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        file.checked()
            .map_err(|e| format!("{}: {e}", path.display()))
    }

    /// 로봇 모델 받기의 답(API)에서 읽는다. 파일과 같은 값이다.
    pub fn from_value(value: serde_json::Value) -> Result<Self, String> {
        let file: Self = serde_json::from_value(value).map_err(|e| e.to_string())?;
        file.checked()
    }

    /// 적힌 기구학 지문이 값으로 셈한 것과 같아야 한다.
    fn checked(self) -> Result<Self, String> {
        let kinematics = self.kinematics()?;
        if kinematics.fingerprint() != self.kinematics_hash {
            return Err(format!(
                "기구학 지문이 {}인데 값으로 셈하면 {}다",
                self.kinematics_hash,
                kinematics.fingerprint()
            ));
        }
        Ok(self)
    }

    pub fn kinematics(&self) -> Result<Kinematics, String> {
        Kinematics::new(
            self.origins_m,
            self.axes,
            self.flange_rotation,
            self.flange_position_m,
        )?
        .with_tool(self.tool_m)
        .with_tilts(self.tilts_rad)?
        .with_shifts(self.shifts_m)
    }

    pub fn collision(&self) -> CollisionSettings {
        CollisionSettings {
            margin_mm: self.margin_mm,
            planes: self
                .planes
                .iter()
                .map(|p| SafetyPlane {
                    name: p.name.clone(),
                    normal: p.normal,
                    offset_mm: p.offset_mm,
                })
                .collect(),
            rest_contact: self.rest_contact.as_ref().map(RestContactFile::contact),
        }
    }

    /// 형상 자료(`dir`, 보통 `data/collision`)로 부딪힘 검사를 만든다.
    pub fn model(&self, dir: &Path, fingers: Fingers) -> Result<Model, String> {
        let kinematics = self.kinematics()?;
        let collision = self.collision();
        Model::load(
            dir,
            &Robot {
                kinematics: &kinematics,
                collision: &collision,
                poses: &self.poses_rad,
                gripper_max_width: self.gripper_max_width_mm,
            },
            fingers,
        )
    }

    /// 이름 붙은 자세 [rad].
    pub fn pose(&self, name: &str) -> Option<[f64; 6]> {
        self.poses_rad.get(name).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 받침 칸이 없던 때의 모델 파일(기록에 남은 것)도 같은 뜻으로 읽는다.
    #[test]
    fn an_old_file_has_the_support_at_the_end_of_its_groups() {
        let read = |text: &str| -> RestContact {
            serde_json::from_str::<RestContactFile>(text)
                .expect("읽힌다")
                .contact()
        };
        let old = read(r#"{"groups": ["아래팔", "선반"], "to": "rest_above", "within_rad": 0.03}"#);
        let new =
            read(r#"{"groups": ["아래팔"], "on": "선반", "to": "rest_above", "within_rad": 0.03}"#);
        assert_eq!(old, new);
        assert_eq!((new.groups.len(), new.on.as_str()), (1, "선반"));
    }
}
