//! 관절 각 보정 (docs/decisions/0049의 5, 0044의 3과 4): 서보가 읽은 각 ↔ 실제 관절 각.
//!
//! 3D 프린터로 뽑은 관절은 무게를 버티는 만큼 서보 축과 링크 사이가 비틀리고, 각 센서는 한 바퀴 도는 동안 규칙적으로
//! 어긋난다. 서보의 각 센서는 서보 축에 있어 이 몫을 모른다. 그래서
//!
//! 실제 각 = 읽은 각 + 한결같은 몫 + 표(버팀 토크) + 주기(읽은 각) + 옆 무게의 몫
//!
//! - 표: 관절마다 버팀 토크 → 더할 각의 마디다. 마디 사이는 곧게, 끝 밖은 끝 값이다. 카메라 캘리브레이션 모듈이 고른
//!   꼴로 표를 채운다 (`horibot_camera_calibration.correction`): 꼴이 바뀌어도 이 코드는 그대로다.
//! - 주기: 읽은 각 q를 따라 Σ(s_n·sin nq + c_n·cos nq). 한 바퀴에 한 번이 n = 1이다.
//! - 옆 무게: 관절 축이 아닌 두 축으로 걸리는 버티는 모멘트(앞 링크에서 본)에 비례해 관절이 도는 몫이다.
//! - 버팀 토크와 옆 무게는 무게 모형(`data/masses.json`)이 설계 기구학(축 기울기와 원점 비낌 없이)으로 **읽은 각**에서
//!   낸다.
//!
//! - 읽기 (`actual`): 읽은 각 → 실제 각은 바로 셈한다.
//! - 쓰기 (`servo_for`): 실제 각 → 서보 각은 s = q − 보정(τ(s))를 되풀이로 푼다 (J2의 토크 0 둘레가 가팔라 많아야
//!   수십 번, 한 번이 수 µs).
//! - 축 기울기와 원점 비낌은 로봇 모델(기구학)에 단다 ([`Settings::calibrate`](crate::settings::Settings::calibrate)).
//! - 값은 보정 결과 파일(`calibration.toml`)에 있다: 컨트롤러 파이의 [`PI_PATH`]가 있으면 그것, 없으면 로봇 설정 옆의
//!   처음 값 (설치 설정과 같다). 무게 모형은 로봇 설정 옆의 `masses.json`이다 (설계 값이라 판과 같이 간다).

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use horibot_kinematics::statics::{Masses, Payload};
use horibot_kinematics::{Kinematics, Vec3, dot, short_hash};
use serde::Deserialize;

use crate::settings::JOINT_NAMES;

/// 컨트롤러 파이의 보정 결과. 없으면 판 폴더의 처음 값을 읽는다
pub const PI_PATH: &str = "/var/lib/horilab/settings/calibration.toml";
/// 처음 값의 파일 이름: 로봇 설정과 같은 폴더에 있다
pub const FILE_NAME: &str = "calibration.toml";
/// 무게 모형의 파일 이름: 로봇 설정과 같은 폴더에 있다
pub const MASSES_FILE: &str = "masses.json";
/// 보정 없이 돌릴 때 `--calibration`에 주는 이름
pub const NONE: &str = "none";
/// 더할 각이 이보다 크면 받지 않는다 [°]: 단위를 잘못 적은 값을 막는다 (보정은 많아야 몇 도)
const MAX_ADD_DEG: f64 = 15.0;
/// 주기의 한 몫이 이보다 크면 받지 않는다 [°] (보정은 1° 안팎)
const MAX_WAVE_DEG: f64 = 5.0;
/// 주기는 한 바퀴에 네 번까지 적는다 (사인과 코사인 하나씩)
const MAX_WAVE_LEN: usize = 8;
/// 옆 무게의 몫이 이보다 크면 받지 않는다 [°/(N·m)] (보정은 1 안팎)
const MAX_SIDE_DEG_PER_NM: f64 = 30.0;
/// 서보 각 되풀이를 멈추는 차 [rad]와 가장 많은 수
const SERVO_TOLERANCE: f64 = 1e-10;
const SERVO_MAX_ROUNDS: usize = 100;

/// `--calibration`을 주지 않았을 때 읽을 파일: 컨트롤러 파이에 깔린 것이 있으면 그것, 없으면 로봇 설정 옆의 처음 값.
pub fn default_path(robot_settings: &Path) -> PathBuf {
    let pi = Path::new(PI_PATH);
    if pi.is_file() {
        pi.to_path_buf()
    } else {
        beside(robot_settings, FILE_NAME)
    }
}

/// 로봇 설정 옆의 무게 모형.
pub fn masses_path(robot_settings: &Path) -> PathBuf {
    beside(robot_settings, MASSES_FILE)
}

fn beside(robot_settings: &Path, name: &str) -> PathBuf {
    robot_settings
        .parent()
        .map_or_else(|| PathBuf::from(name), |dir| dir.join(name))
}

/// 토크 [N·m] → 더할 각 [rad]의 마디.
#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    torque: Vec<f64>,
    add: Vec<f64>,
}

impl Table {
    fn new(torque: Vec<f64>, add_deg: &[f64]) -> Result<Self, String> {
        if torque.is_empty() || torque.len() != add_deg.len() {
            return Err(format!(
                "torque_nm({}개)와 add_deg({}개)는 수가 같고 하나 이상이다",
                torque.len(),
                add_deg.len()
            ));
        }
        if !torque.iter().chain(add_deg).all(|v| v.is_finite()) {
            return Err("마디에 수가 아닌 값이 있다".to_owned());
        }
        if torque.windows(2).any(|w| w[1] <= w[0]) {
            return Err("torque_nm은 늘어나는 차례다".to_owned());
        }
        if let Some(big) = add_deg.iter().find(|v| v.abs() > MAX_ADD_DEG) {
            return Err(format!("add_deg가 ±{MAX_ADD_DEG}°를 넘는다: {big}"));
        }
        Ok(Self {
            torque,
            add: add_deg.iter().map(|v| v.to_radians()).collect(),
        })
    }

    /// 토크에서 더할 각 [rad]: 마디 사이는 곧게, 끝 밖은 끝 값.
    pub fn at(&self, tau: f64) -> f64 {
        let n = self.torque.len();
        if tau <= self.torque[0] {
            return self.add[0];
        }
        if tau >= self.torque[n - 1] {
            return self.add[n - 1];
        }
        let k = self.torque.partition_point(|t| *t <= tau);
        let (t0, t1) = (self.torque[k - 1], self.torque[k]);
        let (a0, a1) = (self.add[k - 1], self.add[k]);
        a0 + (a1 - a0) * (tau - t0) / (t1 - t0)
    }

    /// 마디의 토크 [N·m]와 더할 각 [rad] (로봇 모델 파일에 싣는다).
    pub fn knots(&self) -> (&[f64], &[f64]) {
        (&self.torque, &self.add)
    }
}

/// 값을 낸 기록.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub records: Vec<String>,
    pub date: String,
    pub fit: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CalibrationFile {
    source: Source,
    #[serde(default)]
    axes: BTreeMap<String, AxisFile>,
    #[serde(default)]
    joints: BTreeMap<String, JointFile>,
}

/// 읽은 각 `q` [rad]를 따라 되풀이되는 몫: [s1, c1, s2, c2, …] → Σ(s_n·sin nq + c_n·cos nq).
fn wave_at(wave: &[f64], q: f64) -> f64 {
    wave.as_chunks::<2>()
        .0
        .iter()
        .zip(1..)
        .map(|(&[s, c], n)| {
            let (sin, cos) = (f64::from(n) * q).sin_cos();
            s * sin + c * cos
        })
        .sum()
}

/// 관절 축(J1과 J5는 z, 나머지는 y)이 아닌 두 축의 값을 x, y, z 차례의 벡터로 옮긴다. 관절 축의 성분은 0이다.
fn beside_axis(joint: usize, values: [f64; 2]) -> Vec3 {
    let [a, b] = values;
    if joint == 0 || joint == 4 {
        [a, b, 0.0]
    } else {
        [a, 0.0, b]
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AxisFile {
    /// 축에 수직인 두 축(x, y, z 가운데 관절 축이 아닌 둘, 그 차례) 성분의 회전 벡터 [°]
    #[serde(default)]
    tilt_deg: [f64; 2],
    /// 관절의 원점이 설계에서 비낀 만큼: 부모 좌표계에서 본 옮김 [mm]
    #[serde(default)]
    shift_mm: Vec3,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JointFile {
    /// 표를 채운 꼴과 값 (카메라 캘리브레이션 모듈이 읽는다. 컨트롤러는 보지 않는다)
    #[allow(dead_code)]
    form: Option<toml::Table>,
    #[serde(default)]
    offset_deg: f64,
    torque_nm: Option<Vec<f64>>,
    add_deg: Option<Vec<f64>>,
    /// 읽은 각을 따라 되풀이되는 몫 [°]: [s1, c1, s2, c2, …] (한 바퀴에 한 번의 사인과 코사인, 두 번의 사인과 코사인, …)
    #[serde(default)]
    wave_deg: Vec<f64>,
    /// 관절 축이 아닌 두 축(x, y, z 차례, 앞 링크의 좌표)으로 버티는 모멘트 1 N·m마다 더할 각 [°]
    #[serde(default)]
    side_deg_per_nm: [f64; 2],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MassesFile {
    #[allow(dead_code)]
    note: String,
    gravity_m_s2: f64,
    links: Vec<LinkMassFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LinkMassFile {
    link: usize,
    mass_kg: f64,
    center_m: Vec3,
}

/// 무게 모형 파일을 읽는다.
pub fn parse_masses(text: &str) -> Result<Masses, String> {
    let file: MassesFile = serde_json::from_str(text).map_err(|e| e.to_string())?;
    let mut mass = [f64::NAN; 6];
    let mut center = [[0.0; 3]; 6];
    for link in &file.links {
        if !(1..=6).contains(&link.link) || mass[link.link - 1].is_finite() {
            return Err(format!("링크 번호는 1 ~ 6이 하나씩이다: {}", link.link));
        }
        mass[link.link - 1] = link.mass_kg;
        center[link.link - 1] = link.center_m;
    }
    if let Some(k) = mass.iter().position(|m| m.is_nan()) {
        return Err(format!("링크 {}의 질량이 없다", k + 1));
    }
    Masses::new(file.gravity_m_s2, mass, center)
}

/// 관절 각 보정.
#[derive(Debug, Clone, PartialEq)]
pub struct Correction {
    tables: [Option<Table>; 6],
    /// 한결같은 몫 [rad]
    offsets: [f64; 6],
    /// 읽은 각을 따라 되풀이되는 몫 [rad]: [s1, c1, s2, c2, …]
    waves: [Vec<f64>; 6],
    /// 옆 무게의 몫 [rad/(N·m)]: 버티는 모멘트(앞 링크의 좌표)와 내적한다. 관절 축의 성분은 0이다
    sides: [Vec3; 6],
    /// 축 기울기: 부모 좌표계에서 본 회전 벡터 [rad]
    tilts: [Vec3; 6],
    /// 원점 비낌: 부모 좌표계에서 본 옮김 [m]
    shifts: [Vec3; 6],
    masses: Option<Masses>,
    source: Option<Source>,
    /// 보정 결과 파일과 무게 모형의 지문 (기록과 상태에 남긴다). 보정이 없으면 `none`([`NONE`])
    fingerprint: String,
}

impl Correction {
    /// 보정 없음: 실제 각 = 읽은 각 (시험대, 맨 서보, 보정 전의 로봇).
    pub fn none() -> Self {
        Self {
            tables: Default::default(),
            offsets: [0.0; 6],
            waves: Default::default(),
            sides: [[0.0; 3]; 6],
            tilts: [[0.0; 3]; 6],
            shifts: [[0.0; 3]; 6],
            masses: None,
            source: None,
            fingerprint: NONE.to_owned(),
        }
    }

    /// 보정 결과 파일과 무게 모형 파일을 읽는다.
    pub fn load(path: &Path, masses: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        let masses_text = fs::read_to_string(masses)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", masses.display()))?;
        Self::parse(&text, &masses_text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// 글을 읽어 검사한다.
    pub fn parse(text: &str, masses_text: &str) -> Result<Self, String> {
        let file: CalibrationFile = toml::from_str(text).map_err(|e| e.to_string())?;
        let masses = parse_masses(masses_text).map_err(|e| format!("무게 모형: {e}"))?;
        let mut problems = Vec::new();
        let mut tables: [Option<Table>; 6] = Default::default();
        let mut offsets = [0.0; 6];
        let mut waves: [Vec<f64>; 6] = Default::default();
        let mut sides = [[0.0; 3]; 6];
        let mut tilts = [[0.0; 3]; 6];
        let mut shifts = [[0.0; 3]; 6];
        for (name, joint) in &file.joints {
            let Some(k) = JOINT_NAMES.iter().position(|n| n == name) else {
                problems.push(format!("joints.{name}: 모르는 관절이다"));
                continue;
            };
            if !(joint.offset_deg.is_finite() && joint.offset_deg.abs() <= MAX_ADD_DEG) {
                problems.push(format!(
                    "joints.{name}.offset_deg는 ±{MAX_ADD_DEG}° 안의 수다: {}",
                    joint.offset_deg
                ));
            }
            offsets[k] = joint.offset_deg.to_radians();
            let wave = &joint.wave_deg;
            if wave.len() % 2 != 0
                || wave.len() > MAX_WAVE_LEN
                || !wave.iter().all(|v| v.abs() <= MAX_WAVE_DEG)
            {
                problems.push(format!(
                    "joints.{name}.wave_deg는 사인과 코사인의 짝 {}개까지이고 하나가 ±{MAX_WAVE_DEG}° 안이다: {wave:?}",
                    MAX_WAVE_LEN / 2
                ));
            }
            waves[k] = wave.iter().map(|v| v.to_radians()).collect();
            let side = joint.side_deg_per_nm;
            if !side.iter().all(|v| v.abs() <= MAX_SIDE_DEG_PER_NM) {
                problems.push(format!(
                    "joints.{name}.side_deg_per_nm은 ±{MAX_SIDE_DEG_PER_NM}°/(N·m) 안의 수 둘이다: {side:?}"
                ));
            }
            sides[k] = beside_axis(k, side.map(f64::to_radians));
            match (&joint.torque_nm, &joint.add_deg) {
                (None, None) => {}
                (Some(torque), Some(add)) => match Table::new(torque.clone(), add) {
                    Ok(table) => tables[k] = Some(table),
                    Err(e) => problems.push(format!("joints.{name}: {e}")),
                },
                _ => problems.push(format!("joints.{name}: torque_nm과 add_deg는 같이 적는다")),
            }
        }
        for (name, axis) in &file.axes {
            let Some(k) = JOINT_NAMES.iter().position(|n| n == name) else {
                problems.push(format!("axes.{name}: 모르는 관절이다"));
                continue;
            };
            tilts[k] = beside_axis(k, axis.tilt_deg.map(f64::to_radians));
            shifts[k] = axis.shift_mm.map(|v| v * 1e-3);
        }
        if !problems.is_empty() {
            return Err(format!(
                "고칠 것 {}가지\n- {}",
                problems.len(),
                problems.join("\n- ")
            ));
        }
        Ok(Self {
            tables,
            offsets,
            waves,
            sides,
            tilts,
            shifts,
            masses: Some(masses),
            source: Some(file.source),
            fingerprint: short_hash(&format!("{text}\n{masses_text}")),
        })
    }

    /// 이 관절의 각을 고치는가 (표, 한결같은 몫, 주기, 옆 무게 가운데 하나라도 있다).
    fn corrects(&self, joint: usize) -> bool {
        self.tables[joint].is_some()
            || self.offsets[joint] != 0.0
            || self.waves[joint].iter().any(|v| *v != 0.0)
            || self.sides[joint].iter().any(|v| *v != 0.0)
    }

    /// 관절 각 보정이 있는가 (축 기울기와 원점 비낌은 로봇 모델에 달아 여기서 보지 않는다).
    pub fn active(&self) -> bool {
        (0..6).any(|joint| self.corrects(joint))
    }

    /// 축 기울기 (로봇 모델에 단다).
    pub fn tilts(&self) -> [Vec3; 6] {
        self.tilts
    }

    /// 원점 비낌 (로봇 모델에 단다).
    pub fn shifts(&self) -> [Vec3; 6] {
        self.shifts
    }

    pub fn fingerprint(&self) -> &str {
        &self.fingerprint
    }

    pub fn source(&self) -> Option<&Source> {
        self.source.as_ref()
    }

    pub fn masses(&self) -> Option<&Masses> {
        self.masses.as_ref()
    }

    pub fn tables(&self) -> &[Option<Table>; 6] {
        &self.tables
    }

    pub fn offsets(&self) -> [f64; 6] {
        self.offsets
    }

    /// 관절마다 읽은 각을 따라 되풀이되는 몫 [rad]: [s1, c1, s2, c2, …].
    pub fn waves(&self) -> &[Vec<f64>; 6] {
        &self.waves
    }

    /// 관절마다 옆 무게의 몫 [rad/(N·m)].
    pub fn sides(&self) -> [Vec3; 6] {
        self.sides
    }

    /// 읽은 각에 더할 값 [rad]. `design`은 버티는 모멘트를 셈할 설계 기구학이다 (축 기울기와 원점 비낌은 보지 않는다).
    pub fn delta(
        &self,
        design: &Kinematics,
        read: &[f64; 6],
        payload: Option<Payload>,
    ) -> [f64; 6] {
        let mut out: [f64; 6] =
            std::array::from_fn(|k| self.offsets[k] + wave_at(&self.waves[k], read[k]));
        if let Some(masses) = &self.masses {
            let moments = masses.holding_moments(design, read, payload);
            let axes = design.axes();
            for (k, moment) in moments.iter().enumerate() {
                if let Some(table) = &self.tables[k] {
                    out[k] += table.at(dot(axes[k], *moment));
                }
                out[k] += dot(self.sides[k], *moment);
            }
        }
        out
    }

    /// 서보가 읽은 각 → 실제 관절 각 [rad].
    pub fn actual(
        &self,
        design: &Kinematics,
        read: &[f64; 6],
        payload: Option<Payload>,
    ) -> [f64; 6] {
        let delta = self.delta(design, read, payload);
        std::array::from_fn(|k| read[k] + delta[k])
    }

    /// 실제 관절 각 → 서보가 읽어야 할 각 [rad]: s = q − 보정(τ(s))를 되풀이로 푼다. `start`는 처음 값이다 (앞 박자의
    /// 서보 각을 주면 몇 번에 끝난다).
    pub fn servo_for(
        &self,
        design: &Kinematics,
        actual: &[f64; 6],
        payload: Option<Payload>,
        start: Option<&[f64; 6]>,
    ) -> Result<[f64; 6], String> {
        if !self.active() {
            return Ok(*actual);
        }
        let mut servo = start.copied().unwrap_or(*actual);
        for _ in 0..SERVO_MAX_ROUNDS {
            let delta = self.delta(design, &servo, payload);
            let next: [f64; 6] = std::array::from_fn(|k| actual[k] - delta[k]);
            let change = next
                .iter()
                .zip(&servo)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            servo = next;
            if change < SERVO_TOLERANCE {
                return Ok(servo);
            }
        }
        Err(format!(
            "관절 각 보정의 서보 각이 {SERVO_MAX_ROUNDS}번 안에 풀리지 않았다: {:?}°",
            actual.map(f64::to_degrees)
        ))
    }

    /// 사람이 볼 한 줄.
    pub fn describe(&self) -> String {
        let axes = self.tilts.iter().chain(&self.shifts).flatten();
        if !self.active() && axes.into_iter().all(|v| *v == 0.0) {
            return "관절 각 보정 없음".to_owned();
        }
        let joints: Vec<&str> = (0..6)
            .filter(|joint| self.corrects(*joint))
            .map(|joint| JOINT_NAMES[joint])
            .collect();
        let size = |v: &Vec3| dot(*v, *v).sqrt();
        let mut leaning = Vec::new();
        for (k, name) in JOINT_NAMES.iter().enumerate() {
            let (tilt, shift) = (size(&self.tilts[k]), size(&self.shifts[k]));
            if tilt > 0.0 {
                leaning.push(format!("{name} 축 {:.2}°", tilt.to_degrees()));
            }
            if shift > 0.0 {
                leaning.push(format!("{name} 원점 {:.2} mm", shift * 1e3));
            }
        }
        let source = self
            .source
            .as_ref()
            .map(|s| format!(" ({}, 기록 {})", s.date, s.records.join(", ")))
            .unwrap_or_default();
        format!(
            "관절 각 보정 {} [{}]{}{source}",
            joints.join(", "),
            self.fingerprint,
            if leaning.is_empty() {
                String::new()
            } else {
                format!(", {}", leaning.join(", "))
            }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::Settings;

    fn repo(path: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(path)
    }

    fn design() -> Kinematics {
        Settings::load(&repo("data/robot.toml"))
            .unwrap()
            .kinematics
            .design()
    }

    fn correction() -> Correction {
        Correction::load(&repo("data/calibration.toml"), &repo("data/masses.json")).unwrap()
    }

    #[derive(Deserialize)]
    struct Check {
        tolerance_deg: f64,
        samples: Vec<Sample>,
    }

    #[derive(Deserialize)]
    struct Sample {
        q_read_rad: [f64; 6],
        tau_nm: [f64; 6],
        q_actual_rad: [f64; 6],
    }

    /// 카메라 캘리브레이션 모듈이 꼴로 바로 셈한 실제 각과 같다 (`data/calibration-check.json`): 버팀 토크는 1e-9 N·m,
    /// 실제 각은 표로 옮긴 어긋남 안이다. Python(`horibot_camera_calibration.correction`)도 같은 자세 묶음으로 본다.
    #[test]
    fn matches_the_calibration_module() {
        let text = fs::read_to_string(repo("data/calibration-check.json")).unwrap();
        let check: Check = serde_json::from_str(&text).unwrap();
        let (design, correction) = (design(), correction());
        let masses = correction.masses().unwrap();
        assert!(check.samples.len() > 20);
        for sample in &check.samples {
            let tau = masses.holding_torques(&design, &sample.q_read_rad, None);
            for (k, (got, want)) in tau.iter().zip(&sample.tau_nm).enumerate() {
                assert!(
                    (got - want).abs() < 1e-9,
                    "토크 {k}: {tau:?} {:?}",
                    sample.tau_nm
                );
            }
            let actual = correction.actual(&design, &sample.q_read_rad, None);
            for (k, (got, want)) in actual.iter().zip(&sample.q_actual_rad).enumerate() {
                let gap = (got - want).abs().to_degrees();
                assert!(gap <= check.tolerance_deg + 1e-9, "관절 {}: {gap}°", k + 1);
            }
        }
    }

    /// 실제 각 → 서보 각 → 실제 각이 돌아오고, 서보 각은 실제 각에서 많아야 몇 도다. 앞 박자의 서보 각에서 시작하면
    /// 같은 답이다.
    #[test]
    fn servo_angles_invert_the_correction() {
        let (design, correction) = (design(), correction());
        let mut seed = 1u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..500 {
            let q: [f64; 6] = std::array::from_fn(|_| (next() * 2.0 - 1.0) * 2.8);
            let servo = correction.servo_for(&design, &q, None, None).unwrap();
            let back = correction.actual(&design, &servo, None);
            for k in 0..6 {
                assert!((back[k] - q[k]).abs() < 1e-9, "{q:?}");
                assert!((servo[k] - q[k]).abs() < 6f64.to_radians(), "{q:?}");
            }
            let warm = correction
                .servo_for(&design, &q, None, Some(&servo))
                .unwrap();
            assert!(warm.iter().zip(&servo).all(|(a, b)| (a - b).abs() < 1e-9));
        }
    }

    /// 보정 없음은 각을 그대로 둔다. 표는 마디 사이를 곧게 잇고 끝 밖은 끝 값이다.
    #[test]
    fn tables_interpolate_and_hold_the_ends() {
        let design = design();
        let q = [0.1, 0.2, 1.5, 2.0, 1.0, 0.3];
        assert_eq!(Correction::none().actual(&design, &q, None), q);
        assert_eq!(
            Correction::none()
                .servo_for(&design, &q, None, None)
                .unwrap(),
            q
        );
        let table = Table::new(vec![-1.0, 0.0, 2.0], &[1.0, 0.0, -1.0]).unwrap();
        assert!((table.at(-0.5) - 0.5f64.to_radians()).abs() < 1e-15);
        assert!((table.at(1.0) + 0.5f64.to_radians()).abs() < 1e-15);
        assert!((table.at(-5.0) - 1f64.to_radians()).abs() < 1e-15);
        assert!((table.at(5.0) + 1f64.to_radians()).abs() < 1e-15);
        assert!(Table::new(vec![0.0, 0.0], &[1.0, 2.0]).is_err());
        assert!(Table::new(vec![0.0, 1.0], &[1.0]).is_err());
        assert!(Table::new(vec![0.0, 1.0], &[1.0, 20.0]).is_err());
    }

    const HEAD: &str = "[source]\nrecords = []\ndate = \"2026-12-04\"\nfit = \"\"\n";

    /// 주기와 옆 무게: 읽은 각의 사인·코사인과, 관절 축이 아닌 두 축으로 버티는 모멘트에서 손으로 셈한 값이 더해진다.
    /// J2의 두 축은 x와 z, J5는 x와 y다. 원점 비낌은 기울기 없이 혼자 적을 수 있다.
    #[test]
    fn waves_and_side_loads_add_to_the_read_angle() {
        let masses = fs::read_to_string(repo("data/masses.json")).unwrap();
        let text = format!(
            "{HEAD}[axes.j3]\nshift_mm = [0.1, 0, -0.5]\n\
             [joints.j2]\nwave_deg = [0.6, -0.3, 0.1, 0.2]\nside_deg_per_nm = [0.5, -0.4]\n\
             [joints.j5]\nside_deg_per_nm = [1.0, 2.0]\n"
        );
        let correction = Correction::parse(&text, &masses).unwrap();
        assert!(correction.active());
        let design = design();
        let q = [0.4, 0.7, 1.1, 2.6, 0.9, 0.3];
        let m = correction
            .masses()
            .unwrap()
            .holding_moments(&design, &q, None);
        let wave =
            0.6 * 0.7f64.sin() - 0.3 * 0.7f64.cos() + 0.1 * 1.4f64.sin() + 0.2 * 1.4f64.cos();
        let mut want = [0.0; 6];
        want[1] = wave + 0.5 * m[1][0] - 0.4 * m[1][2];
        want[4] = m[4][0] + 2.0 * m[4][1];
        assert!(m[1][0].abs() > 0.01 && m[4][0].abs() > 0.01, "{m:?}");
        let added = correction.delta(&design, &q, None).map(f64::to_degrees);
        for k in 0..6 {
            assert!((added[k] - want[k]).abs() < 1e-12, "{added:?} {want:?}");
        }
        let servo = correction.servo_for(&design, &q, None, None).unwrap();
        let back = correction.actual(&design, &servo, None);
        assert!(back.iter().zip(&q).all(|(a, b)| (a - b).abs() < 1e-9));
        let shift = correction.shifts()[2];
        assert!((shift[0] - 1e-4).abs() < 1e-15 && (shift[2] + 5e-4).abs() < 1e-15);
        assert_eq!(correction.tilts(), [[0.0; 3]; 6]);
    }

    /// 보정 결과 파일의 검사: 모르는 관절, 짝이 없는 마디, 짝이 없거나 너무 큰 주기, 너무 큰 옆 무게, 무게 모형의 빠진
    /// 링크.
    #[test]
    fn bad_files_are_refused() {
        let masses = fs::read_to_string(repo("data/masses.json")).unwrap();
        let head = HEAD;
        let message = Correction::parse(
            &format!("{head}[joints.j7]\noffset_deg = 1\n[joints.j2]\ntorque_nm = [0, 1]\n"),
            &masses,
        )
        .unwrap_err();
        assert!(
            message.contains("j7: 모르는 관절") && message.contains("같이 적는다"),
            "{message}"
        );
        for (line, want) in [
            ("wave_deg = [0.1, 0.2, 0.3]", "wave_deg"),
            ("wave_deg = [0.1, 9.0]", "wave_deg"),
            ("side_deg_per_nm = [0.1, 90.0]", "side_deg_per_nm"),
        ] {
            let message =
                Correction::parse(&format!("{head}[joints.j2]\n{line}\n"), &masses).unwrap_err();
            assert!(message.contains(want), "{line}: {message}");
        }
        let message = Correction::parse(
            head,
            "{\"note\": \"\", \"gravity_m_s2\": 9.81, \"links\": []}",
        )
        .unwrap_err();
        assert!(message.contains("링크 1의 질량이 없다"), "{message}");
        let plain = Correction::parse(head, &masses).unwrap();
        assert!(!plain.active());
        // J4 축 기울기는 x, z 성분이다 (J4 축은 y)
        let tilted = Correction::parse(
            &format!("{head}[axes.j4]\ntilt_deg = [-0.1, 0.3]\n"),
            &masses,
        )
        .unwrap();
        let t = tilted.tilts()[3];
        assert!((t[0] + 0.1f64.to_radians()).abs() < 1e-15 && t[1] == 0.0);
        assert!((t[2] - 0.3f64.to_radians()).abs() < 1e-15);
    }
}
