//! 부딪힘 검사 (docs/decisions/0041-collision-checking.md): 볼록 조각과 parry3d.
//!
//! 형상은 설계가 만든 자료다 (`data/collision/`, `uv run python -m horibot_design.collision build`): 부품마다 볼록
//! 조각의 꼭짓점(부품이 그려진 틀의 좌표, mm)과, 틀마다 붙은 링크와 링크 좌표계에서 본 자리. 자세(관절 각)를 받으면
//! 링크 좌표계의 자리를 정기구학으로 구해 두 질문에 답한다 (0041의 결정 2):
//! - [`Model::first_within`]: 여유 안에 드는 짝이 있나. 하나라도 찾으면 거기서 멈춘다.
//! - [`Model::nearest`]: 창 안에서 가장 가까운 거리. 창 밖은 창으로 본다.
//!
//! 관절 이동(관절 공간의 곧은 길)은 [`Model::check_move`]가 길 위의 자세를 거리를 보며 건너뛰어 검사한다.
//!
//! 보는 것 (0041의 결정 3, 4):
//! - 두 칸 이상 떨어진 링크의 부품끼리. 링크 0은 베이스다 (베이스 몸통, 파이와 덮개, 어댑터, 책상 클램프). 이웃한
//!   링크 사이는 그 관절 각 하나에만 달려서 관절 범위로 지킨다 (설계 시험이 범위 안에서 떨어져 있는지 본다).
//! - 링크 2 이상의 부품과 안전 평면 (로봇 설정의 책상, 벽). 링크 1은 J1 둘레로만 돌아서 평면까지의 거리가 J1 각
//!   하나에만 달린다. 설계 시험이 본다.
//! - 받침에 앉는 짝(로봇 설정의 rest_contact. 받침은 선반 같은 부품이거나 책상 같은 안전 평면이다)은 두 링크 사이
//!   관절이 쉬는 자세와 쉬는 자세 위를 잇는 곧은 길 위에 있을 때만 보지 않는다 (앉고 떠나는 길, 0037). 그 밖에서는
//!   다른 짝처럼 본다.
//!
//! 도구: 로봇 설정에 그리퍼가 있으면 그리퍼 부품을 넣는다. 손가락처럼 열림 폭을 따라 움직이는 부품은 읽을 때
//! 고른다 ([`Fingers`]): 실행 명령은 닫은 자리부터 다 연 자리까지 쓸고 간 모양(두 자리 꼭짓점의 볼록 껍질)으로 둔다.
//! 열림 폭과 상관없이 안전하다. 그리퍼 둘레에서 헛경보가 걸리면 지금 열림 폭의 자리로 둔다.
//!
//! 단위: 이 모듈 안은 mm와 f32다. 측정(0041)과 같은 조건이고, parry3d를 f32로 쓴다. 관절 각은 rad, f64로 받는다.
//!
//! 컨트롤러와 로봇 모듈이 같이 쓰려고 컨트롤러에서 떼어 낸 크레이트다 (docs/decisions/0046-software-foundation.md의
//! 7): 로봇 모듈의 장면이 같은 형상, 같은 질문으로 바깥 물체를 본다. 로봇 설정을 읽는 일은 컨트롤러에 남고, 여기는
//! 읽은 값을 받는다.

use std::cell::OnceCell;
use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::Path;
use std::sync::Arc;

use horibot_kinematics::{self as kinematics, Kinematics};
use parry3d::bounding_volume::Aabb;
use parry3d::math::{Mat3, Pose, Rotation, Vector};
use parry3d::query::{self, ClosestPoints};
use parry3d::shape::ConvexPolyhedron;
use serde::Deserialize;

mod robot_file;
mod scene;

/// 셈 세기 (기능 `counters`, build/optimization-2026-12-07/plan.md의 C0): 이 스레드가 부른 GJK 수, 자리를 셈한 부품
/// 수, 견준 상자 짝 수. 벤치가 자세마다 읽고 0으로 돌린다. 기능을 켜지 않으면 셈에 끼지 않는다.
#[cfg(feature = "counters")]
pub mod counters {
    use std::cell::Cell;

    thread_local! {
        static GJK: Cell<u64> = const { Cell::new(0) };
        static PLACED: Cell<u64> = const { Cell::new(0) };
        static BOXES: Cell<u64> = const { Cell::new(0) };
    }

    pub(crate) fn gjk() {
        GJK.with(|c| c.set(c.get() + 1));
    }

    pub(crate) fn placed(n: usize) {
        PLACED.with(|c| c.set(c.get() + n as u64));
    }

    pub(crate) fn boxes() {
        BOXES.with(|c| c.set(c.get() + 1));
    }

    /// (GJK, 부품 자리, 상자 짝)을 읽고 0으로 돌린다.
    pub fn take() -> [u64; 3] {
        [
            GJK.with(Cell::take),
            PLACED.with(Cell::take),
            BOXES.with(Cell::take),
        ]
    }
}

/// 세는 값 하나를 더한다 (기능 `counters`가 꺼지면 아무것도 하지 않는다).
macro_rules! count {
    ($what:ident $(, $n:expr)?) => {
        #[cfg(feature = "counters")]
        crate::counters::$what($($n)?);
    };
}
pub(crate) use count;

pub use robot_file::{
    CorrectionFile, MotionFile, PlaneFile, RestContactFile, RobotFile, TableFile,
};
pub use scene::{
    ArmSide, Attached, Clearance, Object, OtherSide, PathReport, Rules, Scene, SceneCheck,
};

/// 부딪힘 검사의 기준 (docs/decisions/0041-collision-checking.md). 컨트롤러가 로봇 설정과 설치 설정에서 읽는다.
#[derive(Debug, Clone, PartialEq)]
pub struct CollisionSettings {
    /// 여유 [mm]: 검사하는 짝이나 안전 평면이 이보다 가까운 자세는 막는다
    pub margin_mm: f64,
    /// 안전 평면 (베이스 좌표계). 설치 설정에 있다. 달기 전에는 없다
    pub planes: Vec<SafetyPlane>,
    /// 쉬는 자세에서 받침에 앉는 닿음 (0037)
    pub rest_contact: Option<RestContact>,
}

/// 안전 평면: 팔과 도구는 `normal · x ≥ offset_mm` 쪽에 있어야 한다 (0023).
#[derive(Debug, Clone, PartialEq)]
pub struct SafetyPlane {
    pub name: String,
    /// 팔이 있는 쪽을 보는 단위 벡터 (베이스 좌표계)
    pub normal: [f64; 3],
    /// [mm]
    pub offset_mm: f64,
}

/// 쉬는 자세의 닿음: 앉는 묶음(`groups`, 형상 자료의 group)과 받침(`on`)의 짝은, 두 링크 사이의 관절이 쉬는 자세(이름
/// 붙은 자세 rest)와 `to`(쉬는 자세 위)를 잇는 곧은 길에서 `within` 안일 때만 보지 않는다. 앉고 떠나는 길에서만 닿음을
/// 허락한다: 쉬는 자세 둘레 몇 도를 통째로 봐주면, 쉬는 자세에서 곧게 다른 데로 가며 받침을 긁는 길도 지나간다 (0041).
/// 받침이 안전 평면이면 베이스(링크 0)의 것으로 본다: J1부터 그 부품까지의 관절이 모두 길 위에 있어야 하므로, 정한
/// 자리가 아닌 데서 책상으로 내려가는 길은 막힌다.
#[derive(Debug, Clone, PartialEq)]
pub struct RestContact {
    /// 앉는 묶음 (형상 자료의 group): 선반이면 아래팔, 책상이면 손목
    pub groups: Vec<String>,
    /// 받침: 형상 자료의 묶음(선반)이나 안전 평면의 이름(책상)
    pub on: String,
    /// 쉬는 자세 위의 이름 붙은 자세
    pub to: String,
    /// [rad]
    pub within: f64,
}

/// 링크 수 (0은 베이스, 1 ~ 6은 관절 1 ~ 6이 움직이는 링크)
pub const LINKS: usize = 7;
/// 이동 검사가 거리를 보는 창 [mm]. 창 안에 아무것도 없으면 창에서 여유를 뺀 만큼 건너뛴다. 0041에서 잰 "30 mm 안
/// 거리"의 창이다 (파이에서 한 자세 중간 0.75 ms, 최대 7 ms, 2026-11-27)
pub const WINDOW_MM: f32 = 30.0;
/// 이동 검사의 가장 작은 걸음 [mm]: 거리가 여유에 가까워도 이만큼은 건너뛴다. 그래서 자세 사이에서는 여유보다 이만큼
/// 더 가까워질 수 있다 (검사한 자세는 여유를 지킨다)
pub const MIN_STEP_MM: f32 = 0.5;
/// 이동 하나에서 검사할 자세 수의 상한 (막히지 않았는데 넘으면 알린다)
const MAX_SAMPLES: usize = 20_000;
/// 앞 자세에서 가장 가까웠던 짝으로 처음 창을 좁힐 때 그 짝의 지금 거리에 더하는 띠 [mm]. 창은 답이 될 수 없는 짝만
/// 빼므로 답은 창 없이 본 것과 같다: 같은 거리의 앞 차례 짝이 셈 끝자리 차이로 빠지지 않게 조금 넓힌다
/// (build/optimization-2026-12-07/plan.md의 2.2)
pub(crate) const HINT_BAND_MM: f32 = 1e-3;

/// 형상 자료 폴더의 지문 (API 인사의 답의 `collision_hash`, 0046의 5): 폴더 아래 모든 파일을 상대 자리(`/`로
/// 잇는다) 차례로 늘어놓고, 자리와 내용(줄바꿈은 LF로 맞춘다)을 잇달아 넣은 SHA-256의 앞 8자리. 같은 자료면 어느
/// PC에서 읽어도 같다.
pub fn fingerprint(dir: &Path) -> Result<String, String> {
    use sha2::{Digest, Sha256};

    fn walk(
        dir: &Path,
        prefix: &str,
        out: &mut Vec<(String, std::path::PathBuf)>,
    ) -> Result<(), String> {
        let entries =
            fs::read_dir(dir).map_err(|e| format!("{}을 읽지 못했다: {e}", dir.display()))?;
        for entry in entries {
            let entry = entry.map_err(|e| format!("{}을 읽지 못했다: {e}", dir.display()))?;
            let path = entry.path();
            let name = entry.file_name().to_string_lossy().into_owned();
            let relative = if prefix.is_empty() {
                name
            } else {
                format!("{prefix}/{name}")
            };
            if path.is_dir() {
                walk(&path, &relative, out)?;
            } else {
                out.push((relative, path));
            }
        }
        Ok(())
    }

    let mut files = Vec::new();
    walk(dir, "", &mut files)?;
    if files.is_empty() {
        return Err(format!("{}에 형상 자료가 없다", dir.display()));
    }
    files.sort();
    let mut hasher = Sha256::new();
    for (relative, path) in &files {
        let bytes = fs::read(path).map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        hasher.update(relative.as_bytes());
        hasher.update([0u8]);
        // 윈도우에서 받은 레포는 줄바꿈이 CRLF일 수 있다: LF로 맞춘다 (설치 설정의 지문과 같다)
        let mut previous_cr = false;
        let mut text = Vec::with_capacity(bytes.len());
        for byte in bytes {
            if previous_cr && byte != b'\n' {
                text.push(b'\r');
            }
            previous_cr = byte == b'\r';
            if !previous_cr {
                text.push(byte);
            }
        }
        if previous_cr {
            text.push(b'\r');
        }
        hasher.update(&text);
        hasher.update([0u8]);
    }
    Ok(hasher
        .finalize()
        .iter()
        .take(4)
        .map(|b| format!("{b:02x}"))
        .collect())
}

/// 부딪힘 검사의 형상과 기준. 복제는 싸다 (조각은 나눠 쓴다): 조그 지킴이와 이동 계획이 하나씩 쥔다.
#[derive(Clone)]
pub struct Model {
    parts: Vec<Part>,
    /// 링크마다 부품 번호
    by_link: Vec<Vec<usize>>,
    /// 관절마다 부모 링크 좌표계에서 본 원점 [mm], 축 기울기(보정 결과, 0049의 1), 축
    origins: [Vector; 6],
    tilts: [Rotation; 6],
    axes: [Vector; 6],
    planes: Vec<Plane>,
    rest: Option<Rest>,
    /// 관절 k가 돌 때 링크 k 이후의 점이 그 관절 원점에서 떨어진 거리의 상한 [mm]: 관절 각이 1 rad 바뀔 때 움직이는
    /// 거리의 상한이다 (이동 검사의 걸음)
    reach: [f32; 6],
    margin: f32,
    /// 열림 폭을 따라 움직이는 부품 (손가락): 다른 폭으로 다시 만들 때 쓴다 ([`Model::with_fingers`])
    slides: Vec<Slide>,
}

/// 손가락처럼 열림 폭을 따라 움직이는 부품 하나 (그리퍼의 열림 방향).
#[derive(Clone)]
struct Slide {
    /// 부품 번호
    part: usize,
    /// 틀 좌표의 조각 꼭짓점 (폭 0의 자리)
    pieces: PiecePoints,
    /// 링크 좌표계에서 본 부품 틀의 회전(행이 먼저)과 폭 0의 옮김 [mm]
    rotation: [[f64; 3]; 3],
    translation_mm: [f64; 3],
    /// 열림 폭 1 mm에 틀 좌표로 옮겨 가는 양
    per_mm: [f64; 3],
    /// 다 벌린 열림 폭 [mm]
    max: f64,
}

#[derive(Clone)]
struct Part {
    name: String,
    group: String,
    /// 설계의 틀 이름 ("j3", "j3_out" …)
    frame: String,
    link: usize,
    /// 링크 좌표계에서 본 부품 틀의 자리
    offset: Pose,
    /// 부품 틀 좌표의 볼록 조각과 부품 전체의 상자
    pieces: Arc<Vec<Piece>>,
    local_box: Aabb,
    /// 부품 틀 좌표의 꼭짓점 (안전 평면까지 거리)
    points: Arc<Vec<Vector>>,
}

/// 볼록 조각 하나와 그 상자 (부품 틀 좌표).
struct Piece {
    shape: ConvexPolyhedron,
    local_box: Aabb,
}

/// 조각마다 꼭짓점 (부품 틀 좌표, mm): 자료의 조각 파일 하나
pub type PiecePoints = Arc<Vec<Vec<Vector>>>;

/// 만든 부품 형상: 조각, 부품의 상자, 조각 껍질의 꼭짓점 (모두 부품 틀 좌표)
#[derive(Clone)]
struct Built {
    pieces: Arc<Vec<Piece>>,
    local_box: Aabb,
    points: Arc<Vec<Vector>>,
}

#[derive(Clone)]
struct Plane {
    name: String,
    normal: Vector,
    offset: f32,
}

/// 앉고 떠나는 길: 쉬는 자세(`from`)와 쉬는 자세 위(`to`)를 잇는 관절 공간의 곧은 길.
#[derive(Clone)]
struct Rest {
    from: [f64; 6],
    to: [f64; 6],
    within: f64,
    /// 앉는 묶음
    groups: Vec<String>,
    on: Support,
}

/// 쉬는 자세의 받침.
#[derive(Clone)]
enum Support {
    /// 형상 자료의 묶음
    Group(String),
    /// 안전 평면 (번호). `first`는 앉고 떠나는 길을 볼 첫 관절이다: 평면이 J1 축에 수직이면 J1이 돌아도 높이가
    /// 그대로라 J2부터 본다 (힘이 풀린 채 옆으로 밀린 팔도 거기서 떠난다)
    Plane { plane: usize, first: usize },
}

/// J1 축과 안전 평면의 법선이 이 각 안이면 수직으로 본다 [°]: 잰 J1 축의 기움(1°쯤)을 받는다
const UPRIGHT_DEG: f64 = 3.0;

impl Rest {
    /// 관절 lo+1 ~ hi(링크 lo와 hi 사이)만 볼 때 자세가 길에서 within 안인가 (관절마다 가장 큰 차이).
    fn on_path(&self, q: &[f64; 6], lo: usize, hi: usize) -> bool {
        let d = |k: usize| self.to[k] - self.from[k];
        let r = |k: usize| kinematics::wrap(q[k] - self.from[k]);
        let length = (lo..hi).map(|k| d(k) * d(k)).sum::<f64>();
        let t = if length > 0.0 {
            ((lo..hi).map(|k| r(k) * d(k)).sum::<f64>() / length).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (lo..hi).all(|k| (r(k) - t * d(k)).abs() <= self.within)
    }
}

/// 가까운 것.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Contact {
    /// 부품 둘 (번호)
    Parts(usize, usize),
    /// 부품과 안전 평면 (부품 번호, 평면 번호)
    Plane(usize, usize),
}

/// 검사의 답: 가장 가까운 거리와 그 짝.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nearest {
    /// [mm]. 겹치면 0, 창 안에 아무것도 없으면 창
    pub distance: f32,
    pub contact: Option<Contact>,
}

/// 이동 검사의 결과.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveReport {
    /// 검사한 자세 수
    pub samples: usize,
    /// 길 위에서 가장 가까웠던 것
    pub nearest: Nearest,
}

/// 이동 검사에서 막힌 자리.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blocked {
    /// 길의 몫 (0은 시작, 1은 끝)
    pub fraction: f64,
    /// 그 자세의 관절 각 [rad]
    pub q: [f64; 6],
    pub nearest: Nearest,
}

/// 설계가 만든 부품 하나 (모델을 만드는 재료).
pub struct PartSpec {
    pub name: String,
    pub group: String,
    /// 설계의 틀 이름 ("j3", "j3_out" …)
    pub frame: String,
    pub link: usize,
    /// 링크 좌표계에서 본 부품 틀: 회전(행이 먼저)과 옮김 [mm]
    pub rotation: [[f64; 3]; 3],
    pub translation_mm: [f64; 3],
    /// 조각마다 꼭짓점 (부품 틀 좌표, mm)
    pub pieces: PiecePoints,
    /// 다 연 자리까지 옮겨 가는 양 [mm] (그리퍼 손가락)
    pub sweep: Option<Vector>,
}

/// 그리퍼 손가락처럼 열림 폭을 따라 움직이는 부품을 어디에 둘지.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fingers {
    /// 닫은 자리부터 다 연 자리까지 쓸고 간 모양. 열림 폭을 몰라도, 움직이는 중에도 안전하다 (실행 명령)
    Swept,
    /// 이 열림 폭 [mm]의 자리 (설계 형상과 견주는 예제는 닫은 자리 0에 둔다)
    At(f64),
    /// 두 열림 폭 [mm] 사이를 쓸고 간 모양 (로봇 모듈이 장면의 물체와 견줄 때: 그 길 동안 손가락이 갈 수 있는 폭)
    Between(f64, f64),
}

impl Fingers {
    /// 폭의 범위 [mm] (다 벌린 폭 `max` 안으로).
    fn range(self, max: f64) -> (f64, f64) {
        let clamp = |w: f64| w.clamp(0.0, max);
        match self {
            Fingers::Swept => (0.0, max),
            Fingers::At(width) => (clamp(width), clamp(width)),
            Fingers::Between(a, b) => (clamp(a.min(b)), clamp(a.max(b))),
        }
    }
}

/// 형상 자료를 읽을 때 쓰는 로봇의 값 (컨트롤러가 로봇 설정과 설치 설정에서 읽어 준다).
pub struct Robot<'a> {
    pub kinematics: &'a Kinematics,
    pub collision: &'a CollisionSettings,
    /// 이름 붙은 자세 [rad]: rest_contact가 쉬는 자세(rest)와 그 위를 부른다
    pub poses: &'a BTreeMap<String, [f64; 6]>,
    /// 달린 그리퍼의 다 벌린 열림 폭 [mm]. 그리퍼가 없으면 None이고 그리퍼 부품을 넣지 않는다
    pub gripper_max_width: Option<f64>,
}

impl Model {
    /// 로봇 설정 옆의 `collision/`을 읽는다. 그리퍼는 달렸을 때만 넣고, 손가락은 `fingers`대로 둔다.
    pub fn load(dir: &Path, robot: &Robot<'_>, fingers: Fingers) -> Result<Self, String> {
        let collision = robot.collision;
        let manifest_path = dir.join("parts.json");
        let text = fs::read_to_string(&manifest_path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", manifest_path.display()))?;
        let manifest: ManifestFile =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", manifest_path.display()))?;
        let pose = |name: &str| robot.poses.get(name);
        let rest = match &collision.rest_contact {
            None => None,
            Some(contact) => Some((
                pose("rest").ok_or("쉬는 자세(rest)가 없다")?,
                pose(&contact.to).ok_or_else(|| format!("자세 {}가 없다", contact.to))?,
            )),
        };
        let max_width = robot.gripper_max_width;
        let mut cache: HashMap<String, PiecePoints> = HashMap::new();
        let mut specs = Vec::new();
        let mut slides = Vec::new();
        for part in &manifest.parts {
            // 도구는 달린 것만 넣는다 (지금 도구는 그리퍼 하나다)
            let opening = match part.tool.as_str() {
                "" => None,
                "gripper" => match max_width {
                    None => continue,
                    Some(width) => Some(width),
                },
                other => return Err(format!("{}: 모르는 도구다: {other}", part.name)),
            };
            let frame = manifest
                .frames
                .get(&part.frame)
                .ok_or_else(|| format!("{}: 틀 {}이 없다", part.name, part.frame))?;
            let pieces = match cache.get(&part.key) {
                Some(pieces) => pieces.clone(),
                None => {
                    let pieces = Arc::new(read_pieces(dir, &part.key)?);
                    cache.insert(part.key.clone(), pieces.clone());
                    pieces
                }
            };
            let t = &frame.t_link_frame;
            let rotation = [
                [t[0][0], t[0][1], t[0][2]],
                [t[1][0], t[1][1], t[1][2]],
                [t[2][0], t[2][1], t[2][2]],
            ];
            let mut translation_mm = [t[0][3], t[1][3], t[2][3]];
            let mut sweep = None;
            if let (Some(v), Some(max)) = (part.slide, opening) {
                slides.push(Slide {
                    part: specs.len(),
                    pieces: pieces.clone(),
                    rotation,
                    translation_mm,
                    per_mm: v,
                    max,
                });
                (translation_mm, sweep) = slid(&rotation, translation_mm, v, fingers.range(max));
            }
            specs.push(PartSpec {
                name: part.name.clone(),
                group: part.group.clone(),
                frame: part.frame.clone(),
                link: frame.link,
                rotation,
                translation_mm,
                pieces,
                sweep,
            });
        }
        let mut model = Self::new(robot.kinematics, specs, collision, rest)?;
        model.slides = slides;
        Ok(model)
    }

    /// 손가락(열림 폭을 따라 움직이는 부품)만 `fingers`의 자리로 다시 만든 모형. 형상 자료에서 읽은 모형만 손가락을
    /// 안다 ([`Model::load`]). 로봇 모듈은 로봇 자신·책상·벽을 컨트롤러와 같은 쓸고 간 손가락으로 보고, 장면의
    /// 물체는 그 길의 폭으로 본다.
    pub fn with_fingers(&self, fingers: Fingers) -> Result<Model, String> {
        let mut model = self.clone();
        for slide in &self.slides {
            let (translation_mm, sweep) = slid(
                &slide.rotation,
                slide.translation_mm,
                slide.per_mm,
                fingers.range(slide.max),
            );
            let old = &self.parts[slide.part];
            let spec = PartSpec {
                name: old.name.clone(),
                group: old.group.clone(),
                frame: old.frame.clone(),
                link: old.link,
                rotation: slide.rotation,
                translation_mm,
                pieces: slide.pieces.clone(),
                sweep,
            };
            let built = build_shape(&spec)?;
            let part = &mut model.parts[slide.part];
            part.offset = pose_of(&spec.rotation, spec.translation_mm);
            part.pieces = built.pieces;
            part.local_box = built.local_box;
            part.points = built.points;
        }
        Ok(model)
    }

    /// 부품이 손가락이다 (닿아도 되는 짝 `손가락`).
    pub fn is_finger(&self, part: usize) -> bool {
        self.slides.iter().any(|s| s.part == part)
    }

    /// 자세에서 링크(0 ~ 6)의 자리: 베이스 좌표계에서 본 회전(행이 먼저)과 원점 [mm]. 부딪힘 검사와 같은 셈이다
    /// (붙인 물체를 링크 6에 둔다).
    pub fn link_pose(&self, q: &[f64; 6], link: usize) -> ([[f64; 3]; 3], [f64; 3]) {
        let pose = links_mm(q, &self.origins, &self.tilts, &self.axes)[link];
        let m = Mat3::from_quat(pose.rotation);
        (
            std::array::from_fn(|i| std::array::from_fn(|j| f64::from(m.col(j)[i]))),
            std::array::from_fn(|i| f64::from(pose.translation[i])),
        )
    }

    /// 부품과 기준으로 만든다. `rest`는 앉고 떠나는 길(쉬는 자세, 쉬는 자세 위)이고, 로봇 설정에 rest_contact가
    /// 있을 때 쓴다.
    pub fn new(
        kinematics: &Kinematics,
        specs: Vec<PartSpec>,
        settings: &CollisionSettings,
        rest: Option<(&[f64; 6], &[f64; 6])>,
    ) -> Result<Self, String> {
        let mut parts = Vec::with_capacity(specs.len());
        let mut by_link = vec![Vec::new(); LINKS];
        // 같은 조각을 쓰는 부품(관절마다 같은 서보, 나사)은 형상을 한 번만 만든다. 열쇠는 조각 목록의 자리이고,
        // 값에 그 목록을 같이 쥐어 자리가 다른 목록에 다시 쓰이지 않게 한다
        let mut shapes: HashMap<usize, (PiecePoints, Built)> = HashMap::new();
        for spec in specs {
            if spec.link >= LINKS {
                return Err(format!("{}: 링크 {}는 없다", spec.name, spec.link));
            }
            let shared = spec
                .sweep
                .is_none()
                .then_some(Arc::as_ptr(&spec.pieces) as usize);
            let built = match shared.and_then(|key| shapes.get(&key)) {
                Some((_, built)) => built.clone(),
                None => {
                    let built = build_shape(&spec)?;
                    if let Some(key) = shared {
                        shapes.insert(key, (spec.pieces.clone(), built.clone()));
                    }
                    built
                }
            };
            by_link[spec.link].push(parts.len());
            parts.push(Part {
                offset: pose_of(&spec.rotation, spec.translation_mm),
                name: spec.name,
                group: spec.group,
                frame: spec.frame,
                link: spec.link,
                pieces: built.pieces,
                local_box: built.local_box,
                points: built.points,
            });
        }
        let origins = kinematics.origins().map(|o| {
            Vector::new(
                (o[0] * 1e3) as f32,
                (o[1] * 1e3) as f32,
                (o[2] * 1e3) as f32,
            )
        });
        let axes = kinematics
            .axes()
            .map(|a| Vector::new(a[0] as f32, a[1] as f32, a[2] as f32));
        let tilts = kinematics
            .tilt_rotations()
            .map(|m| pose_of(&m, [0.0; 3]).rotation);
        // 링크마다 원점에서 가장 먼 점 [mm]
        let mut radius = [0.0f32; LINKS];
        for part in &parts {
            let far = part
                .points
                .iter()
                .map(|p| (part.offset * *p).length())
                .fold(0.0f32, f32::max);
            radius[part.link] = radius[part.link].max(far);
        }
        let mut reach = [0.0f32; 6];
        for (k, slot) in reach.iter_mut().enumerate() {
            // 관절 k+1의 원점(링크 k+1의 원점)에서 링크 l의 점까지: 사이 관절 원점의 길이 합 + 링크 l의 반지름
            let mut chain = 0.0f32;
            let mut best = 0.0f32;
            for l in (k + 1)..LINKS {
                if l > k + 1 {
                    chain += origins[l - 1].length();
                }
                best = best.max(chain + radius[l]);
            }
            *slot = best;
        }
        let planes = settings
            .planes
            .iter()
            .map(|p| Plane {
                name: p.name.clone(),
                normal: Vector::new(p.normal[0] as f32, p.normal[1] as f32, p.normal[2] as f32),
                offset: p.offset_mm as f32,
            })
            .collect();
        let rest = match (&settings.rest_contact, rest) {
            (Some(contact), Some((from, to))) => {
                let known = |group: &String| parts.iter().any(|part| &part.group == group);
                if let Some(group) = contact.groups.iter().find(|group| !known(group)) {
                    return Err(format!(
                        "collision.rest_contact: 형상 자료에 묶음 {group}이 없다"
                    ));
                }
                let plane = settings.planes.iter().position(|p| p.name == contact.on);
                let on = match plane {
                    Some(plane) => {
                        let normal = settings.planes[plane].normal;
                        let axis = kinematics.axes()[0];
                        let along: f64 = (0..3).map(|k| normal[k] * axis[k]).sum();
                        let length = normal.iter().map(|v| v * v).sum::<f64>().sqrt();
                        let upright = along.abs() >= length * UPRIGHT_DEG.to_radians().cos();
                        Support::Plane {
                            plane,
                            first: usize::from(upright),
                        }
                    }
                    None if known(&contact.on) => Support::Group(contact.on.clone()),
                    None => {
                        return Err(format!(
                            "collision.rest_contact: 받침 {}은 안전 평면도 형상 자료의 묶음도 아니다",
                            contact.on
                        ));
                    }
                };
                Some(Rest {
                    from: *from,
                    to: *to,
                    within: contact.within,
                    groups: contact.groups.clone(),
                    on,
                })
            }
            (Some(_), None) => {
                return Err("collision.rest_contact: 쉬는 자세(rest)가 없다".to_owned());
            }
            (None, _) => None,
        };
        Ok(Self {
            parts,
            by_link,
            origins,
            tilts,
            axes,
            planes,
            rest,
            reach,
            margin: settings.margin_mm as f32,
            slides: Vec::new(),
        })
    }

    /// 여유 [mm].
    /// 팔 자기 부품끼리의 짝인가 (둘 다 움직이는 링크에 붙었다). 안전 평면과 베이스(링크 0)의 부품과의 짝은 밖의
    /// 것이다.
    pub fn is_self(&self, contact: &Contact) -> bool {
        match contact {
            Contact::Parts(a, b) => self.parts[*a].link > 0 && self.parts[*b].link > 0,
            Contact::Plane(..) => false,
        }
    }

    pub fn margin(&self) -> f32 {
        self.margin
    }

    /// 로봇 자신·책상·벽 짝의 여유만 바꾼 모형. 길 찾기는 컨트롤러의 여유에 계획 여유를 더한 모형으로 찾는다: 실행에서
    /// 팔이 계획한 길에서 조금 벗어나도 컨트롤러의 여유 안으로 들지 않게 한다 (docs/decisions/0046의 5).
    pub fn with_margin(&self, margin_mm: f32) -> Model {
        Model {
            margin: margin_mm,
            ..self.clone()
        }
    }

    /// 부품 수.
    pub fn len(&self) -> usize {
        self.parts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// 부품 이름.
    pub fn part_name(&self, index: usize) -> &str {
        &self.parts[index].name
    }

    /// 짝의 이름 둘: 움직이는 팔의 부품이 앞이다. 안전 평면은 그 이름("책상")이다 (조그 칸의 가까운 짝, 0048의 4).
    pub fn pair_names(&self, contact: &Contact) -> (String, String) {
        match *contact {
            Contact::Parts(a, b) => {
                // 베이스 쪽(링크 0)은 움직이지 않는다
                let (moving, other) = if self.parts[a].link == 0 {
                    (b, a)
                } else {
                    (a, b)
                };
                (
                    self.parts[moving].name.clone(),
                    self.parts[other].name.clone(),
                )
            }
            Contact::Plane(a, p) => (self.parts[a].name.clone(), self.planes[p].name.clone()),
        }
    }

    /// 사람이 볼 짝: "위팔/위팔 ↔ 책상 (2.1 mm)".
    pub fn describe(&self, nearest: &Nearest) -> String {
        let what = match nearest.contact {
            None => return format!("{} mm 안에 없다", nearest.distance),
            Some(Contact::Parts(a, b)) => {
                format!("{} ↔ {}", self.parts[a].name, self.parts[b].name)
            }
            Some(Contact::Plane(a, p)) => {
                format!("{} ↔ 안전 평면 {}", self.parts[a].name, self.planes[p].name)
            }
        };
        if nearest.distance <= 0.0 {
            format!("{what} (겹친다)")
        } else {
            format!("{what} ({:.1} mm)", nearest.distance)
        }
    }

    /// 앉고 떠나는 길의 두 끝 (쉬는 자세, 쉬는 자세 위) [rad]. 로봇 설정에 rest_contact가 없으면 없다.
    pub fn rest_path(&self) -> Option<([f64; 6], [f64; 6])> {
        self.rest.as_ref().map(|rest| (rest.from, rest.to))
    }

    /// 자세가 앉고 떠나는 길 둘레에 있다 (여섯 관절이 모두 그 길에서 rest_contact의 within 안).
    pub fn on_rest_path(&self, q: &[f64; 6]) -> bool {
        self.rest.as_ref().is_some_and(|rest| rest.on_path(q, 0, 6))
    }

    /// 받침에 앉는 짝도 다른 짝처럼 늘 보는 모형. 길 찾기가 앉고 떠나는 길 밖의 길을 찾을 때 쓴다: 그 길 둘레를
    /// 봐주면, 둘레 안에서 옆으로 가며 받침을 누르거나 긁는 길도 지나간다.
    pub fn without_rest_contact(&self) -> Model {
        Model {
            rest: None,
            ..self.clone()
        }
    }

    /// 여유 안에 드는 것이 있으면 그 하나 (찾는 대로 멈춘다).
    pub fn first_within(&self, q: &[f64; 6], margin: f32) -> Option<Nearest> {
        let placed = self.place(q);
        let mut found = None;
        self.visit(&placed, margin, |distance, contact| {
            found = Some(Nearest {
                distance,
                contact: Some(contact),
            });
            Visit::Stop
        });
        found
    }

    /// 창 [mm] 안에서 가장 가까운 것. 창 안에 아무것도 없으면 거리는 창이다.
    pub fn nearest(&self, q: &[f64; 6], window: f32) -> Nearest {
        self.nearest_after(q, window, None)
    }

    /// [`Model::nearest`]와 같은 답을 덜 세어 낸다: `hint`(앞 자세에서 가장 가까웠던 짝)의 지금 거리를 먼저 재서
    /// 처음 창을 거기로 좁힌다. 차례와 견줌은 그대로라 거리의 비트와 짝(같은 거리면 앞 차례의 짝)이 같다. 길 위의
    /// 이웃한 자세는 가장 가까운 짝이 대개 같다. `hint`가 없으면 상자 틈이 가장 작은 짝([`Self::seed`])으로 좁힌다.
    pub fn nearest_after(&self, q: &[f64; 6], window: f32, hint: Option<Contact>) -> Nearest {
        let placed = self.place(q);
        let first = hint
            .or_else(|| self.seed(&placed, window))
            .and_then(|contact| self.contact_distance(&placed, contact, window))
            .map_or(window, |distance| window.min(distance + HINT_BAND_MM));
        let found = self.nearest_in(&placed, first, window);
        if found.contact.is_none() && first < window {
            // 그 짝을 이 자세에서 보지 않게 됐다 (앉고 떠나는 길): 처음 창으로 다시 본다
            return self.nearest_in(&placed, window, window);
        }
        found
    }

    /// 처음 창 `first` 안에서 가장 가까운 것. 없으면 거리는 `window`다.
    fn nearest_in(&self, placed: &Placed, first: f32, window: f32) -> Nearest {
        let mut best = Nearest {
            distance: window,
            contact: None,
        };
        self.visit(placed, first, |distance, contact| {
            if distance < best.distance {
                best = Nearest {
                    distance,
                    contact: Some(contact),
                };
            }
            if distance <= 0.0 {
                Visit::Stop
            } else {
                Visit::Shrink(best.distance)
            }
        });
        best
    }

    /// 앞 자세 없이 묻는 자세의 처음 짝: [`Self::visit`]가 보는 짝 가운데 상자 틈(평면은 상자의 높이)이 가장 작은
    /// 것. 그 짝의 지금 거리는 답의 위 한계라 처음 창을 거기로 좁혀도 답이 같다 ([`Self::nearest_after`]의 `hint`와
    /// 같은 까닭). 창 안에 든 상자가 없으면 없다. 상자만 견주고 GJK는 부르지 않는다. 링크 묶음(링크 짝, 링크와
    /// 평면)을 링크 상자 틈이 작은 차례로 보고, 묶음의 틈이 찾은 것보다 작을 때만 부품을 본다: 창 안에 아무것도
    /// 없는 자세(관절 이동의 많은 자세)에서는 링크 상자만 견주고 끝난다.
    fn seed(&self, placed: &Placed, window: f32) -> Option<Contact> {
        // (링크 상자 틈, 링크 a, 링크 b 또는 평면 번호, 평면인가)
        let mut groups: Vec<(f32, usize, usize, bool)> = Vec::with_capacity(32);
        for la in 0..LINKS {
            for lb in (la + 2)..LINKS {
                let g = gap(&placed.link_boxes[la], &placed.link_boxes[lb]);
                if g < window {
                    groups.push((g, la, lb, false));
                }
            }
        }
        for (k, plane) in self.planes.iter().enumerate() {
            for link in 2..LINKS {
                let g = box_above(&placed.link_boxes[link], plane).max(0.0);
                if g < window {
                    groups.push((g, link, k, true));
                }
            }
        }
        groups.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best = (window, None);
        for &(g, a, b, plane) in &groups {
            if g >= best.0 {
                break;
            }
            if plane {
                for &i in &self.by_link[a] {
                    let g = box_above(&placed.boxes[i], &self.planes[b]).max(0.0);
                    if g < best.0 && !self.allowed_plane(i, b, placed) {
                        best = (g, Some(Contact::Plane(i, b)));
                    }
                }
                continue;
            }
            for &i in &self.by_link[a] {
                if gap(&placed.boxes[i], &placed.link_boxes[b]) >= best.0 {
                    continue;
                }
                for &j in &self.by_link[b] {
                    let g = gap(&placed.boxes[i], &placed.boxes[j]);
                    if g < best.0 && !self.allowed(i, j, placed) {
                        best = (g, Some(Contact::Parts(i, j)));
                    }
                }
            }
        }
        best.1
    }

    /// 짝 하나의 지금 거리 ([`Self::visit`]가 알리는 값과 같다). 창 밖이거나, 앉고 떠나는 길이라 보지 않는 짝이면
    /// 없다.
    fn contact_distance(&self, placed: &Placed, contact: Contact, window: f32) -> Option<f32> {
        match contact {
            Contact::Parts(i, j) => {
                if self.allowed(i, j, placed) {
                    return None;
                }
                self.part_distance(i, j, placed, window)
            }
            Contact::Plane(i, k) => {
                if self.allowed_plane(i, k, placed) {
                    return None;
                }
                let distance = self.plane_distance(i, &self.planes[k], placed);
                (distance < window).then_some(distance.max(0.0))
            }
        }
    }

    /// 창 [mm] 안에 든 것을 모두: (무엇, 거리). 검사하는 짝과 평면만이다 (0041의 숫자를 다시 만드는 예제가 메시
    /// 거리와 견준다).
    pub fn all_within(&self, q: &[f64; 6], window: f32) -> Vec<(Contact, f32)> {
        let placed = self.place(q);
        let mut found = Vec::new();
        self.visit(&placed, window, |distance, contact| {
            found.push((contact, distance));
            Visit::Shrink(window)
        });
        found
    }

    /// 관절 하나(1 ~ 6)를 사이에 둔 이웃 링크의 부품끼리 창 안에서 가장 가까운 것. 실행 중에는 보지 않는 짝이다:
    /// 둘 사이 거리는 그 관절 각 하나에만 달려서, 관절 범위 안에서 떨어져 있는지를 시험이 이것으로 본다 (0041의
    /// 결정 3). 관절 속 부품끼리(같은 묶음에서 그 관절의 서보 좌표에 그린 부품: 서보, 혼, 출력 원판)는 뺀다.
    pub fn neighbours(&self, q: &[f64; 6], joint: usize, window: f32) -> Nearest {
        let placed = self.place(q);
        let inside = [format!("j{joint}"), format!("j{joint}_out")];
        let mut best = Nearest {
            distance: window,
            contact: None,
        };
        for &i in &self.by_link[joint - 1] {
            for &j in &self.by_link[joint] {
                let (a, b) = (&self.parts[i], &self.parts[j]);
                if a.group == b.group && inside.contains(&a.frame) && inside.contains(&b.frame) {
                    continue;
                }
                if gap(&placed.boxes[i], &placed.boxes[j]) >= best.distance {
                    continue;
                }
                let Some(distance) = self.part_distance(i, j, &placed, best.distance) else {
                    continue;
                };
                if distance < best.distance {
                    best = Nearest {
                        distance,
                        contact: Some(Contact::Parts(i, j)),
                    };
                }
            }
        }
        best
    }

    /// 관절 공간의 곧은 길(관절 이동, 컨트롤러의 `plan::move_joints`)을 검사한다. 길 위의 자세를 거리를 보며
    /// 건너뛴다: 거리가 d이면 어느 점도 d - 여유(적어도 [`MIN_STEP_MM`])보다 더 움직이지 않는 만큼 간다. 관절이
    /// 1 rad 돌 때 점이 움직이는 거리의 상한(링크의 길이와 반지름)으로 걸음을 정해서, 두 자세 사이에서 여유보다
    /// [`MIN_STEP_MM`] 넘게 가까워지는 일이 없다.
    pub fn check_move(&self, from: &[f64; 6], to: &[f64; 6]) -> Result<MoveReport, Blocked> {
        self.check_move_after(from, to, None).0
    }

    /// [`Model::check_move`]와 같은 답을 덜 세어 낸다: `hint`는 이어지는 앞 토막의 마지막 자세에서 가장 가까웠던
    /// 짝이다. 이 길의 마지막에 본 자세의 가장 가까운 짝을 같이 돌려준다 (다음 토막의 `hint`).
    pub fn check_move_after(
        &self,
        from: &[f64; 6],
        to: &[f64; 6],
        hint: Option<Contact>,
    ) -> (Result<MoveReport, Blocked>, Option<Contact>) {
        let rate: f32 = (0..6)
            .map(|k| self.reach[k] * (to[k] - from[k]).abs() as f32)
            .sum();
        let mut s = 0.0f64;
        let mut samples = 0;
        let mut closest = Nearest {
            distance: WINDOW_MM,
            contact: None,
        };
        let mut hint = hint;
        loop {
            let q: [f64; 6] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * s);
            let nearest = self.nearest_after(&q, WINDOW_MM, hint);
            hint = nearest.contact;
            samples += 1;
            if nearest.distance < closest.distance {
                closest = nearest;
            }
            if nearest.distance < self.margin {
                let blocked = Blocked {
                    fraction: s,
                    q,
                    nearest,
                };
                return (Err(blocked), hint);
            }
            if s >= 1.0 || rate <= 0.0 {
                break;
            }
            if samples >= MAX_SAMPLES {
                let blocked = Blocked {
                    fraction: s,
                    q,
                    nearest: Nearest {
                        distance: nearest.distance,
                        contact: None,
                    },
                };
                return (Err(blocked), hint);
            }
            let step = (nearest.distance - self.margin).max(MIN_STEP_MM);
            s = (s + f64::from(step / rate)).min(1.0);
        }
        let report = MoveReport {
            samples,
            nearest: closest,
        };
        (Ok(report), hint)
    }

    /// 자세의 부품 자리와 상자.
    fn place(&self, q: &[f64; 6]) -> Placed {
        count!(placed, self.parts.len());
        let frames = links_mm(q, &self.origins, &self.tilts, &self.axes);
        let world: Vec<Pose> = self
            .parts
            .iter()
            .map(|part| frames[part.link] * part.offset)
            .collect();
        let boxes: Vec<Aabb> = self
            .parts
            .iter()
            .zip(&world)
            .map(|(part, pose)| part.local_box.transform_by(pose))
            .collect();
        let link_boxes = self
            .by_link
            .iter()
            .map(|ids| {
                ids.iter()
                    .fold(Aabb::new_invalid(), |acc, &i| merge(&acc, &boxes[i]))
            })
            .collect();
        Placed {
            pieces: std::iter::repeat_with(OnceCell::new)
                .take(world.len())
                .collect(),
            world,
            boxes,
            link_boxes,
            links: frames,
            q: *q,
        }
    }

    /// 받침에 앉는 짝이고, 두 링크 사이 관절이 앉고 떠나는 길 위에 있다.
    fn allowed(&self, a: usize, b: usize, placed: &Placed) -> bool {
        let Some(rest) = &self.rest else {
            return false;
        };
        let Support::Group(on) = &rest.on else {
            return false;
        };
        let (pa, pb) = (&self.parts[a], &self.parts[b]);
        let sits =
            |seat: &Part, support: &Part| support.group == *on && rest.groups.contains(&seat.group);
        let (lo, hi) = (pa.link.min(pb.link), pa.link.max(pb.link));
        (sits(pa, pb) || sits(pb, pa)) && rest.on_path(&placed.q, lo, hi)
    }

    /// 받침이 이 안전 평면이고 부품이 앉는 묶음이며, 베이스에서 그 부품까지 높이를 바꾸는 관절이 앉고 떠나는 길 위에
    /// 있다.
    fn allowed_plane(&self, part: usize, plane: usize, placed: &Placed) -> bool {
        let Some(rest) = &self.rest else {
            return false;
        };
        let Support::Plane { plane: on, first } = rest.on else {
            return false;
        };
        let part = &self.parts[part];
        on == plane
            && rest.groups.contains(&part.group)
            && rest.on_path(&placed.q, first, part.link)
    }

    /// 두 부품 사이의 거리 [mm]가 창보다 작으면 그 거리. 볼록 조각 짝마다 묻는다: 조각의 상자 틈이 지금까지 찾은
    /// 거리보다 먼 짝은 건너뛰고, 볼록 조각끼리만 parry3d에 묻는다. 조각을 묶음(compound)으로 한 번에 물으면 거의
    /// 닿은 자리에서 가장 가까운 조각을 놓쳐 거리를 크게 낸 일이 있었다 (parry3d 0.28, 2026-11-27: 메시 0.44 mm인
    /// 짝을 1.77 mm로 냈다. 같은 조각 짝을 하나씩 물으면 맞았다).
    fn part_distance(&self, i: usize, j: usize, placed: &Placed, window: f32) -> Option<f32> {
        self.part_closest(i, j, placed, window)
            .map(|(distance, _)| distance)
    }

    /// [`Self::part_distance`]와 같고, 가장 가까운 두 점(베이스 좌표계, 부품 i 위와 j 위)을 같이 낸다. 겹쳤으면 거리
    /// 0에 점이 없다.
    fn part_closest(
        &self,
        i: usize,
        j: usize,
        placed: &Placed,
        window: f32,
    ) -> Option<(f32, Option<[Vector; 2]>)> {
        let (pi, pj) = (&self.parts[i], &self.parts[j]);
        let (wi, wj) = (&placed.world[i], &placed.world[j]);
        let boxes_i = placed.piece_boxes(pi, i);
        let boxes_j = placed.piece_boxes(pj, j);
        let mut best = window;
        let mut found = None;
        for (a, box_a) in pi.pieces.iter().zip(boxes_i) {
            if gap(box_a, &placed.boxes[j]) >= best {
                continue;
            }
            for (b, box_b) in pj.pieces.iter().zip(boxes_j) {
                if gap(box_a, box_b) >= best {
                    continue;
                }
                count!(gjk);
                let (distance, points) =
                    match query::closest_points(wi, &a.shape, wj, &b.shape, best) {
                        // 볼록 다면체끼리는 늘 된다. 안 되면 겹친 것으로 본다 (안전한 쪽)
                        Ok(ClosestPoints::Intersecting) | Err(_) => return Some((0.0, None)),
                        Ok(ClosestPoints::WithinMargin(p1, p2)) => ((p1 - p2).length(), [p1, p2]),
                        Ok(ClosestPoints::Disjoint) => continue,
                    };
                if distance < best {
                    best = distance;
                    found = Some(points);
                }
            }
        }
        found.map(|points| (best, Some(points)))
    }

    /// 짝의 가장 가까운 두 점 (베이스 좌표계 [mm]): 움직이는 팔의 부품 쪽이 앞이다 ([`Self::pair_names`]와 같은
    /// 차례). 안전 평면이면 뒤가 평면 위의 점이다. 겹쳤거나 `window` [mm] 밖이면 없다 (3D가 두 점을 잇는다, 0048의
    /// 5).
    pub fn closest_points(
        &self,
        q: &[f64; 6],
        contact: &Contact,
        window: f32,
    ) -> Option<[Vector; 2]> {
        let placed = self.place(q);
        match *contact {
            Contact::Parts(a, b) => {
                let [on_a, on_b] = self.part_closest(a, b, &placed, window)?.1?;
                Some(if self.parts[a].link == 0 {
                    [on_b, on_a]
                } else {
                    [on_a, on_b]
                })
            }
            Contact::Plane(a, p) => {
                let plane = &self.planes[p];
                let pose = &placed.world[a];
                let lowest = self.parts[a]
                    .points
                    .iter()
                    .map(|point| pose.rotation * *point + pose.translation)
                    .min_by(|x, y| plane.normal.dot(*x).total_cmp(&plane.normal.dot(*y)))?;
                let distance = plane.normal.dot(lowest) - plane.offset;
                (distance > 0.0 && distance < window)
                    .then(|| [lowest, lowest - plane.normal * distance])
            }
        }
    }

    /// 창 안의 짝과 평면마다 거리를 재 알린다. 알림이 Shrink를 돌려주면 그 뒤로는 그보다 가까운 것만 찾는다.
    fn visit(&self, placed: &Placed, window: f32, mut report: impl FnMut(f32, Contact) -> Visit) {
        let mut window = window;
        for la in 0..LINKS {
            for lb in (la + 2)..LINKS {
                if gap(&placed.link_boxes[la], &placed.link_boxes[lb]) >= window {
                    continue;
                }
                for &i in &self.by_link[la] {
                    if gap(&placed.boxes[i], &placed.link_boxes[lb]) >= window {
                        continue;
                    }
                    for &j in &self.by_link[lb] {
                        if gap(&placed.boxes[i], &placed.boxes[j]) >= window
                            || self.allowed(i, j, placed)
                        {
                            continue;
                        }
                        let Some(distance) = self.part_distance(i, j, placed, window) else {
                            continue;
                        };
                        if distance < window {
                            match report(distance, Contact::Parts(i, j)) {
                                Visit::Stop => return,
                                Visit::Shrink(w) => window = w,
                            }
                        }
                    }
                }
            }
        }
        for (k, plane) in self.planes.iter().enumerate() {
            for link in 2..LINKS {
                if box_above(&placed.link_boxes[link], plane) >= window {
                    continue;
                }
                for &i in &self.by_link[link] {
                    if box_above(&placed.boxes[i], plane) >= window
                        || self.allowed_plane(i, k, placed)
                    {
                        continue;
                    }
                    let distance = self.plane_distance(i, plane, placed);
                    if distance < window {
                        match report(distance.max(0.0), Contact::Plane(i, k)) {
                            Visit::Stop => return,
                            Visit::Shrink(w) => window = w,
                        }
                    }
                }
            }
        }
    }

    /// 부품이 평면에서 팔 쪽으로 떨어진 거리 [mm] (넘었으면 0 이하). 평면을 부품 틀로 옮겨 꼭짓점마다 잰다:
    /// n·(R p + t) - d = (Rᵀn)·p + n·t - d. 볼록 조각의 꼭짓점이라 조각까지의 거리와 같다.
    fn plane_distance(&self, i: usize, plane: &Plane, placed: &Placed) -> f32 {
        let pose = &placed.world[i];
        let local = pose.rotation.inverse() * plane.normal;
        let shift = plane.normal.dot(pose.translation) - plane.offset;
        self.parts[i]
            .points
            .iter()
            .map(|p| local.dot(*p))
            .fold(f32::INFINITY, f32::min)
            + shift
    }

    /// 링크 하나의 부품이 안전 평면에 가장 가까운 것. 실행 중에는 링크 2 이상만 본다: 링크 1(J1 몸통과 선반)이 J1
    /// 범위 안에서 평면에서 떨어져 있는지를 시험이 이것으로 본다.
    pub fn plane_clearance(&self, q: &[f64; 6], link: usize) -> Nearest {
        let placed = self.place(q);
        let mut best = Nearest {
            distance: f32::INFINITY,
            contact: None,
        };
        for (k, plane) in self.planes.iter().enumerate() {
            for &i in &self.by_link[link] {
                let distance = self.plane_distance(i, plane, &placed).max(0.0);
                if distance < best.distance {
                    best = Nearest {
                        distance,
                        contact: Some(Contact::Plane(i, k)),
                    };
                }
            }
        }
        best
    }
}

enum Visit {
    Stop,
    Shrink(f32),
}

struct Placed {
    world: Vec<Pose>,
    boxes: Vec<Aabb>,
    link_boxes: Vec<Aabb>,
    /// 링크 0 ~ 6의 자리
    links: [Pose; LINKS],
    /// 관절 각 [rad]
    q: [f64; 6],
    /// 부품마다 조각의 상자 (베이스 좌표계): 처음 쓸 때 셈해 든다 ([`Placed::piece_boxes`])
    pieces: Vec<OnceCell<Box<[Aabb]>>>,
}

impl Placed {
    /// 부품 `i`의 조각마다 상자 (베이스 좌표계). 한 자세에서 한 부품을 여러 짝이 보므로 처음 셈한 것을 든다: 짝마다
    /// 같은 셈을 되풀이하던 것과 값이 같다.
    fn piece_boxes(&self, part: &Part, i: usize) -> &[Aabb] {
        self.pieces[i].get_or_init(|| {
            part.pieces
                .iter()
                .map(|p| p.local_box.transform_by(&self.world[i]))
                .collect()
        })
    }
}

/// 열림 폭 범위 `(lo, hi)`의 손가락 자리: 폭 0의 옮김에 `lo`만큼 연 것을 링크 좌표로 더하고, `lo`부터 `hi`까지는
/// 틀 좌표로 쓸고 간다.
fn slid(
    rotation: &[[f64; 3]; 3],
    mut translation_mm: [f64; 3],
    per_mm: [f64; 3],
    (lo, hi): (f64, f64),
) -> ([f64; 3], Option<Vector>) {
    for (k, row) in rotation.iter().enumerate() {
        translation_mm[k] += lo * (row[0] * per_mm[0] + row[1] * per_mm[1] + row[2] * per_mm[2]);
    }
    let span = hi - lo;
    let sweep = (span > 0.0).then(|| {
        Vector::new(
            (per_mm[0] * span) as f32,
            (per_mm[1] * span) as f32,
            (per_mm[2] * span) as f32,
        )
    });
    (translation_mm, sweep)
}

/// 부품 하나의 형상: 조각마다 볼록 껍질과 상자 (쓸고 가는 부품은 두 자리 꼭짓점의 껍질), 부품의 상자, 꼭짓점.
fn build_shape(spec: &PartSpec) -> Result<Built, String> {
    let mut pieces = Vec::new();
    let mut points = Vec::new();
    for piece in spec.pieces.iter() {
        let mut hull_points = piece.clone();
        if let Some(sweep) = spec.sweep {
            hull_points.extend(piece.iter().map(|p| *p + sweep));
        }
        let hull = ConvexPolyhedron::from_convex_hull(&hull_points)
            .ok_or_else(|| format!("{}: 조각의 볼록 껍질을 만들지 못했다", spec.name))?;
        let local_box = bounds(hull.points());
        points.extend(hull.points().iter().copied());
        pieces.push(Piece {
            shape: hull,
            local_box,
        });
    }
    if pieces.is_empty() {
        return Err(format!("{}: 조각이 없다", spec.name));
    }
    Ok(Built {
        pieces: Arc::new(pieces),
        local_box: bounds(&points),
        points: Arc::new(points),
    })
}

fn bounds(points: &[Vector]) -> Aabb {
    points.iter().fold(Aabb::new_invalid(), |acc, p| {
        Aabb::new(acc.mins.min(*p), acc.maxs.max(*p))
    })
}

/// 회전(행이 먼저)과 옮김 [mm]의 자리.
fn pose_of(rotation: &[[f64; 3]; 3], translation_mm: [f64; 3]) -> Pose {
    let col = |j: usize| {
        Vector::new(
            rotation[0][j] as f32,
            rotation[1][j] as f32,
            rotation[2][j] as f32,
        )
    };
    Pose::from_parts(
        Vector::new(
            translation_mm[0] as f32,
            translation_mm[1] as f32,
            translation_mm[2] as f32,
        ),
        Rotation::from_mat3(&Mat3::from_cols(col(0), col(1), col(2))),
    )
}

/// 관절 각에서 링크 0 ~ 6의 자리 [mm]. 정기구학([`Kinematics::link_frames`])과 같은 셈을 f32로 한다: 원점으로
/// 옮긴 뒤 축 기울기만큼 돌리고 관절 축으로 돈다. 기울기를 빼면 카메라와 인식이 쓰는 팔과 어긋난다 (J1 1.2°에
/// 끝점이 4 ~ 14 mm, 2026-12-07).
fn links_mm(
    q: &[f64; 6],
    origins: &[Vector; 6],
    tilts: &[Rotation; 6],
    axes: &[Vector; 6],
) -> [Pose; LINKS] {
    let mut out = [Pose::IDENTITY; LINKS];
    let mut pose = Pose::IDENTITY;
    for k in 0..6 {
        let turn = tilts[k] * Rotation::from_axis_angle(axes[k], q[k] as f32);
        pose *= Pose::from_parts(origins[k], turn);
        out[k + 1] = pose;
    }
    out
}

fn merge(a: &Aabb, b: &Aabb) -> Aabb {
    Aabb::new(a.mins.min(b.mins), a.maxs.max(b.maxs))
}

/// 두 상자 사이의 틈 [mm] (겹치면 0).
fn gap(a: &Aabb, b: &Aabb) -> f32 {
    count!(boxes);
    let d = (a.mins - b.maxs).max(b.mins - a.maxs).max(Vector::ZERO);
    d.length()
}

/// 상자가 평면에서 팔 쪽으로 떨어진 거리의 하한 [mm] (넘었으면 0 이하).
fn box_above(b: &Aabb, plane: &Plane) -> f32 {
    count!(boxes);
    let n = plane.normal;
    // 법선 쪽으로 가장 낮은 꼭짓점
    let corner = Vector::new(
        if n.x >= 0.0 { b.mins.x } else { b.maxs.x },
        if n.y >= 0.0 { b.mins.y } else { b.maxs.y },
        if n.z >= 0.0 { b.mins.z } else { b.maxs.z },
    );
    n.dot(corner) - plane.offset
}

#[derive(Deserialize)]
struct ManifestFile {
    frames: BTreeMap<String, FrameFile>,
    parts: Vec<PartFile>,
}

#[derive(Deserialize)]
struct FrameFile {
    link: usize,
    #[serde(rename = "T_link_frame")]
    t_link_frame: [[f64; 4]; 4],
}

#[derive(Deserialize)]
struct PartFile {
    name: String,
    frame: String,
    group: String,
    tool: String,
    slide: Option<[f64; 3]>,
    key: String,
}

#[derive(Deserialize)]
struct PiecesFile {
    pieces: Vec<Vec<f32>>,
}

/// 조각 파일 하나: 조각마다 꼭짓점 [mm].
fn read_pieces(dir: &Path, key: &str) -> Result<Vec<Vec<Vector>>, String> {
    let path = dir.join("pieces").join(format!("{key}.json"));
    let text =
        fs::read_to_string(&path).map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
    let file: PiecesFile =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    file.pieces
        .iter()
        .map(|flat| {
            if flat.len() < 12 || flat.len() % 3 != 0 {
                return Err(format!("{}: 조각의 꼭짓점이 모자라다", path.display()));
            }
            Ok(flat
                .as_chunks::<3>()
                .0
                .iter()
                .map(|c| Vector::new(c[0], c[1], c[2]))
                .collect())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use std::sync::Arc;

    /// 지금 팔과 같은 꼴의 기구학 (로봇 설정의 [kinematics])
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

    /// 가운데가 center [mm]이고 반폭이 half인 상자 하나.
    fn cube(name: &str, group: &str, link: usize, center: [f32; 3], half: f32) -> PartSpec {
        let mut points = Vec::new();
        for x in [-half, half] {
            for y in [-half, half] {
                for z in [-half, half] {
                    points.push(Vector::new(center[0] + x, center[1] + y, center[2] + z));
                }
            }
        }
        PartSpec {
            name: name.to_owned(),
            group: group.to_owned(),
            frame: String::new(),
            link,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![points]),
            sweep: None,
        }
    }

    fn settings(planes: Vec<SafetyPlane>) -> CollisionSettings {
        CollisionSettings {
            margin_mm: 3.0,
            planes,
            rest_contact: None,
        }
    }

    fn desk() -> SafetyPlane {
        SafetyPlane {
            name: "책상".to_owned(),
            normal: [0.0, 0.0, 1.0],
            offset_mm: 0.0,
        }
    }

    /// 형상 폴더의 지문: 줄바꿈이 CRLF여도 같고, 내용이나 파일 자리가 바뀌면 다르다.
    #[test]
    fn the_fingerprint_follows_files_not_line_endings() {
        let dir = std::env::temp_dir().join(format!("horibot-collision-fp-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("pieces")).unwrap();
        fs::write(dir.join("parts.json"), "{\"parts\": []}\n").unwrap();
        fs::write(dir.join("pieces/a.json"), "[1, 2]\n[3]\n").unwrap();
        let first = fingerprint(&dir).unwrap();
        assert_eq!(first.len(), 8);
        fs::write(dir.join("pieces/a.json"), "[1, 2]\r\n[3]\r\n").unwrap();
        assert_eq!(fingerprint(&dir).unwrap(), first, "CRLF");
        fs::write(dir.join("pieces/a.json"), "[1, 2]\n[4]\n").unwrap();
        let changed = fingerprint(&dir).unwrap();
        assert_ne!(changed, first, "내용");
        fs::rename(dir.join("pieces/a.json"), dir.join("pieces/b.json")).unwrap();
        assert_ne!(fingerprint(&dir).unwrap(), changed, "자리");
        fs::remove_dir_all(&dir).unwrap();
        assert!(fingerprint(&dir).is_err(), "없는 폴더");
    }

    /// 링크 자리가 정기구학과 같다: 축 기울기가 있어도 (보정 결과의 J1, J4 기울기와 같은 크기).
    #[test]
    fn links_follow_the_kinematics() {
        let tilted = arm()
            .with_tilts([
                [0.0213, -0.0012, 0.0],
                [0.0; 3],
                [0.0; 3],
                [0.0, 0.0, 0.0051],
                [0.0; 3],
                [0.0; 3],
            ])
            .expect("기울기");
        for k in [arm(), tilted] {
            let model = Model::new(&k, Vec::new(), &settings(vec![]), None).expect("모델");
            let q = [0.3, -0.7, 1.1, 2.9, -0.4, 0.8];
            let frames = links_mm(&q, &model.origins, &model.tilts, &model.axes);
            for (f, want) in frames[1..].iter().zip(k.link_frames(&q)) {
                for i in 0..3 {
                    assert!((f.translation[i] - (want.position[i] * 1e3) as f32).abs() < 1e-3);
                }
                let m = Mat3::from_quat(f.rotation);
                for (i, row) in want.rotation.iter().enumerate() {
                    for (j, v) in row.iter().enumerate() {
                        assert!((m.col(j)[i] - *v as f32).abs() < 1e-5);
                    }
                }
            }
        }
    }

    #[test]
    fn far_links_are_checked_and_neighbours_are_not() {
        // 베이스(링크 0)의 상자와 위팔(링크 2)의 상자: 영점에서 위팔 상자는 어깨 위 J2 축 높이(160 mm)에 있다
        let base = cube("베이스/몸통", "베이스", 0, [60.0, 0.0, 100.0], 10.0);
        let shoulder = cube("어깨/집", "어깨", 1, [60.0, 0.0, 100.0], 10.0); // 베이스와 겹치지만 이웃이다
        let upper = cube("위팔/위팔", "위팔", 2, [0.0, 0.0, 50.0], 10.0);
        let model =
            Model::new(&arm(), vec![base, shoulder, upper], &settings(vec![]), None).expect("모델");
        // 영점: 위팔 상자 가운데 (0, 0, 210), 베이스 상자 가운데 (60, 0, 100) → 이웃 아닌 짝은 멀다
        let n = model.nearest(&[0.0; 6], WINDOW_MM);
        assert_eq!(n.contact, None);
        // J2를 앞으로 숙이면 위팔 상자가 (50 sin, 0, 160 + 50 cos)로 내려온다. 90°에서는 (50, 0, 160):
        // x는 겹치고 z 틈은 150 - 110 = 40 > 창
        let q = [0.0, 90f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        assert_eq!(model.nearest(&q, WINDOW_MM).contact, None);
        // 120°에서는 가운데가 (43.3, 0, 135)이고 상자도 120° 돌아서, 아래 모서리가 베이스 상자 윗면(z 110)에서
        // 15 mm(돌지 않은 상자)보다 가깝다
        let q = [0.0, 120f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        let n = model.nearest(&q, WINDOW_MM);
        assert_eq!(n.contact, Some(Contact::Parts(0, 2)));
        assert!(n.distance > 5.0 && n.distance < 15.0, "{n:?}");
        assert!(model.first_within(&q, 3.0).is_none());
        assert!(model.first_within(&q, n.distance + 0.5).is_some());
    }

    #[test]
    fn closest_points_join_the_pair_moving_part_first() {
        // 위의 베이스 상자와 위팔 상자: J2 120°에서 위팔 상자의 아래 모서리가 베이스 상자 윗면(z 110)에 가깝다
        let base = cube("베이스/몸통", "베이스", 0, [60.0, 0.0, 100.0], 10.0);
        let upper = cube("위팔/위팔", "위팔", 2, [0.0, 0.0, 50.0], 10.0);
        let model = Model::new(&arm(), vec![base, upper], &settings(vec![]), None).expect("모델");
        let q = [0.0, 120f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        let n = model.nearest(&q, WINDOW_MM);
        let contact = n.contact.unwrap();
        assert_eq!(model.pair_names(&contact).0, "위팔/위팔");
        let [moving, other] = model.closest_points(&q, &contact, WINDOW_MM).unwrap();
        assert!(
            ((moving - other).length() - n.distance).abs() < 1e-3,
            "{n:?}"
        );
        // 앞이 움직이는 위팔 쪽: 베이스 상자 윗면 위에 있고, 뒤는 그 윗면 위의 점이다
        assert!(
            moving.z > 110.0 && (other.z - 110.0).abs() < 1e-3,
            "{moving} {other}"
        );
        assert!(
            model
                .closest_points(&q, &contact, n.distance - 1.0)
                .is_none(),
            "창 밖"
        );

        // 안전 평면: 뒤의 점은 평면 위, 앞의 점은 그 바로 위
        let tip = cube("위팔/끝", "위팔", 2, [0.0, 0.0, 200.0], 5.0);
        let model = Model::new(&arm(), vec![tip], &settings(vec![desk()]), None).expect("모델");
        let q = [0.0, 125f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        let [above, on] = model
            .closest_points(&q, &Contact::Plane(0, 0), 100.0)
            .unwrap();
        assert!(on.z.abs() < 1e-4 && above.z > 0.0, "{above} {on}");
        assert!((above.x - on.x).abs() < 1e-4 && (above.y - on.y).abs() < 1e-4);
        let gap = model.plane_clearance(&q, 2).distance;
        assert!((above.z - gap).abs() < 1e-3, "{above} {gap}");
    }

    #[test]
    fn desk_plane_sees_links_two_and_beyond() {
        // 링크 1의 상자는 책상 밑으로 내려가 있어도 보지 않는다 (J1 둘레로만 돈다)
        let low = cube("어깨/발", "어깨", 1, [0.0, 0.0, -5.0], 2.0);
        let upper = cube("위팔/끝", "위팔", 2, [0.0, 0.0, 200.0], 5.0);
        let model =
            Model::new(&arm(), vec![low, upper], &settings(vec![desk()]), None).expect("모델");
        assert_eq!(model.nearest(&[0.0; 6], WINDOW_MM).contact, None);
        // 위팔을 앞으로 눕혀 끝이 책상 아래로: z = 160 + 200 cos(100°) = 125, 숙임이 더 크면 내려간다
        let q = [0.0, 150f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        let n = model.nearest(&q, WINDOW_MM);
        assert_eq!(n.contact, Some(Contact::Plane(1, 0)));
        assert_eq!(n.distance, 0.0);
        assert!(model.describe(&n).contains("안전 평면 책상"));
    }

    #[test]
    fn rest_contact_is_ignored_only_on_the_path_off_the_shelf() {
        // 아래팔 상자는 링크 3의 원점(J3)에 있다: J2 = θ에서 (220 sin θ, 0, 160 + 220 cos θ). 선반 상자를 J2 = 100°의
        // J3 바로 밑(20 mm 아래)에 두면 그 둘레에서 닿는다. J2를 줄이면 J3이 올라간다 (떠나는 길)
        let t = 100f32.to_radians();
        let under = [220.0 * t.sin(), 0.0, 160.0 + 220.0 * t.cos() - 20.0];
        let shelf = || cube("선반/선반", "선반", 1, under, 10.0);
        let fore = || cube("아래팔/아래팔", "아래팔", 3, [0.0, 0.0, 0.0], 10.0);
        let mut s = settings(vec![]);
        s.rest_contact = Some(RestContact {
            groups: vec!["아래팔".to_owned()],
            on: "선반".to_owned(),
            to: "rest_above".to_owned(),
            within: 2f64.to_radians(),
        });
        let model0 =
            Model::new(&arm(), vec![shelf(), fore()], &settings(vec![]), None).expect("모델");
        // 닿는 J2 각을 찾아 쉬는 자세로 둔다
        let mut rest = [0.0; 6];
        let mut found = None;
        for tenth in 800..1200 {
            rest[1] = (f64::from(tenth) / 10.0).to_radians();
            if model0.first_within(&rest, 0.0001).is_some() {
                found = Some(rest);
                break;
            }
        }
        let rest = found.expect("닿는 각이 있다");
        let mut above = rest;
        above[1] -= 15f64.to_radians();
        let (shelf, fore) = (shelf(), fore());
        let model = Model::new(&arm(), vec![shelf, fore], &s, Some((&rest, &above))).expect("모델");
        assert!(
            model.first_within(&rest, 3.0).is_none(),
            "쉬는 자세는 봐준다"
        );
        assert!(
            model.first_within(&above, 3.0).is_none(),
            "쉬는 자세 위는 떨어져 있다"
        );
        // 떠나는 길과 읽은 각의 어긋남(폭 2° 안)은 봐준다
        let mut off = rest;
        off[1] -= 0.4f64.to_radians();
        off[2] += 1.5f64.to_radians();
        assert!(model.first_within(&off, 3.0).is_none());
        assert!(model.check_move(&rest, &above).is_ok());
        // 길에서 벗어나면 (J3을 3° 돌림) 다시 본다: 아래팔 상자는 J3 원점에 있어 닿은 채다
        let mut away = rest;
        away[2] += 3f64.to_radians();
        assert!(model.first_within(&away, 3.0).is_some());
        assert!(model.check_move(&rest, &away).is_err());
        // J1은 두 링크를 같이 돌려서 상관없다: 둘 사이 관절(J2, J3)만 본다
        let mut turned = rest;
        turned[0] += 90f64.to_radians();
        assert!(model.first_within(&turned, 3.0).is_none());
    }

    /// 책상에 눕는 쉬는 자세: 안전 평면의 닿음도 앉는 묶음만, 앉고 떠나는 길에서만 보지 않는다.
    #[test]
    fn a_seat_on_a_plane_is_ignored_only_for_its_groups_on_the_path_off_the_table() {
        // 아래팔을 곧게 내린 자세(J2 + J3 = 180°)에서 J4 원점의 높이는 160 + 220 cos J2 - 180 mm다. 손목 상자(반폭 20)의
        // 밑이 책상에 닿는 J2를 쉬는 자세로, 거기서 15° 세운 것을 그 위로 둔다. 손 상자는 손목 밑보다 2 mm 높다
        let wrist = || cube("손목 1/몸통", "손목 1", 4, [0.0, 0.0, 0.0], 20.0);
        let hand = || cube("그리퍼/몸통", "그리퍼", 4, [0.0, 60.0, 0.0], 18.0);
        let pose = |j2: f64| [0.3, j2, PI - j2, 0.0, 0.0, 0.0];
        let down = (40.0f64 / 220.0).acos();
        let (rest, above) = (pose(down), pose(down - 15f64.to_radians()));
        let mut s = settings(vec![desk()]);
        s.rest_contact = Some(RestContact {
            groups: vec!["손목 1".to_owned()],
            on: "책상".to_owned(),
            to: "rest_above".to_owned(),
            within: 2f64.to_radians(),
        });
        let build = |specs| Model::new(&arm(), specs, &s, Some((&rest, &above))).expect("모델");
        let model = build(vec![wrist()]);
        let strict = model.without_rest_contact();
        assert_eq!(model.first_within(&rest, 3.0), None, "눕는 자세는 봐준다");
        assert_eq!(model.nearest(&rest, WINDOW_MM).contact, None);
        assert!(
            strict.first_within(&rest, 3.0).is_some(),
            "봐주지 않는 모형은 본다"
        );
        // 떠나고 눕는 길, 책상에 막혀 조금 덜 간 자리(폭 2° 안)
        assert!(model.check_move(&above, &rest).is_ok());
        assert!(strict.check_move(&above, &rest).is_err());
        let mut short = rest;
        short[1] -= 1.5f64.to_radians();
        assert_eq!(model.first_within(&short, 3.0), None);
        // 길에서 벗어나면 다시 본다: 아래팔을 기울이거나 손목을 꺾으면 막힌다
        for (joint, off) in [(2, 5.0), (3, 3.0)] {
            let mut away = rest;
            away[joint] += f64::to_radians(off);
            assert!(
                model.first_within(&away, 3.0).is_some(),
                "J{} {off}°",
                joint + 1
            );
        }
        // 책상은 J1이 돌아도 높이가 그대로다: 힘이 풀린 팔을 옆으로 밀어 두었어도 거기서 떠난다
        let mut aside = rest;
        aside[0] += 30f64.to_radians();
        let mut lifted = aside;
        lifted[1] = above[1];
        assert_eq!(model.first_within(&aside, 3.0), None);
        for to in [lifted, above] {
            assert!(model.check_move(&aside, &to).is_ok());
            assert!(strict.check_move(&aside, &to).is_err());
        }
        // 기운 평면이면 J1이 돌 때 높이가 바뀐다: J1도 길 위에 있어야 한다
        let mut slope = s.clone();
        slope.planes[0].normal = [0.0, -0.3, 1.0];
        let tilted =
            Model::new(&arm(), vec![wrist()], &slope, Some((&rest, &above))).expect("모델");
        let strict_tilted = tilted.without_rest_contact();
        assert!(strict_tilted.first_within(&aside, 3.0).is_some());
        assert!(tilted.first_within(&aside, 3.0).is_some());
        // 앉는 묶음이 아닌 것(손)은 눕는 자세에서도 본다
        let both = build(vec![wrist(), hand()]);
        let n = both.first_within(&rest, 3.0).expect("손은 본다");
        assert_eq!(n.contact, Some(Contact::Plane(1, 0)));
        assert_eq!(
            both.nearest(&rest, WINDOW_MM).contact,
            Some(Contact::Plane(1, 0))
        );
        assert!(both.check_move(&above, &rest).is_err());
        // 이름이 묶음도 안전 평면도 아니면 만들지 않는다
        let mut wrong = s.clone();
        wrong.rest_contact.as_mut().unwrap().on = "바닥".to_owned();
        let why = Model::new(&arm(), vec![wrist()], &wrong, Some((&rest, &above))).err();
        assert!(why.expect("막는다").contains("바닥"));
    }

    #[test]
    fn a_move_through_an_obstacle_is_blocked_between_clear_ends() {
        // 베이스 앞에 기둥, 위팔 끝 상자가 J1을 돌며 그 기둥을 지나간다: 시작과 끝은 비어 있다
        let post = cube("베이스/기둥", "베이스", 0, [0.0, 250.0, 300.0], 15.0);
        let tip = cube("위팔/끝", "위팔", 2, [0.0, 0.0, 200.0], 10.0);
        let model = Model::new(&arm(), vec![post, tip], &settings(vec![]), None).expect("모델");
        // J2 = 60°: 끝은 J1 축에서 200 sin 60 = 173 mm, 높이 160 + 100 = 260 mm
        let q = |j1: f64| [j1.to_radians(), 60f64.to_radians(), 0.0, 0.0, 0.0, 0.0];
        // 기둥을 위팔 끝 원 위(반지름 173, 높이 260)의 J1 = 90° 자리로 옮긴 모델을 다시 만든다
        let post = cube("베이스/기둥", "베이스", 0, [0.0, 173.2, 260.0], 15.0);
        let tip = cube("위팔/끝", "위팔", 2, [0.0, 0.0, 200.0], 10.0);
        let model2 = Model::new(&arm(), vec![post, tip], &settings(vec![]), None).expect("모델");
        let _ = model;
        assert!(model2.first_within(&q(0.0), 3.0).is_none());
        assert!(model2.first_within(&q(180.0), 3.0).is_none());
        let blocked = model2
            .check_move(&q(0.0), &q(180.0))
            .expect_err("가운데에서 막힌다");
        assert!(
            blocked.fraction > 0.2 && blocked.fraction < 0.8,
            "{blocked:?}"
        );
        // 기둥을 피하는 길(반대로 돌기)은 지난다
        let report = model2.check_move(&q(0.0), &q(-150.0)).expect("지난다");
        assert!(report.samples > 2);
        assert!(report.nearest.distance >= 3.0);
    }

    #[test]
    fn sweep_covers_the_whole_finger_travel() {
        // 손가락(링크 6)이 열리며 +x로 30 mm 간다: 쓸고 간 모양이라 다 연 자리의 장애물에도 걸린다
        let mut finger = cube("그리퍼/손가락", "그리퍼", 6, [0.0, 0.0, 0.0], 2.0);
        finger.sweep = Some(Vector::new(30.0, 0.0, 0.0));
        let model = Model::new(&arm(), vec![finger], &settings(vec![]), None).expect("모델");
        let part = &model.parts[0];
        assert!((part.local_box.maxs.x - 32.0).abs() < 1e-4);
        assert!((part.local_box.mins.x + 2.0).abs() < 1e-4);
    }

    #[test]
    fn reach_bounds_how_far_points_move() {
        let tip = cube("손목 2/끝", "손목 2", 6, [0.0, 0.0, 100.0], 1.0);
        let model = Model::new(&arm(), vec![tip], &settings(vec![]), None).expect("모델");
        // 임의의 작은 관절 걸음에서 점이 움직인 거리 ≤ Σ reach |Δq|
        let (origins, tilts, axes) = (model.origins, model.tilts, model.axes);
        let p = Vector::new(0.0, 0.0, 100.0);
        let a = [0.2, -0.4, 0.9, 2.5, 0.3, -1.0];
        for k in 0..6 {
            let mut b = a;
            b[k] += 0.01;
            let pa = links_mm(&a, &origins, &tilts, &axes)[6] * p;
            let pb = links_mm(&b, &origins, &tilts, &axes)[6] * p;
            let moved = (pa - pb).length();
            assert!(
                moved <= model.reach[k] * 0.01 + 1e-3,
                "J{} {moved} > {}",
                k + 1,
                model.reach[k] * 0.01
            );
        }
        let _ = PI;
    }
}
