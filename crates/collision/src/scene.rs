//! 장면: 책상 위의 바깥 물체 (docs/decisions/0046-software-foundation.md의 5, 7, 0050-application-path.md의 5).
//!
//! 물체는 이름 붙은 볼록 조각의 묶음이고 베이스 좌표계 [mm]에 놓인다. 물체마다 여유와 묶음 이름이 있다. 도구에
//! 붙인 물체(집은 블록)는 링크 6 좌표계의 조각으로 팔과 같이 움직인다. 팔(링크 1 ~ 6과 도구)과 물체 사이를 로봇
//! 자신·책상·벽과 같은 볼록 조각과 질문으로 본다. 컨트롤러는 장면을 쓰지 않는다: 장면은 로봇 모듈과 PC의 도구(순서
//! 파일의 길 찾기)가 쥔다 (0023의 1).
//!
//! 검사 ([`SceneCheck`]):
//! - 로봇 자신·책상·벽은 `own` 모형(컨트롤러와 같은 쓸고 간 손가락, 로봇 모듈은 계획 여유를 더한 여유)으로, 물체와의
//!   거리는 `grip` 모형(그 길의 손가락 폭)으로 본다. 둘은 같은 형상 자료와 기구학이고 손가락만 다르다.
//! - 닿아도 되는 짝([`Rules::touch`])은 그 이동 동안 보지 않는다: 손가락 ↔ 물체나 묶음, 붙인 물체 ↔ 물체나 묶음이나
//!   안전 평면. 손가락과 안전 평면 사이는 늘 본다 (컨트롤러의 책상 검사는 마지막 안전이다).
//! - 여유 바꾸기([`Rules::margins`]): 이름이나 묶음 이름으로 그 이동 동안의 여유.
//! - 붙인 물체는 다른 물체, 로봇 자신(링크 0 ~ 5: 링크 6과는 늘 같은 자리라 보지 않는다), 책상·벽과 견준다.
//!   로봇 자신·책상·벽과는 `own`의 여유다.
//! - 처음부터 여유 안인 짝: 길 동안 거리가 시작보다 줄지 않으면 받는다. 겹친 짝은 닿아도 되는 짝일 때만 받는다
//!   (닿아도 되는 짝은 보지 않으므로, 겹친 채 시작하는 다른 짝은 막힌다).
//! - 겹침(거리 0)은 여유와 상관없이 막힌다: 여유는 [`MIN_MARGIN_MM`] 아래로 두지 않고(여유 0을 준 물체도),
//!   처음부터 여유 안인 짝의 여유는 시작 거리의 절반 아래로 두지 않는다.
//! - 길의 걸음은 팔의 점과 붙인 물체의 점이 움직이는 거리의 상한으로 잰다 (붙인 물체는 팔 부품보다 멀리 나갈 수
//!   있다).
//!
//! 장면 파일(JSON)은 설계 코드가 쓴다:
//! `{"name": …, "objects": [{"name": …, "margin_mm": 5.0, "pieces": [[[x, y, z], …], …]}]}`.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use parry3d::bounding_volume::Aabb;
use parry3d::math::{Pose, Vector};
use parry3d::query::{self, ClosestPoints};
use parry3d::shape::ConvexPolyhedron;
use serde::Deserialize;

use crate::{
    Contact, HINT_BAND_MM, LINKS, MIN_STEP_MM, Model, Placed, Plane, Visit, WINDOW_MM, bounds,
    count, gap,
};

/// 볼록 조각과 그 상자.
type Pieces = Vec<(ConvexPolyhedron, Aabb)>;

/// 장면의 물체 하나: 볼록 조각들 (베이스 좌표계).
#[derive(Clone)]
pub struct Object {
    pub name: String,
    /// 묶음 이름: 짝과 여유를 묶음으로 고른다
    pub group: Option<String>,
    /// 이 물체와 팔 사이에 둘 여유 [mm]
    pub margin: f32,
    pieces: Pieces,
    /// 조각마다 상자를 장면 검사가 쓰는 꼴로 옮긴 것 (베이스 좌표계 그대로. 질문마다 옮기던 셈과 값이 같다)
    boxes: Vec<Aabb>,
    bounds: Aabb,
}

/// 도구에 붙인 물체 하나: 링크 6 좌표계의 볼록 조각들.
#[derive(Clone)]
pub struct Attached {
    pub name: String,
    pub group: Option<String>,
    /// 이 물체와 다른 물체 사이의 여유는 다른 물체의 여유다. 이 값은 기록과 버스에 남긴다
    pub margin: f32,
    pieces: Pieces,
    /// 조각 껍질의 꼭짓점 (링크 6 좌표계, 안전 평면까지 거리)
    points: Vec<Vector>,
    bounds: Aabb,
}

/// 장면: 놓인 물체와 붙인 물체.
#[derive(Clone, Default)]
pub struct Scene {
    pub name: String,
    pub objects: Vec<Object>,
    pub attached: Vec<Attached>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SceneFile {
    name: String,
    objects: Vec<ObjectFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ObjectFile {
    name: String,
    margin_mm: f64,
    pieces: Vec<Vec<[f64; 3]>>,
}

/// 조각들의 볼록 껍질과 상자, 꼭짓점.
fn hulls(name: &str, pieces: &[Vec<Vector>]) -> Result<(Pieces, Vec<Vector>, Aabb), String> {
    let mut built = Vec::with_capacity(pieces.len());
    let mut all = Vec::new();
    for points in pieces {
        let hull = ConvexPolyhedron::from_convex_hull(points)
            .ok_or_else(|| format!("{name}: 조각의 볼록 껍질을 만들지 못했다"))?;
        all.extend(hull.points().iter().copied());
        let local = bounds(hull.points());
        built.push((hull, local));
    }
    if built.is_empty() {
        return Err(format!("{name}: 조각이 없다"));
    }
    let bounds = bounds(&all);
    Ok((built, all, bounds))
}

fn vectors(pieces: &[Vec<[f64; 3]>]) -> Vec<Vec<Vector>> {
    pieces
        .iter()
        .map(|piece| {
            piece
                .iter()
                .map(|p| Vector::new(p[0] as f32, p[1] as f32, p[2] as f32))
                .collect()
        })
        .collect()
}

impl Scene {
    /// 장면 파일을 읽는다.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        let file: SceneFile =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut scene = Scene {
            name: file.name,
            ..Scene::default()
        };
        for object in file.objects {
            scene.add_object(&object.name, None, object.margin_mm, &object.pieces)?;
        }
        Ok(scene)
    }

    /// 물체를 더한다 (조각마다 꼭짓점, 베이스 좌표계 mm).
    pub fn add(&mut self, name: &str, margin: f32, pieces: &[Vec<Vector>]) -> Result<(), String> {
        let (pieces, _, bounds) = hulls(name, pieces)?;
        self.objects.push(Object {
            name: name.to_owned(),
            group: None,
            margin,
            boxes: placed_boxes(&pieces, &Pose::IDENTITY),
            pieces,
            bounds,
        });
        Ok(())
    }

    /// 묶음이 있는 물체를 더한다 (조각마다 꼭짓점, 베이스 좌표계 mm).
    pub fn add_object(
        &mut self,
        name: &str,
        group: Option<&str>,
        margin_mm: f64,
        pieces: &[Vec<[f64; 3]>],
    ) -> Result<(), String> {
        let (pieces, _, bounds) = hulls(name, &vectors(pieces))?;
        self.objects.push(Object {
            name: name.to_owned(),
            group: group.map(str::to_owned),
            margin: margin_mm as f32,
            boxes: placed_boxes(&pieces, &Pose::IDENTITY),
            pieces,
            bounds,
        });
        Ok(())
    }

    /// 도구에 붙인 물체를 더한다 (조각마다 꼭짓점, 링크 6 좌표계 mm).
    pub fn attach(
        &mut self,
        name: &str,
        group: Option<&str>,
        margin_mm: f64,
        pieces: &[Vec<[f64; 3]>],
    ) -> Result<(), String> {
        let (pieces, points, bounds) = hulls(name, &vectors(pieces))?;
        self.attached.push(Attached {
            name: name.to_owned(),
            group: group.map(str::to_owned),
            margin: margin_mm as f32,
            pieces,
            points,
            bounds,
        });
        Ok(())
    }

    pub fn is_empty(&self) -> bool {
        self.objects.is_empty() && self.attached.is_empty()
    }

    /// 이름이 `names`에 든 물체를 뺀 장면 (닿아도 되는 물체: 정밀도 재기의 마지막 누름에서 바늘).
    pub fn without(&self, names: &[String]) -> Scene {
        Scene {
            name: self.name.clone(),
            objects: self
                .objects
                .iter()
                .filter(|o| !names.contains(&o.name))
                .cloned()
                .collect(),
            attached: self.attached.clone(),
        }
    }
}

/// 닿아도 되는 짝의 팔 쪽.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ArmSide {
    /// 그리퍼의 두 손가락 (열림 폭을 따라 움직이는 부품)
    Fingers,
    /// 붙인 물체 (이름)
    Attached(String),
}

/// 닿아도 되는 짝의 물체 쪽.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OtherSide {
    /// 물체 이름이나 묶음 이름
    Object(String),
    /// 안전 평면 (이름, "책상"): 붙인 물체만 짝이 된다
    Plane(String),
}

/// 이동 하나의 규칙: 닿아도 되는 짝과 바꾼 여유.
#[derive(Debug, Clone, Default)]
pub struct Rules {
    pub touch: Vec<(ArmSide, OtherSide)>,
    /// 물체 이름이나 묶음 이름 → 이 이동 동안의 여유 [mm] (물체 이름이 묶음보다 먼저다)
    pub margins: Vec<(String, f32)>,
}

impl Rules {
    fn object_margin(&self, object: &Object) -> f32 {
        let by_name = self.margins.iter().find(|(n, _)| *n == object.name);
        let by_group = || {
            self.margins
                .iter()
                .find(|(n, _)| object.group.as_deref() == Some(n.as_str()))
        };
        by_name
            .or_else(by_group)
            .map_or(object.margin, |(_, margin)| *margin)
            .max(MIN_MARGIN_MM)
    }

    fn touches(&self, arm: &ArmSide, object: &Object) -> bool {
        self.touch.iter().any(|(a, o)| {
            a == arm
                && matches!(o, OtherSide::Object(name)
                    if *name == object.name || object.group.as_deref() == Some(name.as_str()))
        })
    }

    fn touches_plane(&self, attached: &str, plane: &str) -> bool {
        self.touch.iter().any(|(a, o)| {
            matches!(a, ArmSide::Attached(n) if n == attached)
                && matches!(o, OtherSide::Plane(p) if p == plane)
        })
    }
}

/// 한 자세에서 가장 빠듯한 것: 여유를 뺀 남는 거리와 그 짝.
#[derive(Debug, Clone, PartialEq)]
pub struct Clearance {
    /// 거리에서 그 짝의 여유를 뺀 값 [mm]. 0보다 작으면 여유 안에 들었다
    pub slack: f32,
    /// 그 짝의 거리 [mm] (창 밖이면 창)
    pub distance: f32,
    /// 사람이 볼 짝 ("그리퍼/손가락 1 ↔ 게이지 받침")
    pub what: String,
    /// 팔 쪽 (부품 이름이나 붙인 물체 이름). 창 안에 아무것도 없으면 비었다
    pub arm: String,
    /// 짝 (물체 이름, 부품 이름, 안전 평면 이름)
    pub other: String,
    /// 그 짝의 여유 [mm] (처음부터 여유 안인 짝은 시작 거리)
    pub margin: f32,
}

/// 길(관절 공간의 곧은 토막을 이은 길) 검사의 결과.
#[derive(Debug, Clone, PartialEq)]
pub struct PathReport {
    /// 검사한 자세 수
    pub samples: usize,
    /// 길에서 가장 빠듯했던 것
    pub tightest: Clearance,
    /// 그 자리: 0(시작) ~ 1(끝). 팔의 점이 움직이는 거리의 상한([`Model::reach`])으로 잰 길의 몫이다 (토막
    /// 하나면 그 토막의 몫)
    pub at: f64,
    /// 그 자세 [rad]
    pub q: [f64; 6],
}

/// 검사하는 짝.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Pair {
    /// 로봇 자신·책상·벽 (`own` 모형의 짝)
    Own(Contact),
    /// `grip` 모형의 부품, 물체
    PartObject(usize, usize),
    /// 붙인 물체, 물체
    AttachedObject(usize, usize),
    /// 붙인 물체, `own` 모형의 부품 (링크 0 ~ 5)
    AttachedPart(usize, usize),
    /// 붙인 물체, 안전 평면
    AttachedPlane(usize, usize),
}

/// 처음부터 여유 안인 짝의 시작 거리: 거리가 이만큼 줄면 막힌다 (자세 사이의 셈 흔들림) [mm]
const START_SLIP_MM: f32 = 0.05;
/// 여유의 바닥 [mm]: 여유를 0으로 준 짝도 겹치면(거리 0) 남는 거리가 0보다 작아 막힌다
pub const MIN_MARGIN_MM: f32 = 0.05;

/// 곧은 토막 위의 자세: `a`에서 `b`로 `s`(0 ~ 1)만큼. 길의 걸음과 끝 자세 먼저 보기([`SceneCheck::passes`])가 같은
/// 셈을 써서 끝 자세가 비트까지 같다.
fn along(a: &[f64; 6], b: &[f64; 6], s: f64) -> [f64; 6] {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * s)
}

/// 처음부터 여유 안인 짝의 여유: 시작 거리에서 셈 흔들림 몫을 뺀 것, 시작 거리의 절반 아래로는 두지 않는다 (시작
/// 거리가 흔들림 몫보다 작아도 겹치면 막힌다).
fn start_margin(first: f32) -> f32 {
    (first - START_SLIP_MM).max(first * 0.5)
}

/// 자세 하나의 가장 빠듯한 짝.
#[derive(Debug, Clone, Copy)]
struct Tight {
    slack: f32,
    distance: f32,
    margin: f32,
    pair: Option<Pair>,
}

impl Tight {
    fn offer(&mut self, pair: Pair, distance: f32, margin: f32) {
        let slack = distance - margin;
        if slack < self.slack {
            *self = Tight {
                slack,
                distance,
                margin,
                pair: Some(pair),
            };
        }
    }
}

/// 장면 검사 (모듈 설명).
#[derive(Clone, Copy)]
pub struct SceneCheck<'a> {
    /// 로봇 자신·책상·벽의 모형
    pub own: &'a Model,
    /// 장면의 물체와 견줄 모형 (`own`과 손가락만 다르다)
    pub grip: &'a Model,
    pub scene: &'a Scene,
    pub rules: &'a Rules,
}

impl SceneCheck<'_> {
    /// 한 자세의 빠듯함. `window` [mm] 밖은 창으로 본다.
    pub fn clearance(&self, q: &[f64; 6], window: f32) -> Clearance {
        let tight = self.evaluate(q, window, &BTreeMap::new(), None);
        self.describe(&tight)
    }

    /// 관절 공간의 곧은 길을 검사한다 ([`SceneCheck::polyline`]의 토막 하나). 막히면 막힌 자리의 결과를 `Err`로
    /// 낸다.
    pub fn path(&self, from: &[f64; 6], to: &[f64; 6]) -> Result<PathReport, Box<PathReport>> {
        self.polyline(from, &[*to])
    }

    /// 관절 공간의 곧은 길이 지나가는가: [`SceneCheck::path`]가 `Ok`인가와 같은 답이다. 끝 자세를 먼저 본다. 길의
    /// 마지막 걸음은 끝 자세 그대로이고 처음부터 여유 안인 짝도 같은 시작에서 정하므로, 끝이 막히면 길도 막힌다. 길
    /// 찾기에서 나무를 뻗는 걸음의 절반쯤이 막히는데, 끝이 막힌 걸음은 길을 걷지 않고 끝난다.
    pub fn passes(&self, from: &[f64; 6], to: &[f64; 6]) -> bool {
        let start = self.start_pairs(from);
        self.evaluate(&along(from, to, 1.0), WINDOW_MM, &start, None)
            .slack
            >= 0.0
            && self.walk(from, &[*to], &start).is_ok()
    }

    /// `from`에서 `through`의 자세를 차례로 곧게 잇는 길을 검사한다 (남는 거리만큼 건너뛴다,
    /// [`Model::check_move`]와 같은 걸음. 토막의 이음매도 그대로 건너뛴다). 처음부터 여유 안인 짝은 길의
    /// 시작(`from`)에서 한 번만 정한다: 토막마다 정하면 조금씩 다가가는 길이 지난다. 막히면 막힌 자리의 결과를
    /// `Err`로 낸다 (드물고 커서 상자에 둔다).
    pub fn polyline(
        &self,
        from: &[f64; 6],
        through: &[[f64; 6]],
    ) -> Result<PathReport, Box<PathReport>> {
        let start = self.start_pairs(from);
        self.walk(from, through, &start)
    }

    /// [`Self::polyline`]의 걸음: 처음부터 여유 안인 짝(`start`)은 받는다.
    fn walk(
        &self,
        from: &[f64; 6],
        through: &[[f64; 6]],
        start: &BTreeMap<Pair, f32>,
    ) -> Result<PathReport, Box<PathReport>> {
        let mut corners = Vec::with_capacity(through.len() + 1);
        corners.push(*from);
        corners.extend_from_slice(through);
        // 토막마다 팔과 붙인 물체의 점이 움직이는 거리의 상한 [mm]
        let reach = self.reach();
        let lengths: Vec<f64> = corners
            .windows(2)
            .map(|w| {
                (0..6)
                    .map(|k| f64::from(reach[k]) * (w[1][k] - w[0][k]).abs())
                    .sum()
            })
            .collect();
        let total: f64 = lengths.iter().sum();
        let mut segment = 0;
        let mut before = 0.0f64;
        let mut d = 0.0f64;
        let mut samples = 0;
        let mut tightest: Option<(Tight, f64, [f64; 6])> = None;
        // 앞 자세의 가장 빠듯한 짝: 다음 자세의 처음 창을 좁힌다 (답은 같다)
        let mut hint = None;
        loop {
            while segment + 1 < lengths.len() && d > before + lengths[segment] {
                before += lengths[segment];
                segment += 1;
            }
            let q: [f64; 6] = match lengths.get(segment) {
                None => *from,
                Some(&length) => {
                    let s = if length > 0.0 {
                        ((d - before) / length).clamp(0.0, 1.0)
                    } else {
                        1.0
                    };
                    along(&corners[segment], &corners[segment + 1], s)
                }
            };
            let here = self.evaluate(&q, WINDOW_MM, start, hint);
            hint = here.pair;
            samples += 1;
            if tightest
                .as_ref()
                .is_none_or(|(t, _, _)| here.slack < t.slack)
            {
                let at = if total > 0.0 { d / total } else { 0.0 };
                tightest = Some((here, at, q));
            }
            if here.slack < 0.0 || samples >= crate::MAX_SAMPLES {
                return Err(Box::new(self.report(samples, tightest)));
            }
            if d >= total {
                break;
            }
            d = (d + f64::from(here.slack.max(MIN_STEP_MM))).min(total);
        }
        Ok(self.report(samples, tightest))
    }

    /// 관절이 1 rad 돌 때 팔의 점과 붙인 물체의 점이 움직이는 거리의 상한 [mm] (관절마다). 붙인 물체는 링크 6
    /// 원점에서 가장 먼 꼭짓점의 거리로 넣는다. 길의 몫([`PathReport::at`])을 이 무게로 잰다 (로봇 모듈의 방향
    /// 조건도 같은 잣대로 잰다).
    pub fn reach(&self) -> [f32; 6] {
        let radius = self
            .scene
            .attached
            .iter()
            .flat_map(|a| a.points.iter())
            .map(|p| p.length())
            .fold(0.0f32, f32::max);
        self.own.reach_with_tool(radius)
    }

    /// 로봇 자신·책상·벽의 여유 ([`MIN_MARGIN_MM`]이 바닥).
    fn own_margin(&self) -> f32 {
        self.own.margin.max(MIN_MARGIN_MM)
    }

    fn report(&self, samples: usize, tightest: Option<(Tight, f64, [f64; 6])>) -> PathReport {
        let (tight, at, q) = tightest.expect("한 자세는 봤다");
        PathReport {
            samples,
            tightest: self.describe(&tight),
            at,
            q,
        }
    }

    /// 처음 자세에서 여유 안인 짝과 그 거리. 겹친 짝(거리 0)은 넣지 않는다: 그대로 막힌다. 짝의 차례로 든다: 남는
    /// 거리가 같은 짝 가운데 무엇을 내는지가 돌 때마다 같다 (HashMap은 프로세스마다 차례가 달라 흔들렸다, 2026-12-08).
    fn start_pairs(&self, q: &[f64; 6]) -> BTreeMap<Pair, f32> {
        let mut out = BTreeMap::new();
        let po = self.own.place(q);
        let margin = self.own_margin();
        self.own.visit(&po, margin, |distance, contact| {
            if distance > 0.0 && distance < margin {
                out.insert(Pair::Own(contact), distance);
            }
            Visit::Shrink(margin)
        });
        if self.scene.is_empty() {
            return out;
        }
        let pg = self.grip.place(q);
        self.scene_pairs(&po, &pg, WINDOW_MM, &mut |pair, distance, pair_margin| {
            if distance > 0.0 && distance < pair_margin {
                out.insert(pair, distance);
            }
            // 여유 안의 짝을 모두 본다
            Some(0.0)
        });
        out
    }

    /// 가장 빠듯한 짝. 처음부터 여유 안인 짝(`start`)은 그 거리를 여유로 본다. `hint`(앞 자세의 가장 빠듯한 짝)가
    /// 있으면 그 짝의 지금 남는 거리를 먼저 재서 처음 창을 거기로 좁힌다: 답은 그보다 빠듯할 수 없고, 차례와 견줌은
    /// 그대로라 답이 같다. `hint`가 없으면 상자 틈으로 고른 짝 둘(로봇 자신·책상·벽 하나, 장면 하나)의 남는 거리 가운데
    /// 작은 것으로 좁힌다 (같은 까닭).
    fn evaluate(
        &self,
        q: &[f64; 6],
        window: f32,
        start: &BTreeMap<Pair, f32>,
        hint: Option<Pair>,
    ) -> Tight {
        let own_margin = self.own_margin();
        let po = self.own.place(q);
        let pg = if self.scene.is_empty() {
            None
        } else {
            Some(self.grip.place(q))
        };
        let open = window - own_margin;
        let slack = |pair| self.pair_slack(pair, &po, pg.as_ref(), start);
        let known = match hint {
            Some(pair) => slack(pair),
            None => {
                let own = self.own.seed(&po, window).map(Pair::Own);
                let scene = pg.as_ref().and_then(|pg| self.scene_seed(&po, pg));
                [own, scene]
                    .into_iter()
                    .flatten()
                    .filter_map(slack)
                    .reduce(f32::min)
            }
        };
        let first = known.map_or(open, |slack| open.min(slack + HINT_BAND_MM));
        let best = self.tightest(&po, pg.as_ref(), window, start, first);
        if best.pair.is_none() && first < open {
            // 그 짝을 이 자세에서 보지 않게 됐다 (앉고 떠나는 길): 처음 창으로 다시 본다
            return self.tightest(&po, pg.as_ref(), window, start, open);
        }
        best
    }

    /// 처음 남는 거리 `first` 안에서 가장 빠듯한 짝 ([`Self::evaluate`]).
    fn tightest(
        &self,
        po: &Placed,
        pg: Option<&Placed>,
        window: f32,
        start: &BTreeMap<Pair, f32>,
        first: f32,
    ) -> Tight {
        let own = self.own;
        let own_margin = self.own_margin();
        let mut best = Tight {
            slack: first,
            distance: window,
            margin: own_margin,
            pair: None,
        };
        // 로봇 자신·책상·벽: 처음부터 여유 안인 짝은 아래에서 따로 본다
        let mut limit = (first + own_margin).min(window);
        own.visit(po, limit, |distance, contact| {
            let pair = Pair::Own(contact);
            if !start.contains_key(&pair) {
                best.offer(pair, distance, own_margin);
                limit = (best.slack + own_margin).min(window);
            }
            if distance <= 0.0 && !start.contains_key(&pair) {
                Visit::Stop
            } else {
                Visit::Shrink(limit)
            }
        });
        if let Some(pg) = pg {
            self.scene_pairs(po, pg, best.slack, &mut |pair, distance, margin| {
                if !start.contains_key(&pair) {
                    best.offer(pair, distance, margin);
                }
                // 다음 짝은 지금 가장 빠듯한 것보다 빠듯할 때만 본다 (그 짝의 여유를 더한 거리 안)
                Some(best.slack)
            });
        }
        // 처음부터 여유 안인 짝: 거리가 시작보다 줄지 않아야 한다
        for (pair, first) in start {
            if let Some(distance) = self.pair_distance(*pair, po, pg) {
                best.offer(*pair, distance, start_margin(*first));
            }
        }
        best
    }

    /// 앞 자세 없이 묻는 자세의 처음 짝 가운데 장면 쪽 ([`Self::evaluate`]): [`Self::scene_pairs`]가 보는 짝 가운데
    /// 상자 틈 - 그 짝의 여유가 가장 작은 것 (붙인 물체와 평면은 거리 그대로). 상자만 견주고 GJK는 부르지 않는다.
    fn scene_seed(&self, po: &Placed, pg: &Placed) -> Option<Pair> {
        let rules = self.rules;
        let mut best: Option<(f32, Pair)> = None;
        let beats = |key: f32, best: &Option<(f32, Pair)>| best.is_none_or(|(b, _)| key < b);
        for (o, object) in self.scene.objects.iter().enumerate() {
            let margin = rules.object_margin(object);
            let fingers_touch = rules.touches(&ArmSide::Fingers, object);
            for link in 1..LINKS {
                if !beats(gap(&pg.link_boxes[link], &object.bounds) - margin, &best) {
                    continue;
                }
                for &i in &self.grip.by_link[link] {
                    if fingers_touch && self.grip.is_finger(i) {
                        continue;
                    }
                    let key = gap(&pg.boxes[i], &object.bounds) - margin;
                    if beats(key, &best) {
                        best = Some((key, Pair::PartObject(i, o)));
                    }
                }
            }
        }
        let link6 = pg.links[6];
        for (a, attached) in self.scene.attached.iter().enumerate() {
            let arm = ArmSide::Attached(attached.name.clone());
            let own_bounds = attached.bounds.transform_by(&link6);
            for (o, object) in self.scene.objects.iter().enumerate() {
                if rules.touches(&arm, object) {
                    continue;
                }
                let key = gap(&own_bounds, &object.bounds) - rules.object_margin(object);
                if beats(key, &best) {
                    best = Some((key, Pair::AttachedObject(a, o)));
                }
            }
            let margin = self.own_margin();
            for link in 0..6 {
                if !beats(gap(&po.link_boxes[link], &own_bounds) - margin, &best) {
                    continue;
                }
                for &i in &self.own.by_link[link] {
                    let key = gap(&po.boxes[i], &own_bounds) - margin;
                    if beats(key, &best) {
                        best = Some((key, Pair::AttachedPart(a, i)));
                    }
                }
            }
            for (k, plane) in self.own.planes.iter().enumerate() {
                if rules.touches_plane(&attached.name, &plane.name) {
                    continue;
                }
                let key = attached_plane_distance(attached, &link6, plane).max(0.0) - margin;
                if beats(key, &best) {
                    best = Some((key, Pair::AttachedPlane(a, k)));
                }
            }
        }
        best.map(|(_, pair)| pair)
    }

    /// 짝 하나의 지금 남는 거리 (그 짝의 여유를 뺀 것, [`Self::evaluate`]와 같은 여유). 창 밖이거나 이 자세에서 보지
    /// 않는 짝(앉고 떠나는 길)이면 없다.
    fn pair_slack(
        &self,
        pair: Pair,
        po: &Placed,
        pg: Option<&Placed>,
        start: &BTreeMap<Pair, f32>,
    ) -> Option<f32> {
        if let Pair::Own(Contact::Parts(i, j)) = pair
            && self.own.allowed(i, j, po)
        {
            return None;
        }
        let distance = self.pair_distance(pair, po, pg)?;
        if distance >= WINDOW_MM {
            return None;
        }
        let margin = match (start.get(&pair), pair) {
            (Some(first), _) => start_margin(*first),
            (None, Pair::PartObject(_, o) | Pair::AttachedObject(_, o)) => {
                self.rules.object_margin(&self.scene.objects[o])
            }
            (None, _) => self.own_margin(),
        };
        Some(distance - margin)
    }

    /// 장면의 짝마다 거리를 재 `report(짝, 거리, 여유)`에 알린다. `report`는 다음 짝을 볼 남는 거리의 상한을 낸다
    /// (`Some(slack)`: 거리 < slack + 그 짝의 여유인 것만 본다). 처음 상한은 `slack`이다 (로봇 자신에서 이미 찾은 가장
    /// 빠듯한 것: 그보다 빠듯하지 않은 짝은 답이 되지 않는다). 그 짝의 여유를 넘는 거리는 창으로 자른다.
    fn scene_pairs(
        &self,
        po: &Placed,
        pg: &Placed,
        slack: f32,
        report: &mut dyn FnMut(Pair, f32, f32) -> Option<f32>,
    ) {
        let rules = self.rules;
        let mut slack = slack.min(WINDOW_MM);
        let limit = |slack: f32, margin: f32| (slack + margin).min(WINDOW_MM + margin);
        for (o, object) in self.scene.objects.iter().enumerate() {
            let margin = rules.object_margin(object);
            let fingers_touch = rules.touches(&ArmSide::Fingers, object);
            // 팔의 부품 (grip 모형)
            for link in 1..LINKS {
                let window = limit(slack, margin);
                if window <= 0.0 {
                    // 이 물체는 지금 가장 빠듯한 것보다 빠듯할 수 없다 (다음 물체와 붙인 물체는 본다)
                    break;
                }
                if gap(&pg.link_boxes[link], &object.bounds) >= window {
                    continue;
                }
                for &i in &self.grip.by_link[link] {
                    if fingers_touch && self.grip.is_finger(i) {
                        continue;
                    }
                    let window = limit(slack, margin);
                    if gap(&pg.boxes[i], &object.bounds) >= window {
                        continue;
                    }
                    if let Some(distance) = pieces_distance(
                        part_pieces(self.grip, pg, i),
                        &pg.world[i],
                        object_pieces(object),
                        &Pose::IDENTITY,
                        window,
                    ) && let Some(next) = report(Pair::PartObject(i, o), distance, margin)
                    {
                        slack = slack.min(next);
                    }
                }
            }
        }
        let link6 = pg.links[6];
        for (a, attached) in self.scene.attached.iter().enumerate() {
            let arm = ArmSide::Attached(attached.name.clone());
            let own_bounds = attached.bounds.transform_by(&link6);
            let boxes = placed_boxes(&attached.pieces, &link6);
            let pieces = || attached_pieces(attached, &boxes);
            // 다른 물체
            for (o, object) in self.scene.objects.iter().enumerate() {
                if rules.touches(&arm, object) {
                    continue;
                }
                let margin = rules.object_margin(object);
                let window = limit(slack, margin);
                if window <= 0.0 || gap(&own_bounds, &object.bounds) >= window {
                    continue;
                }
                if let Some(distance) = pieces_distance(
                    pieces(),
                    &link6,
                    object_pieces(object),
                    &Pose::IDENTITY,
                    window,
                ) && let Some(next) = report(Pair::AttachedObject(a, o), distance, margin)
                {
                    slack = slack.min(next);
                }
            }
            // 로봇 자신 (링크 0 ~ 5, own 모형): 로봇의 여유
            let margin = self.own_margin();
            for link in 0..6 {
                let window = limit(slack, margin);
                if window <= 0.0 || gap(&po.link_boxes[link], &own_bounds) >= window {
                    continue;
                }
                for &i in &self.own.by_link[link] {
                    let window = limit(slack, margin);
                    if gap(&po.boxes[i], &own_bounds) >= window {
                        continue;
                    }
                    if let Some(distance) = pieces_distance(
                        pieces(),
                        &link6,
                        part_pieces(self.own, po, i),
                        &po.world[i],
                        window,
                    ) && let Some(next) = report(Pair::AttachedPart(a, i), distance, margin)
                    {
                        slack = slack.min(next);
                    }
                }
            }
            // 안전 평면: 닿아도 되는 짝이 아니면 로봇의 여유
            for (k, plane) in self.own.planes.iter().enumerate() {
                if rules.touches_plane(&attached.name, &plane.name) {
                    continue;
                }
                let distance = attached_plane_distance(attached, &link6, plane).max(0.0);
                if distance < limit(slack, margin)
                    && let Some(next) = report(Pair::AttachedPlane(a, k), distance, margin)
                {
                    slack = slack.min(next);
                }
            }
        }
    }

    /// 짝 하나의 거리 (처음부터 여유 안인 짝을 다시 잴 때). 창 밖이면 창.
    fn pair_distance(&self, pair: Pair, po: &Placed, pg: Option<&Placed>) -> Option<f32> {
        let window = WINDOW_MM;
        match pair {
            Pair::Own(Contact::Parts(i, j)) => {
                Some(self.own.part_distance(i, j, po, window).unwrap_or(window))
            }
            Pair::Own(Contact::Plane(i, k)) => {
                Some(self.own.plane_distance(i, &self.own.planes[k], po).max(0.0))
            }
            Pair::PartObject(i, o) => {
                let pg = pg?;
                let object = &self.scene.objects[o];
                Some(
                    pieces_distance(
                        part_pieces(self.grip, pg, i),
                        &pg.world[i],
                        object_pieces(object),
                        &Pose::IDENTITY,
                        window,
                    )
                    .unwrap_or(window),
                )
            }
            Pair::AttachedObject(a, o) => {
                let pg = pg?;
                let attached = &self.scene.attached[a];
                let object = &self.scene.objects[o];
                let boxes = placed_boxes(&attached.pieces, &pg.links[6]);
                Some(
                    pieces_distance(
                        attached_pieces(attached, &boxes),
                        &pg.links[6],
                        object_pieces(object),
                        &Pose::IDENTITY,
                        window,
                    )
                    .unwrap_or(window),
                )
            }
            Pair::AttachedPart(a, i) => {
                let pg = pg?;
                let attached = &self.scene.attached[a];
                let boxes = placed_boxes(&attached.pieces, &pg.links[6]);
                Some(
                    pieces_distance(
                        attached_pieces(attached, &boxes),
                        &pg.links[6],
                        part_pieces(self.own, po, i),
                        &po.world[i],
                        window,
                    )
                    .unwrap_or(window),
                )
            }
            Pair::AttachedPlane(a, k) => {
                let pg = pg?;
                Some(
                    attached_plane_distance(
                        &self.scene.attached[a],
                        &pg.links[6],
                        &self.own.planes[k],
                    )
                    .max(0.0),
                )
            }
        }
    }

    /// 사람이 볼 짝.
    fn describe(&self, tight: &Tight) -> Clearance {
        let (arm, other) = match tight.pair {
            None => (String::new(), String::new()),
            Some(Pair::Own(contact)) => self.own.pair_names(&contact),
            Some(Pair::PartObject(i, o)) => (
                self.grip.parts[i].name.clone(),
                self.scene.objects[o].name.clone(),
            ),
            Some(Pair::AttachedObject(a, o)) => (
                self.scene.attached[a].name.clone(),
                self.scene.objects[o].name.clone(),
            ),
            Some(Pair::AttachedPart(a, i)) => (
                self.scene.attached[a].name.clone(),
                self.own.parts[i].name.clone(),
            ),
            Some(Pair::AttachedPlane(a, k)) => (
                self.scene.attached[a].name.clone(),
                self.own.planes[k].name.clone(),
            ),
        };
        let what = match tight.pair {
            None => String::new(),
            Some(Pair::Own(contact)) => self.own.describe(&crate::Nearest {
                distance: tight.distance,
                contact: Some(contact),
            }),
            Some(_) => format!("{arm} ↔ {other}"),
        };
        Clearance {
            slack: tight.slack,
            distance: tight.distance,
            what,
            arm,
            other,
            margin: tight.margin,
        }
    }
}

/// 부품의 조각과 그 상자 (모형의 부품 번호, 그 자세의 베이스 좌표계).
fn part_pieces<'a>(
    model: &'a Model,
    placed: &'a Placed,
    i: usize,
) -> impl Iterator<Item = (&'a ConvexPolyhedron, &'a Aabb)> + Clone {
    let part = &model.parts[i];
    part.pieces
        .iter()
        .map(|p| &p.shape)
        .zip(placed.piece_boxes(part, i))
}

/// 물체의 조각과 그 상자 (베이스 좌표계).
fn object_pieces(object: &Object) -> impl Iterator<Item = (&ConvexPolyhedron, &Aabb)> + Clone {
    object
        .pieces
        .iter()
        .map(|(shape, _)| shape)
        .zip(&object.boxes)
}

/// 붙인 물체의 조각과 그 상자 (`boxes`: [`placed_boxes`]로 링크 6의 자리에 옮긴 것).
fn attached_pieces<'a>(
    attached: &'a Attached,
    boxes: &'a [Aabb],
) -> impl Iterator<Item = (&'a ConvexPolyhedron, &'a Aabb)> + Clone {
    attached.pieces.iter().map(|(shape, _)| shape).zip(boxes)
}

/// 조각마다 상자를 `pose`로 옮긴 것.
fn placed_boxes(pieces: &Pieces, pose: &Pose) -> Vec<Aabb> {
    pieces
        .iter()
        .map(|(_, aabb)| aabb.transform_by(pose))
        .collect()
}

/// 볼록 조각 둘 묶음 사이에서 `window` [mm]보다 가까운 거리. 겹치면 0. 조각마다 묻는다 (0041: 묶음으로 한 번에 물으면
/// 거의 닿은 자리에서 가장 가까운 조각을 놓친다). 조각의 상자는 각각 `pose_a`, `pose_b`로 옮겨 둔 것이다.
fn pieces_distance<'a, 'b>(
    a: impl Iterator<Item = (&'a ConvexPolyhedron, &'a Aabb)>,
    pose_a: &Pose,
    b: impl Iterator<Item = (&'b ConvexPolyhedron, &'b Aabb)> + Clone,
    pose_b: &Pose,
    window: f32,
) -> Option<f32> {
    let mut best = window;
    let mut found = false;
    for (shape_a, box_a) in a {
        for (shape_b, box_b) in b.clone() {
            if gap(box_a, box_b) >= best {
                continue;
            }
            count!(gjk);
            let distance = match query::closest_points(pose_a, shape_a, pose_b, shape_b, best) {
                // 볼록 다면체끼리는 늘 된다. 안 되면 겹친 것으로 본다 (안전한 쪽)
                Ok(ClosestPoints::Intersecting) | Err(_) => return Some(0.0),
                Ok(ClosestPoints::WithinMargin(p1, p2)) => (p1 - p2).length(),
                Ok(ClosestPoints::Disjoint) => continue,
            };
            if distance < best {
                best = distance;
                found = true;
            }
        }
    }
    found.then_some(best)
}

/// 붙인 물체가 평면에서 팔 쪽으로 떨어진 거리 [mm] (넘었으면 0 이하).
fn attached_plane_distance(attached: &Attached, link6: &Pose, plane: &Plane) -> f32 {
    attached
        .points
        .iter()
        .map(|p| plane.normal.dot(*link6 * *p) - plane.offset)
        .fold(f32::INFINITY, f32::min)
}

impl Model {
    /// 한 자세의 빠듯함: 로봇 자신·책상·벽(로봇 설정의 여유)과 장면의 물체(물체마다 여유) 가운데 남는 거리가 가장
    /// 작은 것. `window` [mm] 밖은 창으로 본다. 물체와도 이 모형의 손가락으로 본다 ([`SceneCheck`]의 `grip` =
    /// `own`).
    pub fn clearance(&self, q: &[f64; 6], scene: &Scene, window: f32) -> Clearance {
        let rules = Rules::default();
        SceneCheck {
            own: self,
            grip: self,
            scene,
            rules: &rules,
        }
        .clearance(q, window)
    }

    /// 관절 공간의 곧은 길을 장면과 같이 검사한다 ([`SceneCheck::path`], 이 모형 하나로). 막히면 막힌 자리의
    /// 결과를 `Err`로 낸다.
    pub fn check_path(
        &self,
        from: &[f64; 6],
        to: &[f64; 6],
        scene: &Scene,
    ) -> Result<PathReport, Box<PathReport>> {
        let rules = Rules::default();
        SceneCheck {
            own: self,
            grip: self,
            scene,
            rules: &rules,
        }
        .path(from, to)
    }

    /// 관절이 1 rad 돌 때 팔의 점이 움직이는 거리의 상한 [mm] (관절마다). 길 찾기가 관절 공간의 거리를 팔이
    /// 움직이는 거리로 재는 데 쓴다.
    pub fn reach(&self) -> [f32; 6] {
        self.reach
    }

    /// [`Model::reach`]에 도구에 붙인 물체를 넣은 것: 링크 6 원점에서 `radius` [mm] 안인 점이 관절마다 1 rad에
    /// 움직이는 거리의 상한도 덮는다 (관절 원점에서 링크 6 원점까지 사이 관절 원점의 길이 합 + `radius`).
    pub(crate) fn reach_with_tool(&self, radius: f32) -> [f32; 6] {
        std::array::from_fn(|k| {
            let chain: f32 = ((k + 1)..6).map(|m| self.origins[m].length()).sum();
            self.reach[k].max(chain + radius)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(center: [f32; 3], half: f32) -> Vec<Vector> {
        let mut points = Vec::new();
        for x in [-half, half] {
            for y in [-half, half] {
                for z in [-half, half] {
                    points.push(Vector::new(center[0] + x, center[1] + y, center[2] + z));
                }
            }
        }
        points
    }

    #[test]
    fn a_scene_file_reads_objects_with_their_margins() {
        let dir = std::env::temp_dir().join(format!("horibot-scene-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("scene.json");
        let piece: Vec<[f64; 3]> = cube([100.0, 0.0, 50.0], 10.0)
            .iter()
            .map(|p| [f64::from(p.x), f64::from(p.y), f64::from(p.z)])
            .collect();
        let text = serde_json::json!({
            "name": "시험",
            "objects": [{"name": "상자", "margin_mm": 4.0, "pieces": [piece]}],
        });
        fs::write(&path, text.to_string()).unwrap();
        let scene = Scene::load(&path).unwrap();
        assert_eq!(scene.objects.len(), 1);
        assert_eq!(scene.objects[0].name, "상자");
        assert_eq!(scene.objects[0].margin, 4.0);
        assert!((scene.objects[0].bounds.mins.x - 90.0).abs() < 1e-4);
        fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn an_object_without_pieces_is_refused() {
        let mut scene = Scene::default();
        assert!(scene.add("빈 것", 1.0, &[]).is_err());
        assert!(scene.add("상자", 1.0, &[cube([0.0; 3], 1.0)]).is_ok());
    }

    use std::sync::Arc;

    use horibot_kinematics::Kinematics;

    use crate::{CollisionSettings, Fingers, PartSpec, SafetyPlane, Slide};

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

    fn part(name: &str, group: &str, link: usize, center: [f32; 3], half: f32) -> PartSpec {
        PartSpec {
            name: name.to_owned(),
            group: group.to_owned(),
            frame: String::new(),
            link,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [0.0; 3],
            pieces: Arc::new(vec![cube(center, half)]),
            sweep: None,
        }
    }

    /// 손(링크 6 원점의 반 15 mm 상자)과, 링크 6 좌표계 +x로 열리는 손가락(폭 0에 x 20 mm, 다 벌리면 30 mm 더),
    /// 베이스의 받침, 책상 평면 z = 0. 여유 3 mm.
    fn gripper_arm() -> Model {
        let finger = part("그리퍼/손가락 1", "그리퍼", 6, [0.0; 3], 2.0);
        let pieces = finger.pieces.clone();
        let mut finger = finger;
        finger.translation_mm = [20.0, 0.0, 0.0];
        let settings = CollisionSettings {
            margin_mm: 3.0,
            planes: vec![SafetyPlane {
                name: "책상".to_owned(),
                normal: [0.0, 0.0, 1.0],
                offset_mm: -1000.0,
            }],
            rest_contact: None,
        };
        let mut model = Model::new(
            &arm(),
            vec![
                part("손/손", "손", 6, [0.0; 3], 15.0),
                finger,
                part("베이스/받침", "베이스", 0, [0.0, 0.0, -1000.0], 1.0),
            ],
            &settings,
            None,
        )
        .expect("모델");
        model.slides = vec![Slide {
            part: 1,
            pieces,
            rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation_mm: [20.0, 0.0, 0.0],
            per_mm: [1.0, 0.0, 0.0],
            max: 30.0,
        }];
        model
    }

    const Q0: [f64; 6] = [0.0, 0.5, 1.2, 0.0, 0.0, 0.0];

    /// 링크 6 좌표계의 점 → 베이스 좌표계 [mm] (`q`에서).
    fn at_link6(model: &Model, q: &[f64; 6], p: [f64; 3]) -> [f64; 3] {
        let (r, t) = model.link_pose(q, 6);
        std::array::from_fn(|i| r[i][0] * p[0] + r[i][1] * p[1] + r[i][2] * p[2] + t[i])
    }

    /// 링크 6 좌표계의 `center`에 반 `half` mm 상자 (베이스 좌표계의 조각).
    fn box_at(model: &Model, q: &[f64; 6], center: [f64; 3], half: f64) -> Vec<Vec<[f64; 3]>> {
        let mut corners = Vec::new();
        for x in [-half, half] {
            for y in [-half, half] {
                for z in [-half, half] {
                    corners.push(at_link6(
                        model,
                        q,
                        [center[0] + x, center[1] + y, center[2] + z],
                    ));
                }
            }
        }
        vec![corners]
    }

    fn check<'a>(
        own: &'a Model,
        grip: &'a Model,
        scene: &'a Scene,
        rules: &'a Rules,
    ) -> SceneCheck<'a> {
        SceneCheck {
            own,
            grip,
            scene,
            rules,
        }
    }

    /// 끝 자세를 먼저 보는 검사([`SceneCheck::passes`])는 길 검사와 늘 같은 답이다: 지나는 길, 끝이 막힌 길, 끝은
    /// 비었는데 가운데가 막힌 길, 처음부터 여유 안에서 떠나는 길.
    #[test]
    fn passing_gives_the_same_answer_as_the_path_check() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let mut scene = Scene::default();
        for (name, center) in [
            ("앞", [70.0, 0.0, 0.0]),
            ("옆", [0.0, 70.0, 0.0]),
            ("위", [0.0, 0.0, 70.0]),
        ] {
            scene
                .add_object(name, None, 2.0, &box_at(&base, &Q0, center, 12.0))
                .unwrap();
        }
        let none = Rules::default();
        let probe = check(&own, &grip, &scene, &none);
        // 정한 수열 (SplitMix64)
        let mut state = 7u64;
        let mut unit = || {
            state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            (z ^ (z >> 31)) as f64 / u64::MAX as f64
        };
        let spread = [0.4, 0.3, 0.3, 0.8, 0.8, 0.8];
        let (mut free, mut end_blocked, mut middle_blocked) = (0, 0, 0);
        for _ in 0..400 {
            let from: [f64; 6] = std::array::from_fn(|k| Q0[k] + spread[k] * (unit() - 0.5));
            let to: [f64; 6] = std::array::from_fn(|k| Q0[k] + spread[k] * 2.0 * (unit() - 0.5));
            let walked = probe.path(&from, &to).is_ok();
            assert_eq!(probe.passes(&from, &to), walked, "{from:?} → {to:?}");
            if walked {
                free += 1;
            } else if probe.clearance(&to, WINDOW_MM).slack < 0.0 {
                end_blocked += 1;
            } else {
                middle_blocked += 1;
            }
        }
        assert!(
            free > 20 && end_blocked > 20 && middle_blocked > 5,
            "갈래마다 시험이 된다: 지남 {free}, 끝 막힘 {end_blocked}, 가운데만 막힘 {middle_blocked}"
        );
        // 처음부터 여유 안인 짝이 있는 시작: 멀어지는 길은 지나고, 다가가는 길은 막힌다
        let near = (1..400)
            .map(|k| {
                let mut q = Q0;
                q[0] += f64::from(k) * 1e-3;
                q
            })
            .find(|q| {
                let here = probe.clearance(q, WINDOW_MM);
                here.slack < 0.0 && here.distance > 0.5
            });
        let near = near.expect("여유 안의 시작 자세");
        let away = [near[0] + 0.5, Q0[1], Q0[2], Q0[3], Q0[4], Q0[5]];
        let (back, onward) = (probe.passes(&near, &Q0), probe.passes(&near, &away));
        assert_eq!(back, probe.path(&near, &Q0).is_ok());
        assert_eq!(onward, probe.path(&near, &away).is_ok());
        assert_ne!(back, onward, "한쪽은 지나고 한쪽은 막혀야 시험이 된다");
    }

    /// 물체와는 그 길의 손가락 폭으로, 로봇 자신은 쓸고 간 손가락으로 본다. 손가락과 닿아도 되는 물체는 보지 않는다.
    #[test]
    fn fingers_are_checked_at_the_width_of_the_move_and_may_touch_a_named_object() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let closed = base.with_fingers(Fingers::At(0.0)).unwrap();
        let open = base.with_fingers(Fingers::Between(0.0, 30.0)).unwrap();
        // 손가락이 다 벌리면 닿는 자리 (링크 6의 x 45 mm)에 블록
        let mut scene = Scene::default();
        scene
            .add_object(
                "블록",
                Some("탑"),
                2.0,
                &box_at(&base, &Q0, [45.0, 0.0, 0.0], 3.0),
            )
            .unwrap();
        let none = Rules::default();
        let shut = check(&own, &closed, &scene, &none).clearance(&Q0, WINDOW_MM);
        assert!(shut.slack > 0.0, "닫은 손가락은 닿지 않는다: {shut:?}");
        let wide = check(&own, &open, &scene, &none).clearance(&Q0, WINDOW_MM);
        assert!(wide.slack < 0.0 && wide.arm.contains("손가락"), "{wide:?}");
        assert_eq!(wide.other, "블록");
        // 묶음 이름으로 손가락과 닿아도 된다
        let touch = Rules {
            touch: vec![(ArmSide::Fingers, OtherSide::Object("탑".to_owned()))],
            margins: Vec::new(),
        };
        let allowed = check(&own, &open, &scene, &touch).clearance(&Q0, WINDOW_MM);
        assert!(allowed.slack > 0.0, "{allowed:?}");
    }

    /// 묶음 이름으로 그 이동의 여유를 바꾼다.
    #[test]
    fn a_margin_override_by_group_changes_the_slack() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        // 손(반 15 mm) 아래 4 mm에 블록 (링크 6의 -z쪽: 손의 아래)
        let mut scene = Scene::default();
        scene
            .add_object(
                "블록",
                Some("탑"),
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -24.0], 5.0),
            )
            .unwrap();
        let none = Rules::default();
        let near = check(&own, &grip, &scene, &none).clearance(&Q0, WINDOW_MM);
        assert!((near.distance - 4.0).abs() < 0.1, "{near:?}");
        assert!(near.slack < 0.0 && near.margin == 5.0);
        let loose = Rules {
            touch: Vec::new(),
            margins: vec![("탑".to_owned(), 1.0)],
        };
        let ok = check(&own, &grip, &scene, &loose).clearance(&Q0, WINDOW_MM);
        assert!((ok.slack - 3.0).abs() < 0.1, "{ok:?}");
    }

    /// 붙인 물체는 다른 물체, 로봇 자신(링크 6 밖), 책상과 견주고, 닿아도 되는 짝은 보지 않는다.
    #[test]
    fn an_attached_object_is_checked_against_objects_the_robot_and_the_table() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let mut scene = Scene::default();
        // 손 아래(링크 6의 -z)에 붙인 블록 (반 10 mm, 가운데 -30 mm)
        let held: Vec<Vec<[f64; 3]>> = vec![
            cube([0.0, 0.0, -30.0], 10.0)
                .iter()
                .map(|p| [f64::from(p.x), f64::from(p.y), f64::from(p.z)])
                .collect(),
        ];
        scene.attach("집은 블록", None, 2.0, &held).unwrap();
        // 붙인 블록 아래 2 mm에 다른 블록 (여유 5 mm)
        scene
            .add_object(
                "탑 블록",
                Some("탑"),
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -47.0], 5.0),
            )
            .unwrap();
        let none = Rules::default();
        let near = check(&own, &grip, &scene, &none).clearance(&Q0, WINDOW_MM);
        assert_eq!(
            (near.arm.as_str(), near.other.as_str()),
            ("집은 블록", "탑 블록")
        );
        assert!((near.distance - 2.0).abs() < 0.1, "{near:?}");
        let put = Rules {
            touch: vec![(
                ArmSide::Attached("집은 블록".to_owned()),
                OtherSide::Object("탑".to_owned()),
            )],
            margins: Vec::new(),
        };
        let ok = check(&own, &grip, &scene, &put).clearance(&Q0, WINDOW_MM);
        assert!(ok.slack > 0.0, "{ok:?}");
        // 책상을 붙인 블록 바로 아래로 옮기면 책상과 견준다: 닿아도 되는 짝이면 보지 않는다
        let bottom = at_link6(&base, &Q0, [0.0, 0.0, -40.0])[2];
        let mut low = base.clone();
        low.planes[0].offset = (bottom - 1.0) as f32;
        let own_low = low.with_fingers(Fingers::Swept).unwrap();
        let grip_low = low.with_fingers(Fingers::At(0.0)).unwrap();
        let alone = Scene {
            attached: scene.attached.clone(),
            ..Scene::default()
        };
        let table = check(&own_low, &grip_low, &alone, &none).clearance(&Q0, WINDOW_MM);
        assert_eq!(table.other, "책상", "{table:?}");
        assert!(table.slack < 0.0);
        let rest = Rules {
            touch: vec![(
                ArmSide::Attached("집은 블록".to_owned()),
                OtherSide::Plane("책상".to_owned()),
            )],
            margins: Vec::new(),
        };
        let ok = check(&own_low, &grip_low, &alone, &rest).clearance(&Q0, WINDOW_MM);
        assert!(ok.slack > 0.0 || ok.arm != "집은 블록", "{ok:?}");
    }

    /// 처음부터 여유 안인 짝: 멀어지는 길은 지나고 다가가는 길은 막힌다. 겹친 채 시작하면 막힌다.
    #[test]
    fn a_pair_inside_the_margin_at_the_start_may_only_move_away() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let mut scene = Scene::default();
        // 손 아래 2 mm에 블록 (여유 5 mm)
        scene
            .add_object(
                "블록",
                None,
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -22.0], 5.0),
            )
            .unwrap();
        let none = Rules::default();
        let probe = check(&own, &grip, &scene, &none);
        let here = probe.clearance(&Q0, WINDOW_MM).distance;
        assert!((here - 2.0).abs() < 0.1, "{here}");
        // J2를 조금 돌려 손이 블록에서 멀어지는 쪽과 다가가는 쪽을 찾는다
        let moved = |d: f64| {
            let mut q = Q0;
            q[1] += d;
            q
        };
        let (away, toward) = if probe.clearance(&moved(0.02), WINDOW_MM).distance > here {
            (moved(0.05), moved(-0.05))
        } else {
            (moved(-0.05), moved(0.05))
        };
        assert!(probe.path(&Q0, &away).is_ok(), "멀어지는 길");
        let blocked = probe.path(&Q0, &toward).unwrap_err();
        assert_eq!(blocked.tightest.other, "블록");
        // 겹친 채 시작하면 멀어져도 막힌다
        let mut inside = Scene::default();
        inside
            .add_object(
                "겹친 블록",
                None,
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -18.0], 5.0),
            )
            .unwrap();
        let overlap = check(&own, &grip, &inside, &none);
        assert!(overlap.path(&Q0, &away).is_err());
    }

    /// 여러 토막의 길: 처음부터 여유 안인 짝은 길의 시작에서 한 번만 정한다. 토막마다 셈 흔들림 몫 안으로 조금씩
    /// 다가가는 길도 모으면 막히고, 막힌 자세와 길의 어디를 낸다.
    #[test]
    fn a_polyline_takes_the_start_pairs_once_for_the_whole_path() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let mut scene = Scene::default();
        // 손 아래 2 mm에 블록 (여유 5 mm)
        scene
            .add_object(
                "블록",
                None,
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -22.0], 5.0),
            )
            .unwrap();
        let none = Rules::default();
        let probe = check(&own, &grip, &scene, &none);
        let distance = |q: &[f64; 6]| f64::from(probe.clearance(q, WINDOW_MM).distance);
        let moved = |d: f64| {
            let mut q = Q0;
            q[1] += d;
            q
        };
        // J2가 다가가는 쪽과 1 rad에 줄어드는 거리
        let toward = if distance(&moved(1e-3)) < distance(&Q0) {
            1.0
        } else {
            -1.0
        };
        let per_rad = (distance(&Q0) - distance(&moved(toward * 1e-3))) / 1e-3;
        assert!(per_rad > 10.0, "{per_rad}");
        // 토막마다 0.03 mm씩 다가간다 (셈 흔들림 몫 0.05 mm 안), 열 토막
        let step = toward * 0.03 / per_rad;
        let points: Vec<[f64; 6]> = (1..=10).map(|k| moved(step * f64::from(k))).collect();
        let mut from = Q0;
        for to in &points {
            assert!(probe.path(&from, to).is_ok(), "토막 하나는 지난다");
            from = *to;
        }
        let blocked = probe.polyline(&Q0, &points).unwrap_err();
        assert_eq!(blocked.tightest.other, "블록");
        assert!(blocked.at > 0.0 && blocked.at <= 1.0, "{blocked:?}");
        // 막힌 자세는 길 위다 (J2만 움직였다)
        assert!(
            (blocked.q[1] - Q0[1]) * toward > 0.0 && blocked.q[0] == Q0[0],
            "{blocked:?}"
        );
        // 멀어지는 여러 토막은 지난다
        let away: Vec<[f64; 6]> = (1..=10).map(|k| moved(-step * f64::from(k))).collect();
        let ok = probe.polyline(&Q0, &away).unwrap();
        assert!(ok.samples >= 2 && ok.at == 0.0, "{ok:?}");
        // 자세 하나(움직이지 않는 길)도 본다
        let still = probe.polyline(&Q0, &[]).unwrap();
        assert_eq!((still.samples, still.q), (1, Q0));
    }

    /// J2만 `d` rad 돌린 자세.
    fn j2(d: f64) -> [f64; 6] {
        let mut q = Q0;
        q[1] += d;
        q
    }

    /// 손이 그 블록에 다가가는 J2의 쪽(±1)과 1 rad에 줄어드는 거리 [mm].
    fn approach(probe: &SceneCheck<'_>) -> (f64, f64) {
        let distance = |q: &[f64; 6]| f64::from(probe.clearance(q, WINDOW_MM).distance);
        let toward = if distance(&j2(1e-3)) < distance(&Q0) {
            1.0
        } else {
            -1.0
        };
        let per_rad = (distance(&Q0) - distance(&j2(toward * 1e-3))) / 1e-3;
        assert!(per_rad > 10.0, "{per_rad}");
        (toward, per_rad)
    }

    /// 여유를 0으로 준 물체도 겹치면 막힌다 (여유의 바닥): 물체의 여유도, 이동의 여유 바꾸기도.
    #[test]
    fn an_overlap_is_blocked_even_with_a_zero_margin() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let none = Rules::default();
        // 손(반 15 mm) 아래 2 mm에 블록
        let block = box_at(&base, &Q0, [0.0, 0.0, -22.0], 5.0);
        let mut zero = Scene::default();
        zero.add_object("블록", Some("탑"), 0.0, &block).unwrap();
        let probe = check(&own, &grip, &zero, &none);
        let (toward, per_rad) = approach(&probe);
        // 1 mm 파고드는 자세
        let inside = j2(toward * 3.0 / per_rad);
        let here = probe.clearance(&inside, WINDOW_MM);
        assert!(here.distance == 0.0 && here.slack < 0.0, "{here:?}");
        let blocked = probe.path(&Q0, &inside).unwrap_err();
        assert_eq!(blocked.tightest.other, "블록");
        // 여유 5 mm인 블록에 이 이동만 여유 0을 줘도 같다
        let mut five = Scene::default();
        five.add_object("블록", Some("탑"), 5.0, &block).unwrap();
        let loose = Rules {
            touch: Vec::new(),
            margins: vec![("탑".to_owned(), 0.0)],
        };
        let probe = check(&own, &grip, &five, &loose);
        assert!(probe.path(&Q0, &inside).is_err());
        // 닿지 않는 길은 지난다 (여유 0이면 1 mm까지 다가가도 된다)
        assert!(probe.path(&Q0, &j2(toward * 1.0 / per_rad)).is_ok());
    }

    /// 처음부터 셈 흔들림 몫(0.05 mm) 안에 있던 짝도 겹치는 길은 막힌다. 멀어지는 길은 지난다.
    #[test]
    fn a_pair_starting_within_the_slip_may_not_overlap() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let none = Rules::default();
        // 손(반 15 mm) 아래 0.03 mm에 블록 (여유 5 mm)
        let mut scene = Scene::default();
        scene
            .add_object(
                "블록",
                None,
                5.0,
                &box_at(&base, &Q0, [0.0, 0.0, -20.03], 5.0),
            )
            .unwrap();
        let probe = check(&own, &grip, &scene, &none);
        let first = probe.clearance(&Q0, WINDOW_MM).distance;
        assert!(first > 0.0 && first < 0.05, "{first}");
        let distance = |q: &[f64; 6]| f64::from(probe.clearance(q, WINDOW_MM).distance);
        let toward = if distance(&j2(1e-3)) < distance(&Q0) {
            1.0
        } else {
            -1.0
        };
        let blocked = probe.path(&Q0, &j2(toward * 0.02)).unwrap_err();
        assert_eq!(blocked.tightest.other, "블록");
        assert!(probe.path(&Q0, &j2(-toward * 0.02)).is_ok());
    }

    /// 붙인 물체가 손보다 멀리 나가면 길의 걸음 상한에 넣는다: 작은 관절 걸음에서 붙인 물체의 점이 움직인 거리 ≤
    /// 걸음 상한 × |Δq|. 팔 부품만의 상한으로는 넘는다.
    #[test]
    fn the_step_bound_covers_an_attached_object_beyond_the_hand() {
        let base = gripper_arm();
        let own = base.with_fingers(Fingers::Swept).unwrap();
        let grip = base.with_fingers(Fingers::At(0.0)).unwrap();
        let none = Rules::default();
        // 링크 6의 +x 300 mm에 붙인 막대 끝 (반 10 mm)
        let far: Vec<Vec<[f64; 3]>> = vec![
            cube([300.0, 0.0, 0.0], 10.0)
                .iter()
                .map(|p| [f64::from(p.x), f64::from(p.y), f64::from(p.z)])
                .collect(),
        ];
        let mut scene = Scene::default();
        scene.attach("긴 막대", None, 2.0, &far).unwrap();
        let probe = check(&own, &grip, &scene, &none);
        let reach = probe.reach();
        let corner = [310.0, 10.0, 10.0];
        let mut beyond_arm = false;
        for k in 0..6 {
            let mut q = Q0;
            q[k] += 0.01;
            let (a, b) = (at_link6(&base, &Q0, corner), at_link6(&base, &q, corner));
            let moved = (0..3).map(|i| (b[i] - a[i]).powi(2)).sum::<f64>().sqrt();
            assert!(
                moved <= f64::from(reach[k]) * 0.01 + 1e-3,
                "관절 {}: {moved} > {}",
                k + 1,
                f64::from(reach[k]) * 0.01
            );
            beyond_arm |= moved > f64::from(own.reach()[k]) * 0.01 + 1e-3;
        }
        assert!(beyond_arm, "팔 부품만의 상한으로는 붙인 물체를 덮지 못한다");
        // 붙인 것이 없으면 팔의 상한 그대로다
        let empty = Scene::default();
        assert_eq!(check(&own, &grip, &empty, &none).reach(), own.reach());
    }
}
