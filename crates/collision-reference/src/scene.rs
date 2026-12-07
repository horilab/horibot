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

use crate::{Contact, LINKS, MIN_STEP_MM, Model, Placed, Plane, Visit, WINDOW_MM, bounds, gap};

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
        let tight = self.evaluate(q, window, &BTreeMap::new());
        self.describe(&tight)
    }

    /// 관절 공간의 곧은 길을 검사한다 ([`SceneCheck::polyline`]의 토막 하나). 막히면 막힌 자리의 결과를 `Err`로
    /// 낸다.
    pub fn path(&self, from: &[f64; 6], to: &[f64; 6]) -> Result<PathReport, Box<PathReport>> {
        self.polyline(from, &[*to])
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
                    let (a, b) = (&corners[segment], &corners[segment + 1]);
                    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * s)
                }
            };
            let here = self.evaluate(&q, WINDOW_MM, &start);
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
    /// 원점에서 가장 먼 꼭짓점의 거리로 넣는다.
    fn reach(&self) -> [f32; 6] {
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
        self.scene_pairs(&po, &pg, &mut |pair, distance, pair_margin| {
            if distance > 0.0 && distance < pair_margin {
                out.insert(pair, distance);
            }
            // 여유 안의 짝을 모두 본다
            Some(0.0)
        });
        out
    }

    /// 가장 빠듯한 짝. 처음부터 여유 안인 짝(`start`)은 그 거리를 여유로 본다.
    fn evaluate(&self, q: &[f64; 6], window: f32, start: &BTreeMap<Pair, f32>) -> Tight {
        let own = self.own;
        let own_margin = self.own_margin();
        let po = own.place(q);
        let mut best = Tight {
            slack: window - own_margin,
            distance: window,
            margin: own_margin,
            pair: None,
        };
        // 로봇 자신·책상·벽: 처음부터 여유 안인 짝은 아래에서 따로 본다
        let mut limit = window;
        own.visit(&po, window, |distance, contact| {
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
        let pg = if self.scene.is_empty() {
            None
        } else {
            Some(self.grip.place(q))
        };
        if let Some(pg) = &pg {
            self.scene_pairs(&po, pg, &mut |pair, distance, margin| {
                if !start.contains_key(&pair) {
                    best.offer(pair, distance, margin);
                }
                // 다음 짝은 지금 가장 빠듯한 것보다 빠듯할 때만 본다 (그 짝의 여유를 더한 거리 안)
                Some(best.slack)
            });
        }
        // 처음부터 여유 안인 짝: 거리가 시작보다 줄지 않아야 한다
        for (pair, first) in start {
            if let Some(distance) = self.pair_distance(*pair, &po, pg.as_ref()) {
                best.offer(*pair, distance, start_margin(*first));
            }
        }
        best
    }

    /// 장면의 짝마다 거리를 재 `report(짝, 거리, 여유)`에 알린다. `report`는 다음 짝을 볼 남는 거리의 상한을 낸다
    /// (`Some(slack)`: 거리 < slack + 그 짝의 여유인 것만 본다). 그 짝의 여유를 넘는 거리는 창으로 자른다.
    fn scene_pairs(
        &self,
        po: &Placed,
        pg: &Placed,
        report: &mut dyn FnMut(Pair, f32, f32) -> Option<f32>,
    ) {
        let rules = self.rules;
        let mut slack = WINDOW_MM;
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
                        part_pieces(self.grip, i),
                        &pg.world[i],
                        object_pieces(&object.pieces),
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
            let pieces = || object_pieces(&attached.pieces);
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
                    object_pieces(&object.pieces),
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
                        part_pieces(self.own, i),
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
                        part_pieces(self.grip, i),
                        &pg.world[i],
                        object_pieces(&object.pieces),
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
                Some(
                    pieces_distance(
                        object_pieces(&attached.pieces),
                        &pg.links[6],
                        object_pieces(&object.pieces),
                        &Pose::IDENTITY,
                        window,
                    )
                    .unwrap_or(window),
                )
            }
            Pair::AttachedPart(a, i) => {
                let pg = pg?;
                let attached = &self.scene.attached[a];
                Some(
                    pieces_distance(
                        object_pieces(&attached.pieces),
                        &pg.links[6],
                        part_pieces(self.own, i),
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

/// 부품의 조각 (모형의 부품 번호).
fn part_pieces(model: &Model, i: usize) -> impl Iterator<Item = (&ConvexPolyhedron, Aabb)> + Clone {
    model.parts[i]
        .pieces
        .iter()
        .map(|p| (&p.shape, p.local_box))
}

/// 물체의 조각.
fn object_pieces(pieces: &Pieces) -> impl Iterator<Item = (&ConvexPolyhedron, Aabb)> + Clone {
    pieces.iter().map(|(shape, aabb)| (shape, *aabb))
}

/// 볼록 조각 둘 묶음 사이에서 `window` [mm]보다 가까운 거리. 겹치면 0. 조각마다 묻는다 (0041: 묶음으로 한 번에 물으면
/// 거의 닿은 자리에서 가장 가까운 조각을 놓친다).
fn pieces_distance<'a, 'b>(
    a: impl Iterator<Item = (&'a ConvexPolyhedron, Aabb)>,
    pose_a: &Pose,
    b: impl Iterator<Item = (&'b ConvexPolyhedron, Aabb)> + Clone,
    pose_b: &Pose,
    window: f32,
) -> Option<f32> {
    let boxes_b: Vec<(&ConvexPolyhedron, Aabb)> = b
        .map(|(shape, aabb)| (shape, aabb.transform_by(pose_b)))
        .collect();
    let mut best = window;
    let mut found = false;
    for (shape_a, local_a) in a {
        let box_a = local_a.transform_by(pose_a);
        for (shape_b, box_b) in &boxes_b {
            if gap(&box_a, box_b) >= best {
                continue;
            }
            let distance = match query::closest_points(pose_a, shape_a, pose_b, *shape_b, best) {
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
