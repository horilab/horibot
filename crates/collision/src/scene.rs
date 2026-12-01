//! 장면: 책상 위의 바깥 물체 (docs/decisions/0046-software-foundation.md의 5, 7).
//!
//! 물체는 이름 붙은 볼록 조각의 묶음이고 베이스 좌표계 [mm]에 놓인다. 물체마다 여유가 있다. 팔(링크 1 ~ 6과
//! 도구)과 물체 사이를 로봇 자신·책상·벽과 같은 볼록 조각과 질문으로 본다. 컨트롤러는 장면을 쓰지 않는다: 장면은
//! 로봇 모듈과 PC의 도구(순서 파일의 길 찾기)가 쥔다 (0023의 1).
//!
//! 장면 파일(JSON)은 설계 코드가 쓴다:
//! `{"name": …, "objects": [{"name": …, "margin_mm": 5.0, "pieces": [[[x, y, z], …], …]}]}`.

use std::fs;
use std::path::Path;

use parry3d::bounding_volume::Aabb;
use parry3d::math::{Pose, Vector};
use parry3d::query::{self, ClosestPoints};
use parry3d::shape::ConvexPolyhedron;
use serde::Deserialize;

use crate::{LINKS, MIN_STEP_MM, Model, Nearest, Placed, WINDOW_MM, bounds, gap};

/// 장면의 물체 하나: 볼록 조각들 (베이스 좌표계).
#[derive(Clone)]
pub struct Object {
    pub name: String,
    /// 이 물체와 팔 사이에 둘 여유 [mm]
    pub margin: f32,
    pieces: Vec<(ConvexPolyhedron, Aabb)>,
    bounds: Aabb,
}

/// 장면: 물체 목록.
#[derive(Default)]
pub struct Scene {
    pub name: String,
    pub objects: Vec<Object>,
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

impl Scene {
    /// 장면 파일을 읽는다.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        let file: SceneFile =
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut scene = Scene {
            name: file.name,
            objects: Vec::new(),
        };
        for object in file.objects {
            let pieces: Vec<Vec<Vector>> = object
                .pieces
                .iter()
                .map(|piece| {
                    piece
                        .iter()
                        .map(|p| Vector::new(p[0] as f32, p[1] as f32, p[2] as f32))
                        .collect()
                })
                .collect();
            scene.add(&object.name, object.margin_mm as f32, &pieces)?;
        }
        Ok(scene)
    }

    /// 물체를 더한다 (조각마다 꼭짓점, 베이스 좌표계 mm).
    pub fn add(&mut self, name: &str, margin: f32, pieces: &[Vec<Vector>]) -> Result<(), String> {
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
        self.objects.push(Object {
            name: name.to_owned(),
            margin,
            pieces: built,
            bounds: bounds(&all),
        });
        Ok(())
    }

    pub fn is_empty(&self) -> bool {
        self.objects.is_empty()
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
        }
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
}

/// 길(관절 공간의 곧은 길) 검사의 결과.
#[derive(Debug, Clone, PartialEq)]
pub struct PathReport {
    /// 검사한 자세 수
    pub samples: usize,
    /// 길에서 가장 빠듯했던 것
    pub tightest: Clearance,
    /// 그 자리 (길의 몫, 0은 시작)
    pub at: f64,
}

impl Model {
    /// 한 자세의 빠듯함: 로봇 자신·책상·벽(로봇 설정의 여유)과 장면의 물체(물체마다 여유) 가운데 남는 거리가 가장
    /// 작은 것. `window` [mm] 밖은 창으로 본다.
    pub fn clearance(&self, q: &[f64; 6], scene: &Scene, window: f32) -> Clearance {
        let placed = self.place(q);
        self.clearance_placed(&placed, scene, window)
    }

    fn clearance_placed(&self, placed: &Placed, scene: &Scene, window: f32) -> Clearance {
        let own = self.nearest_placed(placed, window);
        let mut best = Clearance {
            slack: own.distance - self.margin,
            distance: own.distance,
            what: if own.contact.is_some() {
                self.describe(&own)
            } else {
                String::new()
            },
        };
        for (o, object) in scene.objects.iter().enumerate() {
            // 이 물체에서 지금까지보다 빠듯한 것만 찾는다: 거리가 best.slack + 여유보다 가까운 것
            let limit = (best.slack + object.margin).min(window);
            if limit <= 0.0 {
                // 이미 겹친 짝을 찾았다
                break;
            }
            if let Some((distance, part)) = self.object_distance(placed, object, limit) {
                let slack = distance - object.margin;
                if slack < best.slack {
                    best = Clearance {
                        slack,
                        distance,
                        what: format!("{} ↔ {}", self.parts[part].name, scene.objects[o].name),
                    };
                }
            }
        }
        best
    }

    /// 팔(링크 1 ~ 6)과 물체 하나 사이에서 `limit` [mm]보다 가까운 것: (거리, 부품 번호). 겹치면 0.
    fn object_distance(
        &self,
        placed: &Placed,
        object: &Object,
        limit: f32,
    ) -> Option<(f32, usize)> {
        let mut best = limit;
        let mut found = None;
        for link in 1..LINKS {
            if gap(&placed.link_boxes[link], &object.bounds) >= best {
                continue;
            }
            for &i in &self.by_link[link] {
                if gap(&placed.boxes[i], &object.bounds) >= best {
                    continue;
                }
                let pose = &placed.world[i];
                for piece in self.parts[i].pieces.iter() {
                    let box_a = piece.local_box.transform_by(pose);
                    if gap(&box_a, &object.bounds) >= best {
                        continue;
                    }
                    for (shape, box_b) in &object.pieces {
                        if gap(&box_a, box_b) >= best {
                            continue;
                        }
                        let distance = match query::closest_points(
                            pose,
                            &piece.shape,
                            &Pose::IDENTITY,
                            shape,
                            best,
                        ) {
                            // 볼록 다면체끼리는 늘 된다. 안 되면 겹친 것으로 본다 (안전한 쪽)
                            Ok(ClosestPoints::Intersecting) | Err(_) => return Some((0.0, i)),
                            Ok(ClosestPoints::WithinMargin(p1, p2)) => (p1 - p2).length(),
                            Ok(ClosestPoints::Disjoint) => continue,
                        };
                        if distance < best {
                            best = distance;
                            found = Some(i);
                        }
                    }
                }
            }
        }
        found.map(|i| (best, i))
    }

    /// 관절 공간의 곧은 길을 장면과 같이 검사한다 ([`Model::check_move`]와 같은 걸음: 남는 거리만큼 건너뛴다).
    /// 막히면 막힌 자리의 결과를 `Err`로 낸다.
    pub fn check_path(
        &self,
        from: &[f64; 6],
        to: &[f64; 6],
        scene: &Scene,
    ) -> Result<PathReport, PathReport> {
        let rate: f32 = (0..6)
            .map(|k| self.reach[k] * (to[k] - from[k]).abs() as f32)
            .sum();
        let mut s = 0.0f64;
        let mut samples = 0;
        let mut tightest: Option<(Clearance, f64)> = None;
        loop {
            let q: [f64; 6] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * s);
            let placed = self.place(&q);
            let here = self.clearance_placed(&placed, scene, WINDOW_MM);
            samples += 1;
            let slack = here.slack;
            if tightest.as_ref().is_none_or(|(t, _)| slack < t.slack) {
                tightest = Some((here, s));
            }
            if slack < 0.0 || samples >= crate::MAX_SAMPLES {
                let (tightest, at) = tightest.expect("한 자세는 봤다");
                return Err(PathReport {
                    samples,
                    tightest,
                    at,
                });
            }
            if s >= 1.0 || rate <= 0.0 {
                break;
            }
            let step = slack.max(MIN_STEP_MM);
            s = (s + f64::from(step / rate)).min(1.0);
        }
        let (tightest, at) = tightest.expect("한 자세는 봤다");
        Ok(PathReport {
            samples,
            tightest,
            at,
        })
    }

    /// 관절이 1 rad 돌 때 팔의 점이 움직이는 거리의 상한 [mm] (관절마다). 길 찾기가 관절 공간의 거리를 팔이
    /// 움직이는 거리로 재는 데 쓴다.
    pub fn reach(&self) -> [f32; 6] {
        self.reach
    }

    /// 창 안에서 가장 가까운 것 (자리를 이미 셈한 자세).
    fn nearest_placed(&self, placed: &Placed, window: f32) -> Nearest {
        let mut best = Nearest {
            distance: window,
            contact: None,
        };
        self.visit(placed, window, |distance, contact| {
            if distance < best.distance {
                best = Nearest {
                    distance,
                    contact: Some(contact),
                };
            }
            if distance <= 0.0 {
                crate::Visit::Stop
            } else {
                crate::Visit::Shrink(best.distance)
            }
        });
        best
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
}
