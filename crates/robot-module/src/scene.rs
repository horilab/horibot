//! 버스의 장면 (docs/decisions/0050-application-path.md의 5): 응용이 넣은 바깥 물체(셀 좌표계)와 도구에 붙인 물체.
//!
//! - 물체는 이름(장면에서 하나), 묶음 이름, 여유, 셀 좌표계의 자세, 모양(상자나 볼록 조각들)이다. 빼기와 짝·여유는
//!   이름이나 묶음 이름으로 고른다.
//! - 붙이기: 붙인 때의 링크 6과 물체 사이 자세를 들고 다닌다. 무게와 무게 중심은 링크 6 좌표계로 바꿔 컨트롤러의 든
//!   짐으로 간다 (0050의 8). 떼면 그 자리에 놓인다.
//! - 지문은 물체와 붙임(링크 6에서 본 자세 포함)이 바뀔 때만 바뀐다: 붙인 물체가 팔과 같이 움직여도 그대로다.
//! - 이름 `책상`, `벽`, `손가락`은 닿아도 되는 짝에서 안전 평면과 그리퍼를 가리켜 물체 이름으로 쓰지 않는다.

use horibot_api::Pose;
use horibot_api::bus::{AttachedObject, SceneObject, SceneState, Shape};
use horibot_kinematics::Vec3;

use crate::frames::{CellFrame, Rigid};

/// 닿아도 되는 짝에서 안전 평면 책상을 가리키는 이름
pub const TABLE: &str = "책상";
/// 닿아도 되는 짝에서 그리퍼의 두 손가락을 가리키는 이름
pub const FINGERS: &str = "손가락";
/// 물체 이름으로 쓰지 않는 이름
const RESERVED: [&str; 3] = [TABLE, "벽", FINGERS];
/// 물체 이름의 길이 상한 [글자]
const NAME_LIMIT: usize = 128;
/// 물체 여유의 상한 [mm]: 단위를 틀린 값을 거른다 (이동의 여유 바꾸기도 같다)
pub const MARGIN_LIMIT: f64 = 200.0;

/// 붙인 물체 하나.
#[derive(Debug, Clone, PartialEq)]
pub struct Attachment {
    /// 붙인 물체 (모양, 묶음, 여유. 자세는 붙인 때의 셀 좌표계 자세)
    pub object: SceneObject,
    pub robot: String,
    pub mass_g: f64,
    /// 무게 중심 (물체 좌표계 [mm])
    pub center_mm: Vec3,
    /// 링크 6 좌표계에서 본 물체 좌표계
    pub in_link6: Rigid,
}

/// 장면.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BusScene {
    /// 놓인 물체 (붙인 것은 빼고)
    objects: Vec<SceneObject>,
    attached: Vec<Attachment>,
}

/// 물체 하나의 값을 본다.
fn check_object(object: &SceneObject) -> Result<(), String> {
    let name = &object.name;
    if name.trim().is_empty() || name.trim() != name || name.chars().count() > NAME_LIMIT {
        return Err(format!(
            "물체 이름은 앞뒤 빈칸 없이 {NAME_LIMIT}자까지다: {name:?}"
        ));
    }
    if RESERVED.contains(&name.as_str())
        || object
            .group
            .as_deref()
            .is_some_and(|g| RESERVED.contains(&g))
    {
        return Err(format!(
            "{name}: 이름 {RESERVED:?}는 닿아도 되는 짝에서 책상·벽·손가락을 가리켜 쓰지 않는다"
        ));
    }
    if object.group.as_deref().is_some_and(|g| g.trim().is_empty()) {
        return Err(format!("{name}: 묶음 이름이 비었다"));
    }
    if !(object.margin_mm.is_finite() && (0.0..=MARGIN_LIMIT).contains(&object.margin_mm)) {
        return Err(format!(
            "{name}: 여유는 0 ~ {MARGIN_LIMIT} mm다: {}",
            object.margin_mm
        ));
    }
    if Rigid::from_pose(&object.pose).is_none() {
        return Err(format!(
            "{name}: 자세가 틀리다 (사원수 크기 0이나 수가 아닌 값)"
        ));
    }
    match &object.shape {
        Shape::Box { size_mm } => {
            if !size_mm.iter().all(|v| v.is_finite() && *v > 0.0) {
                return Err(format!("{name}: 상자 크기는 0보다 크다: {size_mm:?}"));
            }
        }
        Shape::Convex { pieces_mm } => {
            if pieces_mm.is_empty() {
                return Err(format!("{name}: 조각이 없다"));
            }
            for piece in pieces_mm {
                if piece.len() < 4 || !piece.iter().flatten().all(|v| v.is_finite()) {
                    return Err(format!("{name}: 조각마다 꼭짓점이 넷 이상이고 수여야 한다"));
                }
            }
            // 볼록 껍질이 되는지 넣을 때 본다: 껍질은 이동마다 만들어서, 안 되는 조각이 들면 그 뒤 모든 이동이
            // 실패한다 (자세는 껍질과 상관없다)
            horibot_collision::Scene::default().add_object(name, None, 0.0, pieces_mm)?;
        }
    }
    Ok(())
}

/// 물체 좌표계의 조각 꼭짓점 [mm]: 상자는 여덟 꼭짓점 하나, 볼록 조각은 그대로.
pub fn local_pieces(shape: &Shape) -> Vec<Vec<Vec3>> {
    match shape {
        Shape::Box { size_mm } => {
            let [x, y, z] = size_mm.map(|v| v / 2.0);
            let mut corners = Vec::with_capacity(8);
            for sx in [-x, x] {
                for sy in [-y, y] {
                    for sz in [-z, z] {
                        corners.push([sx, sy, sz]);
                    }
                }
            }
            vec![corners]
        }
        Shape::Convex { pieces_mm } => pieces_mm.clone(),
    }
}

impl BusScene {
    /// 놓인 물체.
    pub fn objects(&self) -> &[SceneObject] {
        &self.objects
    }

    /// 붙인 물체.
    pub fn attachments(&self) -> &[Attachment] {
        &self.attached
    }

    fn attached_names(&self) -> impl Iterator<Item = &str> {
        self.attached.iter().map(|a| a.object.name.as_str())
    }

    /// 이름이나 묶음 이름이 장면에 있다 (짝과 여유 바꾸기의 물체 쪽).
    pub fn knows(&self, name: &str) -> bool {
        self.objects
            .iter()
            .chain(self.attached.iter().map(|a| &a.object))
            .any(|o| o.name == name || o.group.as_deref() == Some(name))
    }

    /// 넣는다: 같은 이름은 바꾼다. 붙인 물체의 이름은 받지 않는다. 하나라도 틀리면 아무것도 바꾸지 않는다.
    pub fn add(&mut self, objects: &[SceneObject]) -> Result<(), String> {
        for (k, object) in objects.iter().enumerate() {
            check_object(object)?;
            if objects[..k].iter().any(|o| o.name == object.name) {
                return Err(format!("{}: 같은 이름을 두 번 넣었다", object.name));
            }
            if self.attached_names().any(|n| n == object.name) {
                return Err(format!("{}: 붙인 물체다 (떼고 바꾼다)", object.name));
            }
        }
        for object in objects {
            match self.objects.iter_mut().find(|o| o.name == object.name) {
                Some(slot) => *slot = object.clone(),
                None => self.objects.push(object.clone()),
            }
        }
        Ok(())
    }

    /// 뺀다: 이름이나 묶음 이름. 하나도 맞지 않는 이름이 있으면 아무것도 빼지 않는다 (붙인 물체는 떼고 뺀다).
    pub fn remove(&mut self, names: &[String]) -> Result<(), String> {
        for name in names {
            let hit =
                |o: &SceneObject| o.name == *name || o.group.as_deref() == Some(name.as_str());
            if self.attached.iter().any(|a| hit(&a.object)) {
                return Err(format!("{name}: 붙인 물체다 (떼고 뺀다)"));
            }
            if !self.objects.iter().any(hit) {
                return Err(format!("{name}: 그런 물체나 묶음이 없다"));
            }
        }
        self.objects.retain(|o| {
            !names
                .iter()
                .any(|n| o.name == *n || o.group.as_deref() == Some(n.as_str()))
        });
        Ok(())
    }

    /// 옮긴다.
    pub fn move_object(&mut self, name: &str, pose: &Pose) -> Result<(), String> {
        if Rigid::from_pose(pose).is_none() {
            return Err(format!("{name}: 자세가 틀리다"));
        }
        if self.attached_names().any(|n| n == name) {
            return Err(format!(
                "{name}: 붙인 물체는 팔과 같이 움직인다 (떼고 옮긴다)"
            ));
        }
        let object = self
            .objects
            .iter_mut()
            .find(|o| o.name == name)
            .ok_or_else(|| format!("{name}: 그런 물체가 없다"))?;
        object.pose = pose.clone();
        Ok(())
    }

    /// 묶음을 통째로 바꾼다: 그 묶음의 놓인 물체를 모두 빼고 넣는다. 넣는 물체의 묶음은 비었거나 같아야 하고, 비었으면
    /// 그 묶음으로 넣는다.
    pub fn replace_group(&mut self, group: &str, objects: &[SceneObject]) -> Result<(), String> {
        if group.trim().is_empty() {
            return Err("묶음 이름이 비었다".to_owned());
        }
        let mut objects = objects.to_vec();
        for object in &mut objects {
            match object.group.as_deref() {
                None => object.group = Some(group.to_owned()),
                Some(g) if g == group => {}
                Some(g) => {
                    return Err(format!(
                        "{}: 묶음 {group}을 바꾸는데 묶음이 {g}다",
                        object.name
                    ));
                }
            }
        }
        let mut next = self.clone();
        next.objects.retain(|o| o.group.as_deref() != Some(group));
        // 다른 묶음의 같은 이름을 덮지 않는다
        for object in &objects {
            if next.objects.iter().any(|o| o.name == object.name) {
                return Err(format!("{}: 다른 묶음에 같은 이름이 있다", object.name));
            }
        }
        next.add(&objects)?;
        *self = next;
        Ok(())
    }

    /// 붙인다: `link6_in_cell`은 지금 팔의 링크 6 자세(셀 좌표계)다.
    pub fn attach(
        &mut self,
        name: &str,
        robot: &str,
        mass_g: f64,
        center_mm: Option<Vec3>,
        link6_in_cell: &Rigid,
    ) -> Result<(), String> {
        if !(mass_g.is_finite() && mass_g >= 0.0) {
            return Err(format!("{name}: 무게는 0 이상의 g이다: {mass_g}"));
        }
        let center = center_mm.unwrap_or([0.0; 3]);
        if !center.iter().all(|v| v.is_finite()) {
            return Err(format!("{name}: 무게 중심에 수가 아닌 값이 있다"));
        }
        if self.attached_names().any(|n| n == name) {
            return Err(format!("{name}: 이미 붙였다"));
        }
        let index = self
            .objects
            .iter()
            .position(|o| o.name == name)
            .ok_or_else(|| format!("{name}: 그런 물체가 없다"))?;
        let object = self.objects.remove(index);
        let in_cell = Rigid::from_pose(&object.pose).expect("넣을 때 자세를 봤다");
        self.attached.push(Attachment {
            in_link6: link6_in_cell.inverse().compose(&in_cell),
            object,
            robot: robot.to_owned(),
            mass_g,
            center_mm: center,
        });
        Ok(())
    }

    /// 뗀다: 지금 팔 자세(링크 6, 셀 좌표계)의 자리에 놓인다.
    pub fn detach(&mut self, name: &str, link6_in_cell: &Rigid) -> Result<(), String> {
        let index = self
            .attached
            .iter()
            .position(|a| a.object.name == name)
            .ok_or_else(|| format!("{name}: 붙인 물체가 아니다"))?;
        let attachment = self.attached.remove(index);
        let mut object = attachment.object;
        object.pose = link6_in_cell.compose(&attachment.in_link6).to_pose();
        self.objects.push(object);
        Ok(())
    }

    /// 비운다 (붙인 물체도).
    pub fn clear(&mut self) {
        self.objects.clear();
        self.attached.clear();
    }

    /// 붙인 물체 목록 (버스의 꼴).
    pub fn attached_list(&self) -> Vec<AttachedObject> {
        self.attached
            .iter()
            .map(|a| AttachedObject {
                name: a.object.name.clone(),
                robot: a.robot.clone(),
                mass_g: a.mass_g,
                center_mm: a.center_mm,
            })
            .collect()
    }

    /// 지문: 놓인 물체와 붙인 물체(링크 6에서 본 자세로)가 바뀔 때만 바뀐다.
    pub fn fingerprint(&self) -> String {
        let attached: Vec<serde_json::Value> = self
            .attached
            .iter()
            .map(|a| {
                serde_json::json!({
                    "object": a.object,
                    "robot": a.robot,
                    "mass_g": a.mass_g,
                    "center_mm": a.center_mm,
                    "in_link6": a.in_link6.to_pose(),
                })
            })
            .collect();
        let text = serde_json::json!({"objects": self.objects, "attached": attached}).to_string();
        horibot_kinematics::short_hash(&text)
    }

    /// 버스에 낼 장면: 붙인 물체는 지금 자리(`link6_in_cell`, 모르면 붙인 때의 자리)에 둔다.
    pub fn state(&self, link6_in_cell: Option<&Rigid>) -> SceneState {
        let mut objects = self.objects.clone();
        for a in &self.attached {
            let mut object = a.object.clone();
            if let Some(link6) = link6_in_cell {
                object.pose = link6.compose(&a.in_link6).to_pose();
            }
            objects.push(object);
        }
        SceneState {
            objects,
            attached: self.attached_list(),
            fingerprint: self.fingerprint(),
        }
    }

    /// 든 짐 (0050의 8): 붙인 물체 모두의 무게 [g]와 링크 6 좌표계의 무게 중심 [mm]. 붙인 것이 없으면 없다.
    pub fn payload(&self) -> Option<(f64, Vec3)> {
        if self.attached.is_empty() {
            return None;
        }
        let mass: f64 = self.attached.iter().map(|a| a.mass_g).sum();
        if mass <= 0.0 {
            return Some((0.0, [0.0; 3]));
        }
        let mut center = [0.0; 3];
        for a in &self.attached {
            let c = a.in_link6.apply(&a.center_mm);
            for i in 0..3 {
                center[i] += c[i] * a.mass_g / mass;
            }
        }
        Some((mass, center))
    }

    /// 부딪힘 검사의 장면: 놓인 물체는 베이스 좌표계, 붙인 물체는 링크 6 좌표계의 조각으로.
    pub fn collision(&self, frame: &CellFrame) -> Result<horibot_collision::Scene, String> {
        let mut scene = horibot_collision::Scene::default();
        for object in &self.objects {
            let in_base = frame.rigid_to_base(&Rigid::from_pose(&object.pose).expect("본 자세"));
            let pieces: Vec<Vec<Vec3>> = local_pieces(&object.shape)
                .iter()
                .map(|piece| piece.iter().map(|p| in_base.apply(p)).collect())
                .collect();
            scene.add_object(
                &object.name,
                object.group.as_deref(),
                object.margin_mm,
                &pieces,
            )?;
        }
        for a in &self.attached {
            let pieces: Vec<Vec<Vec3>> = local_pieces(&a.object.shape)
                .iter()
                .map(|piece| piece.iter().map(|p| a.in_link6.apply(p)).collect())
                .collect();
            scene.attach(
                &a.object.name,
                a.object.group.as_deref(),
                a.object.margin_mm,
                &pieces,
            )?;
        }
        Ok(scene)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(name: &str, group: Option<&str>, x: f64) -> SceneObject {
        SceneObject {
            name: name.to_owned(),
            group: group.map(str::to_owned),
            margin_mm: 2.0,
            pose: Pose {
                xyz_mm: [x, 0.0, 9.0],
                quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            shape: Shape::Box {
                size_mm: [75.0, 25.0, 18.0],
            },
        }
    }

    #[test]
    fn adding_replaces_by_name_and_refuses_reserved_names() {
        let mut scene = BusScene::default();
        scene
            .add(&[block("a", None, 0.0), block("b", Some("탑"), 100.0)])
            .unwrap();
        let before = scene.fingerprint();
        scene.add(&[block("a", None, 50.0)]).unwrap();
        assert_eq!(scene.objects().len(), 2);
        assert_ne!(scene.fingerprint(), before);
        assert!(scene.add(&[block("책상", None, 0.0)]).is_err());
        assert!(
            scene
                .add(&[block("c", None, 0.0), block("c", None, 1.0)])
                .is_err()
        );
        let mut bad = block("d", None, 0.0);
        bad.margin_mm = -1.0;
        assert!(scene.add(&[bad]).is_err());
        assert_eq!(
            scene.objects().len(),
            2,
            "틀린 넣기는 아무것도 바꾸지 않는다"
        );
    }

    /// 볼록 껍질이 되지 않는 조각(한 줄 위의 점들)은 넣을 때 받지 않는다: 껍질은 이동마다 만든다.
    #[test]
    fn a_piece_without_a_hull_is_refused_when_added() {
        let mut scene = BusScene::default();
        let with = |pieces_mm: Vec<Vec<Vec3>>| SceneObject {
            shape: Shape::Convex { pieces_mm },
            ..block("조각", None, 0.0)
        };
        let line = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [30.0, 0.0, 0.0],
        ];
        let error = scene.add(&[with(vec![line])]).unwrap_err();
        assert!(error.contains("껍질"), "{error}");
        let tetra = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
        ];
        scene.add(&[with(vec![tetra])]).unwrap();
        assert!(scene.collision(&CellFrame::IDENTITY).is_ok());
    }

    #[test]
    fn removing_by_group_and_replacing_a_group() {
        let mut scene = BusScene::default();
        scene
            .add(&[
                block("t1", Some("탑"), 0.0),
                block("t2", Some("탑"), 30.0),
                block("p", None, 200.0),
            ])
            .unwrap();
        assert!(scene.remove(&["없음".to_owned()]).is_err());
        scene
            .replace_group("탑", &[block("t3", None, 10.0)])
            .unwrap();
        let names: Vec<_> = scene.objects().iter().map(|o| o.name.as_str()).collect();
        assert_eq!(names, ["p", "t3"]);
        assert_eq!(scene.objects()[1].group.as_deref(), Some("탑"));
        scene.remove(&["탑".to_owned()]).unwrap();
        assert_eq!(scene.objects().len(), 1);
    }

    #[test]
    fn an_attached_object_follows_link6_and_stays_where_it_is_detached() {
        let mut scene = BusScene::default();
        scene.add(&[block("a", None, 300.0)]).unwrap();
        let link6 = Rigid::from_pose(&Pose {
            xyz_mm: [300.0, 0.0, 60.0],
            quat_xyzw: [1.0, 0.0, 0.0, 0.0], // x 둘레 반 바퀴: 아래를 본다
        })
        .unwrap();
        scene
            .attach("a", "horibot", 12.0, Some([0.0; 3]), &link6)
            .unwrap();
        let fixed = scene.fingerprint();
        // 물체는 링크 6 아래 51 mm다
        let (mass, center) = scene.payload().unwrap();
        assert_eq!(mass, 12.0);
        assert!((center[2] - 51.0).abs() < 1e-9, "{center:?}");
        // 팔이 100 mm 옮기면 붙인 물체도 옮긴다. 지문은 그대로다
        let moved = Rigid {
            translation_mm: [300.0, 100.0, 60.0],
            ..link6
        };
        let state = scene.state(Some(&moved));
        assert!((state.objects[0].pose.xyz_mm[1] - 100.0).abs() < 1e-9);
        assert_eq!(state.fingerprint, fixed);
        assert!(scene.move_object("a", &state.objects[0].pose).is_err());
        scene.detach("a", &moved).unwrap();
        assert!((scene.objects()[0].pose.xyz_mm[1] - 100.0).abs() < 1e-9);
        assert!(scene.payload().is_none());
    }
}
