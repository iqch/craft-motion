//! LayerRig subset: the drawing, binding and symbol data are not solver inputs.
use crate::{ElementId,Vec2};
use serde::{Deserialize,Serialize};
use std::f32::consts::{PI,TAU};

use std::{borrow::Cow, collections::{HashMap,HashSet}};
#[derive(Clone,Copy,Debug,PartialEq,Serialize,Deserialize)]
pub struct StickyJoint { pub joint:ElementId, pub strength:f32 }
fn legacy_pin(_: &Bone)->bool { false }
fn clear_legacy_pin(_: &mut Bone) {}
fn is_layer_bone(_: &Bone)->bool { true }
/// ASCII identifier shared by rig editors and serialized rig data.
pub fn valid_rig_identifier(name:&str)->bool {
    let mut chars=name.bytes();
    chars.next().is_some_and(|c|c.is_ascii_alphabetic() || c==b'_') && chars.all(|c|c.is_ascii_alphanumeric() || c==b'_')
}
pub fn normalize_rig_identifier(name:&str)->String {
    let mut out:String=name.chars().map(|c|if c.is_ascii_alphanumeric() || c=='_' {c}else{'_'}).collect();
    if out.is_empty() || out.as_bytes()[0].is_ascii_digit(){out.insert(0,'_');}
    out
}
fn deserialize_rig_name<'de,D:serde::Deserializer<'de>>(d:D)->Result<String,D::Error>{
    let name=String::deserialize(d)?;
    Ok(if name.is_empty(){name}else{normalize_rig_identifier(&name)})
}
fn serialize_rig_name<S:serde::Serializer>(name:&String,s:S)->Result<S::Ok,S::Error>{
    if name.is_empty(){s.serialize_str(name)}else{s.serialize_str(&normalize_rig_identifier(name))}
}
pub type BoneId=u64;
#[derive(Clone,Copy,Debug,PartialEq,Serialize,Deserialize)]
pub struct Limits {pub min:f32,pub max:f32}
#[derive(Clone,Debug,PartialEq,Serialize,Deserialize)]
pub struct Bone {
    pub id:BoneId, #[serde(deserialize_with="deserialize_rig_name",serialize_with="serialize_rig_name")] pub name:String, pub parent:ElementId, pub child:ElementId,
    pub head:Vec2, pub tail:Vec2, pub color:[u8;3],
    pub limits:Option<Limits>, pub slide_x:Option<Limits>, pub slide_y:Option<Limits>,
}
impl Bone {
    pub fn display_name(&self)->String {if self.name.trim().is_empty(){format!("Bone_{}",self.id)}else{normalize_rig_identifier(&self.name)}}
    pub fn allow(&self,a:f32)->f32 {
        if a.is_finite(){self.limits.map_or(a,|l|a.clamp(l.min,l.max))}else{0.}
    }
    pub fn allow_slide(&self,p:Vec2)->Vec2 {
        let axis=|x:f32,l:Option<Limits>|l.map_or(x,|r|x.clamp(r.min,r.max));
        Vec2::new(axis(p.x,self.slide_x),axis(p.y,self.slide_y))
    }
}
#[derive(Clone,Debug,PartialEq,Serialize,Deserialize)]
pub struct Link {
    pub first:BoneId,pub second:BoneId,pub joint:ElementId,pub enabled:bool,
    pub rest_angle:f32,pub stiffness:f32,
}
impl Link {
    pub fn channel_prefix(&self)->String {format!("spring/{}/{}/{}",self.joint,self.first,self.second)}
}
#[derive(Clone,Debug,PartialEq,Serialize,Deserialize)]
#[serde(default)]
pub struct JointStyle {#[serde(deserialize_with="deserialize_rig_name",serialize_with="serialize_rig_name")] pub name:String,#[serde(default,skip_serializing_if="String::is_empty")] pub pushup_name:String,pub color:Option<[u8;3]>,pub rest_rotation:f32,pub show_in_clip:bool,
    pub dynamic:bool,#[serde(deserialize_with="positive_mass")] pub mass:f32,pub stiffness:f32,pub damp:f32}
fn positive_mass<'de,D:serde::Deserializer<'de>>(d:D)->Result<f32,D::Error>{let v=f32::deserialize(d)?;Ok(if v.is_finite(){v.max(0.001)}else{1.})}
impl Default for JointStyle {
    fn default()->Self {Self{name:String::new(),pushup_name:String::new(),color:None,rest_rotation:0.,show_in_clip:false,dynamic:false,mass:1.,stiffness:1.,damp:0.9}}
}
#[derive(Clone,Debug,Default,PartialEq,Serialize,Deserialize)]
pub struct Armature {
    #[serde(default,skip_serializing_if="Vec::is_empty")] pub pinned_joints:Vec<ElementId>,
    #[serde(default,skip_serializing_if="Vec::is_empty")] pub sticky_joints:Vec<StickyJoint>,
    #[serde(skip)] pub t_pose:bool,
    pub bones:Vec<Bone>,pub angle_links:Vec<Link>,
    #[serde(default,skip_serializing_if="std::collections::BTreeMap::is_empty")] pub joint_styles:std::collections::BTreeMap<u64,JointStyle>,
    #[serde(default,skip_serializing_if="std::collections::BTreeMap::is_empty")] pub pushups:std::collections::BTreeMap<u64,crate::pushup::Pushup>,
    #[serde(default,skip_serializing_if="Vec::is_empty")] pub muscles:Vec<crate::pushup::MuscleChain>,
    #[serde(skip)] pub muscle_viper:std::collections::BTreeMap<u64,Vec<crate::pushup::viper::Section>>,
    #[serde(skip)] pub viper:std::collections::BTreeMap<u64,Vec<crate::pushup::viper::Section>>,
    #[serde(skip)] pub joint_effectors:Vec<crate::Effector>,
}
#[derive(Clone,Copy,Debug,Default,PartialEq,Serialize,Deserialize)]
#[serde(default)]
pub struct JointAngle {
    pub preferred:f32,pub preferred_enabled:bool,
    pub bone:BoneId,pub angle:f32,pub turn:f32,pub root_turn:f32,pub x:f32,pub y:f32,
    #[serde(skip)] pub effector_driven:bool,
    #[serde(skip)] pub effector_slide:bool,
    /// Evaluated axial strain, relative to the rest length. Never keyed.
    #[serde(skip)] pub axial_strain:f32,
    #[serde(skip)] pub stable_resolved:bool,
}
impl JointAngle {
    pub fn new(bone:u64,angle:f32)->Self {Self{bone,angle,..Self::default()}}
    pub fn slide(&self)->Vec2 {Vec2::new(self.x,self.y)}
}
pub fn wrapped_angle(a:f32)->f32 {(a+PI).rem_euclid(TAU)-PI}
impl Armature {
    /// Normalize names and resolve collisions in the effector collection.
    pub fn ensure_effector_names(effectors:&mut [crate::Effector]) {
        let mut used=HashSet::new();
        for e in effectors {
            let base=e.display_name();let mut name=base.clone();let mut n=2;
            while !used.insert(name.clone()){name=format!("{base}_{n}");n+=1;}
            e.name=name;
        }
    }
    pub fn joint_name(&self,id:u64)->String {
        self.joint_styles.get(&id).filter(|s|!s.name.trim().is_empty()).map(|s|normalize_rig_identifier(&s.name)).unwrap_or_else(||format!("Joint_{id}"))
    }
    pub fn ensure_joint_name(&mut self,id:u64){
        let name=self.joint_name(id);
        self.joint_styles.entry(id).or_default().name=name;
    }
    pub fn branch(&self,joint:u64)->Vec<u64>{
        let mut ids=vec![joint];let mut i=0;
        while i<ids.len(){let j=ids[i];for b in &self.bones {if b.parent==j && !ids.contains(&b.child){ids.push(b.child);}}i+=1;}
        ids
    }
    pub fn rotate_rest_joint(&mut self,joint:u64,angle:f32){
        let Some(center)=self.point(joint) else{return};
        if !angle.is_finite(){return}
        let ids=self.branch(joint);let style=self.joint_styles.entry(joint).or_default();
        let delta=angle-style.rest_rotation;style.rest_rotation=angle;
        let (s,c)=delta.sin_cos();let rotate=|p:Vec2|{let v=p-center;center+Vec2::new(v.x*c-v.y*s,v.x*s+v.y*c)};
        for b in &mut self.bones {if ids.contains(&b.parent){b.head=rotate(b.head);b.tail=rotate(b.tail);}}
    }
    pub fn bone(&self,id:u64)->Option<&Bone>{self.bones.iter().find(|b|b.id==id)}
    pub fn bone_into(&self,id:u64)->Option<&Bone>{self.bones.iter().find(|b|b.child==id)}
    pub fn parent_bone(&self,b:&Bone)->Option<&Bone>{self.bone_into(b.parent)}
    pub fn point(&self,id:u64)->Option<Vec2>{
        self.bone_into(id).map(|b|b.tail).or_else(||self.bones.iter().find(|b|b.parent==id).map(|b|b.head))
    }
    pub fn move_joint(&mut self,id:u64,p:Vec2){
        if self.bones.iter().any(|b|(b.parent==id && b.tail.distance(p)<0.01)||(b.child==id && b.head.distance(p)<0.01)){return}
        for b in &mut self.bones {
            if b.parent==id {b.head=p;}
            if b.child==id {b.tail=p;}
        }
    }
    pub fn angle_link_geometry(&self, first: BoneId, second: BoneId) -> Option<(ElementId, BoneId, BoneId, f32)> {
        if first == second { return None; }
        let (a, b) = (self.bone(first)?, self.bone(second)?);

        let joint = if a.parent == b.parent { a.parent }
            else if a.child == b.parent { a.child }
            else if b.child == a.parent { b.child }
            else { return None };
        let dir = |bone: &Bone| {
            if bone.parent == joint { bone.tail - bone.head }
            else { bone.head - bone.tail }
        };
        let (u, v) = (dir(a), dir(b));
        if u.length() < 1e-4 || v.length() < 1e-4 { return None; }
        Some((joint, first, second, u.cross(v).atan2(u.dot(v))))
    }

    pub fn chain(&self, id: BoneId) -> Vec<&Bone> {
        let mut out = Vec::new();
        let mut cur = self.bone(id);
        while let Some(b) = cur {
            if out.len() >= self.bones.len() || out.iter().any(|o: &&Bone| o.id == b.id) {
                break;
            }
            out.push(b);
            cur = self.parent_bone(b);
        }
        out
    }


    pub fn contains(&self, joint:ElementId)->bool {
        self.bones.iter().any(|b|b.parent==joint || b.child==joint)
    }
    pub(crate) fn is_layer_rig(&self)->bool { !self.bones.is_empty() }
    crate::scene_constraints!();

    pub fn constrained_pose(&self,pose:&Pose)->Pose {
        match self.project_pose(pose,true) {
            Cow::Borrowed(p) => p.allowed(self),
            Cow::Owned(p) => p,
        }
    }
    pub(crate) fn stable_pose(&self,pose:&Pose)->Pose {
        self.project_pose(pose,false).into_owned()
    }
}
/// A pose: joint angles by bone. A bone it doesn't list is as drawn (angle 0).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Pose(pub Vec<JointAngle>);

impl Pose {
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// The angle of bone `b` (0 when the pose doesn't list it).
    pub fn angle(&self, b: BoneId) -> f32 {
        self.0.iter().find(|j| j.bone == b).map_or(0.0, |j| j.angle)
    }

    pub fn set(&mut self, b: BoneId, angle: f32) {
        match self.0.iter_mut().find(|j| j.bone == b) {
            Some(j) => j.angle = angle,
            None => self.0.push(JointAngle::new(b, angle)),
        }
    }

    /// How far bone `b`'s joint slides (0 when the pose doesn't list it).
    pub fn slide(&self, b: BoneId) -> Vec2 {
        self.0.iter().find(|j| j.bone == b).map_or(Vec2::ZERO, JointAngle::slide)
    }

    /// Rotation channel of a topological LayerRig joint, independent of each bone's angle.
    /// The incoming bone carries the channel, except at roots, where the first
    /// outgoing bone is its stable carrier. The same channel rotates all branches.
    pub fn joint_rotation(&self, arm: &Armature, joint: ElementId) -> f32 {
        let incoming = arm.bone_into(joint);
        let driver = incoming.or_else(|| arm.bones.iter().find(|b| b.parent == joint));
        driver.map_or(0.0, |b| self.0.iter().find(|v| v.bone == b.id)
            .map_or(0.0, |v| if incoming.is_some() { v.turn } else { v.root_turn }))
    }

    pub fn set_joint_rotation(&mut self, arm: &Armature, joint: ElementId, angle: f32) -> bool {
        let incoming = arm.bone_into(joint);
        let driver = incoming.or_else(|| arm.bones.iter().find(|b| b.parent == joint));
        let Some(driver) = driver else { return false; };
        let value = if angle.is_finite() { angle } else { 0.0 };
        match self.0.iter_mut().find(|v| v.bone == driver.id) {
            Some(v) => { if incoming.is_some() { v.turn = value; } else { v.root_turn = value; } },
            None => {
                let mut v = JointAngle::new(driver.id, 0.0);
                if incoming.is_some() { v.turn = value; } else { v.root_turn = value; }
                self.0.push(v);
            }
        }
        true
    }

    pub fn set_slide(&mut self, b: BoneId, v: Vec2) {
        match self.0.iter_mut().find(|j| j.bone == b) {
            Some(j) => (j.x, j.y) = (v.x, v.y),
            None => { let mut j = JointAngle::new(b, 0.0); j.x = v.x; j.y = v.y; self.0.push(j); },
        }
    }


    pub fn allowed(&self,arm:&Armature)->Pose {
        Pose(arm.bones.iter().map(|b|{
            let mut j=self.0.iter().find(|j|j.bone==b.id).copied().unwrap_or(JointAngle::new(b.id,0.));
            j.angle=b.allow(j.angle);
            let slide=if arm.bone_into(b.parent).is_none(){
                let first=arm.bones.iter().find(|v|v.parent==b.parent).unwrap_or(b);
                first.allow_slide(self.slide(first.id))
            }else{Vec2::ZERO};
            j.x=slide.x;j.y=slide.y;
            j.stable_resolved=false;
            j
        }).collect())
    }
}
pub struct Solved {pub pose:Pose,pub error:f32,pub chain:usize}

impl Armature {
    /// An effector on the path from the root or anywhere below this bone
    /// owns the chain even when its animated strength temporarily reaches zero.
    pub fn angle_driven(&self,id:BoneId,controls:&[crate::Effector])->bool {
        self.driven_bones(controls.iter().map(|e|e.joint)).contains(&id)
    }

    /// Bones are stored parent first. Propagate actual effectors separately
    /// upwards and downwards so a sibling branch stays editable.
    pub fn driven_bones(&self,joints:impl IntoIterator<Item=ElementId>)->std::collections::HashSet<BoneId>{
        use std::collections::HashSet;
        let mut below:HashSet<_>=joints.into_iter().collect();
        let mut above=below.clone();
        let mut result=HashSet::new();
        if below.is_empty(){return result}
        for b in self.bones.iter().rev(){
            if below.contains(&b.child){result.insert(b.id);below.insert(b.parent);}
        }
        for b in &self.bones {
            if above.contains(&b.parent){result.insert(b.id);above.insert(b.child);}
        }
        result
    }
}
