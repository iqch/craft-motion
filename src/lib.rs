//! Shared 2D rig, IK, muscle, binding and deformation algorithms.
mod geom;
pub use geom::Vec2;
pub type ElementId=u64;
mod constraints;
pub mod armature;
pub use armature::*;
pub mod classic_ik;
pub mod stable_ik;
pub mod pushup;
pub mod curves;
pub mod skin;
mod scene_skin;
pub mod skin_mush;
pub mod weights;
use serde::{Deserialize,Serialize};

#[derive(Clone,Debug,PartialEq,Serialize,Deserialize)]
pub struct Effector {
    #[serde(default)] pub name:String,
    pub joint:u64, pub pos:Vec2, pub strength:f32, pub scale:f32,
    pub rotation:f32, pub orient:bool, pub color:[u8;3],
}
fn mix(a:f32,b:f32,t:f32)->f32 {a+(b-a)*t}
fn tint(a:[u8;3],b:[u8;3],t:f32)->[u8;3] {std::array::from_fn(|i|mix(a[i] as f32,b[i] as f32,t).round() as u8)}

impl Effector {
    pub fn display_name(&self)->String { if self.name.is_empty(){format!("Effector_{}",self.joint)}else{normalize_rig_identifier(&self.name)} }
}
