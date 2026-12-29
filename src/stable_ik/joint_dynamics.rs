//! Forward-only secondary dynamics for unclaimed Stable IK branches.
use super::{Model,Ray,wrap,Armature,Pose,Vec2};
use serde::{Serialize,Deserialize};
use std::collections::{HashMap,HashSet};
#[derive(Clone,Copy,Debug,PartialEq,Serialize,Deserialize)]
#[serde(default)]
pub struct Gravity {pub direction:f32,pub strength:f32}
impl Default for Gravity {fn default()->Self {Self{direction:0.,strength:1.}}}
#[derive(Clone,Copy)]
struct State {angle:f32,velocity:f32,head:Vec2,head_velocity:Vec2,owner:u64}
#[derive(Clone,Default)]
pub struct JointDynamics {states:HashMap<u64,State>}
impl JointDynamics {
    /// Apply after Stable IK and before skinning, once per timeline sample.
    /// Direction is degrees in screen coordinates; strength 1 = 980 units/s².
    pub fn apply(&mut self,arm:&Armature,pose:&mut Pose,gravity:Gravity,fps:f32) {
        if arm.t_pose || arm.bones.is_empty() {self.states.clear();return}
        let dt=1./fps.max(1.);
        let dir=if gravity.direction.is_finite(){gravity.direction.to_radians()}else{0.};
        let g=if gravity.strength.is_finite(){gravity.strength.max(0.)}else{1.};
        let gravity=Vec2::new(dir.sin(),dir.cos())*(980.*g);
        let model=Model::new(arm,0.);
        let mut rays=vec![Ray::default();arm.bones.len()];
        model.fk(pose,&mut rays);
        let mut blocked=HashSet::new();
        for (&joint,style) in &arm.joint_styles {
            if style.dynamic && arm.joint_effectors.iter().any(|e|arm.branch(joint).contains(&e.joint)) {blocked.insert(joint);}
        }
        let mut owners=vec![None;arm.bones.len()];
        let mut live=HashSet::new();
        for (i,b) in arm.bones.iter().enumerate() {
            let own=arm.joint_styles.get(&b.parent).filter(|s|s.dynamic);
            owners[i]=if own.is_some(){(!blocked.contains(&b.parent)).then_some(b.parent)}else{model.parent[i].and_then(|p|owners[p])};
            let Some(owner)=owners[i] else{continue};
            let style=&arm.joint_styles[&owner];
            let mass=if style.mass.is_finite(){style.mass.max(0.001)}else{1.};
            let stiffness=if style.stiffness.is_finite(){style.stiffness.max(0.)}else{1.};
            let damp=if style.damp.is_finite(){style.damp.clamp(0.,1.)}else{0.9};
            let len=model.rest[i].length().max(1.);
            let rest_angle=model.rest[i].y.atan2(model.rest[i].x);
            let authored=pose.0[i].angle;
            let carrier=rays[i].rotation-authored;
            let target=carrier+authored+rest_angle;
            let head=rays[i].head;
            live.insert(b.id);
            let fresh=self.states.get(&b.id).is_none_or(|s|s.owner!=owner);
            let state=self.states.entry(b.id).or_insert(State{angle:target,velocity:0.,head,head_velocity:Vec2::ZERO,owner});
            if state.owner!=owner {*state=State{angle:target,velocity:0.,head,head_velocity:Vec2::ZERO,owner};}
            if fresh {continue}
            let hv=(head-state.head)*(1./dt);
            let acceleration=(hv-state.head_velocity)*(1./dt);
            let force=gravity-acceleration;
            let steps=(dt*240.).ceil().clamp(1.,240.) as usize;
            let h=dt/steps as f32;
            for _ in 0..steps {
                let (sin,cos)=state.angle.sin_cos();
                let torque=(cos*force.y-sin*force.x)/len;
                let a=torque+wrap(target-state.angle)*36.*stiffness/mass;
                state.velocity=(state.velocity+a.clamp(-2000.,2000.)*h)*damp.powf(h*24.);
                state.velocity=state.velocity.clamp(-30.,30.);
                state.angle+=state.velocity*h;
                let local=authored+wrap(state.angle-target);
                let allowed=b.allow(local);
                if (allowed-local).abs()>1e-5 {state.angle=carrier+rest_angle+allowed;state.velocity=0.;}
            }
            pose.0[i].angle=b.allow(authored+wrap(state.angle-target));
            state.head=head;state.head_velocity=hv;
            model.fk(pose,&mut rays);
        }
        self.states.retain(|id,_|live.contains(id));
    }
}
