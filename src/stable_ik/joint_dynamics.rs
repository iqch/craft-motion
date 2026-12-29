//! Forward-only secondary dynamics for unclaimed Stable IK branches.
use super::{Model,Ray,wrap,Armature,Pose,Vec2};
use serde::{Serialize,Deserialize};
use std::collections::{BTreeMap,HashMap,HashSet};
#[derive(Clone,Copy,Debug,PartialEq,Serialize,Deserialize)]
#[serde(default)]
pub struct Gravity {pub direction:f32,pub strength:f32}
impl Default for Gravity {fn default()->Self {Self{direction:0.,strength:1.}}}
/// Normalized AC settings. Zero strength or full damping disables this contribution.
#[derive(Clone,Copy,Default,Debug,PartialEq,Serialize,Deserialize)]
#[serde(default)]
pub struct BoneSpring {pub strength:f32,pub damping:f32}

#[derive(Clone,Copy)]
struct State {extension:f32,speed:f32,angle:f32,velocity:f32,head:Vec2,head_velocity:Vec2,owner:Option<u64>,target:f32}
#[derive(Clone,Default)]
pub struct JointDynamics {states:HashMap<u64,State>}
impl JointDynamics {
    /// Apply after Stable IK and before skinning, once per timeline sample.
    /// Direction is degrees in screen coordinates; strength 1 = 980 units/s².
    pub fn apply(&mut self,arm:&Armature,pose:&mut Pose,gravity:Gravity,fps:f32) {
        self.apply_with_springs(arm,pose,gravity,fps,&BTreeMap::new());
    }

    /// Integrate joint and per-bone torques on the same world angle.
    pub fn apply_with_springs(&mut self,arm:&Armature,pose:&mut Pose,gravity:Gravity,fps:f32,
                              springs:&BTreeMap<u64,BoneSpring>) {
        self.integrate(arm,pose,gravity,fps,springs,false);
    }

    /// Linear bone springs. Joint dynamics alone controls rotation.
    /// Supply the current IK pose in parent-first order, never the last display pose.
    pub fn apply_axial(&mut self,arm:&Armature,pose:&mut Pose,gravity:Gravity,fps:f32,
                       springs:&BTreeMap<u64,BoneSpring>) {
        self.integrate(arm,pose,gravity,fps,springs,true);
    }

    fn integrate(&mut self,arm:&Armature,pose:&mut Pose,gravity:Gravity,fps:f32,
                 springs:&BTreeMap<u64,BoneSpring>,axial:bool) {
        for j in &mut pose.0 {j.axial_strain=0.;}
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
            let owner=owners[i];
            let spring=springs.get(&b.id).filter(|s|s.strength.is_finite() && s.strength>0.
                && s.damping.is_finite() && s.damping<1.
                && (arm.joint_effectors.is_empty() || {
                    let branch=arm.branch(b.child);
                    !arm.joint_effectors.iter().any(|e|branch.contains(&e.joint))
                }));
            if owner.is_none() && spring.is_none(){continue}
            let (mass,stiffness,damp)=if let Some(j)=owner {
                let style=&arm.joint_styles[&j];
                (if style.mass.is_finite(){style.mass.max(0.001)}else{1.},
                 if style.stiffness.is_finite(){style.stiffness.max(0.)}else{1.},
                 if style.damp.is_finite(){style.damp.clamp(0.,1.)}else{0.9})
            }else{(1.,0.,1.)};
            let len=model.rest[i].length().max(1.);
            let rest_angle=model.rest[i].y.atan2(model.rest[i].x);
            let authored=pose.0[i].angle;
            let carrier=rays[i].rotation-authored;
            let target=carrier+authored+rest_angle;
            let head=rays[i].head;
            live.insert(b.id);
            let fresh=self.states.get(&b.id).is_none_or(|s|s.owner!=owner);
            let state=self.states.entry(b.id).or_insert(State{extension:0.,speed:0.,angle:target,velocity:0.,head,head_velocity:Vec2::ZERO,owner,target});
            if state.owner!=owner {*state=State{extension:0.,speed:0.,angle:target,velocity:0.,head,head_velocity:Vec2::ZERO,owner,target};}
            if fresh {continue}
            let hv=(head-state.head)*(1./dt);
            let acceleration=(hv-state.head_velocity)*(1./dt);
            let force=if owner.is_some(){gravity-acceleration}else{Vec2::ZERO-acceleration};
            let travel=wrap(target-state.target);
            let (k,c)=spring.map_or((0.,0.),|s|{
                let w=std::f32::consts::PI*20f32.powf(s.strength.min(1.))/mass.sqrt();
                let d=s.damping.max(0.);
                (w*w,w*d/(1.-d))
            });
            let stretch=axial && spring.is_some();
            let angular=!axial && spring.is_some();
            if !stretch {state.extension=0.;state.speed=0.;}
            let steps=(dt*240.).ceil().clamp(1.,240.) as usize;
            let h=dt/steps as f32;
            for step in 1..=steps {
                let (sin,cos)=state.angle.sin_cos();
                if stretch {
                    // Project moving-pivot acceleration onto the current bone.
                    // Backward Euler for the elastic and viscous terms.
                    let along=cos*force.x+sin*force.y;
                    state.speed=(state.speed+h*(along-k*state.extension))/(1.+h*c+h*h*k);
                    let next=state.extension+h*state.speed;
                    state.extension=next.clamp(-0.35*len,0.5*len);
                    if next!=state.extension {state.speed=0.;}
                }
                if axial && owner.is_none() {
                    state.angle=target;
                    state.velocity=0.;
                    continue
                }
                let torque=(cos*force.y-sin*force.x)/len;
                let goal=if angular{state.target+travel*(step as f32/steps as f32)}else{target};
                let a=torque+wrap(goal-state.angle)*36.*stiffness/mass;
                state.velocity=(state.velocity+a.clamp(-2000.,2000.)*h)*damp.powf(h*24.);
                if angular {
                    // Implicit spring, damping relative to the moving IK target.
                    state.velocity=(state.velocity+h*(k*wrap(goal-state.angle)+c*travel/dt))
                        /(1.+h*c+h*h*k);
                }
                state.velocity=state.velocity.clamp(-30.,30.);
                state.angle+=state.velocity*h;
                let local=authored+wrap(state.angle-goal);
                let allowed=b.allow(local);
                if (allowed-local).abs()>1e-5 {state.angle=goal-authored+allowed;state.velocity=0.;}
            }
            pose.0[i].axial_strain=state.extension/len;
            pose.0[i].angle=b.allow(authored+wrap(state.angle-target));
            state.target=target;state.head=head;state.head_velocity=hv;
            model.fk(pose,&mut rays);
        }
        self.states.retain(|id,_|live.contains(id));
    }
}
