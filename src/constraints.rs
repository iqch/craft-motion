/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! scene_constraints {
    () => {
    /// Physical angle springs are undirected links. The only designated
    /// endpoints are the mathematical `first` and `second` in the signed
    /// angular difference; no bone is a permanent driver or follower.
    /// Multiple links may meet on one bone or one joint. Solve them together
    /// by bounded Gauss-Seidel sweeps rather than a one-way dependency tree.
    fn project_pose<'a>(&self, pose: &'a Pose, use_pins: bool) -> Cow<'a, Pose> {
        if self.t_pose || pose.0.first().is_some_and(|j| j.stable_resolved) { return Cow::Borrowed(pose); }
        let has_springs = self.angle_links.iter().any(|link| link.enabled && link.stiffness > 0.0);
        let has_constraints = use_pins && self.is_layer_rig() && (!self.pinned_joints.is_empty() || !self.sticky_joints.is_empty() || self.bones.iter().any(legacy_pin));
        if !has_springs && !has_constraints { return Cow::Borrowed(pose); }
        let mut result = pose.allowed(self);
        // Hard pins trump springs: any incoming bone on a pinned joint's
        // ancestry must retain its T-pose angle. This set is also respected
        // during each spring sweep, not only during final projection.
        let mut frozen = HashSet::<BoneId>::new();
        let mut pinned_roots = HashSet::<ElementId>::new();
        if has_constraints {
            for joint in self.pinned_joints.iter().chain(self.bones.iter().filter(|b|legacy_pin(b)).map(|b|&b.child)) {
                if !self.contains(*joint) { continue; }
                let mut current = *joint;
                for _ in 0..self.bones.len() {
                    let Some(incoming) = self.bone_into(current).filter(|bone| is_layer_bone(bone)) else { break };
                    frozen.insert(incoming.id);
                    current = incoming.parent;
                }
                pinned_roots.insert(current);
            }
        }
        // Apply Sticky to the free branches before they respond to IK.
        // Only actual pins reset angles. An IK boundary holds its solved bend.
        let driven: HashSet<_> = pose.0.iter().filter(|j| j.effector_driven).map(|j| j.bone).collect();
        let driven_roots: HashSet<_> = pose.0.iter().filter(|j| j.effector_slide).filter_map(|j| self.bone(j.bone).map(|b| b.parent)).collect();
        let project = |result: &mut Pose| {
            if !has_constraints { return; }
            let mut soft = HashMap::<BoneId, f32>::new();
            let mut sticky_roots = HashMap::<ElementId, f32>::new();
            for item in &self.sticky_joints {
                if self.joint_pinned(item.joint) || !self.contains(item.joint) { continue; }
                let strength = if item.strength.is_finite() { item.strength.clamp(0.0, 0.99) } else { 0.0 };
                if strength == 0.0 { continue; }
                let mut current = item.joint;
                for _ in 0..self.bones.len() {
                    let Some(incoming) = self.bone_into(current).filter(|bone| is_layer_bone(bone)) else { break };
                    soft.entry(incoming.id).and_modify(|value| *value = (*value).max(strength)).or_insert(strength);
                    current = incoming.parent;
                }
                sticky_roots.entry(current).and_modify(|value| *value = (*value).max(strength)).or_insert(strength);
            }
            for b in self.bones.iter().filter(|b| is_layer_bone(b)) {
                if frozen.contains(&b.id) { result.set(b.id, 0.0); }
                else if let Some(strength) = soft.get(&b.id).filter(|_| !driven.contains(&b.id)) {
                    let softened = b.allow(result.angle(b.id) * (1.0 - strength));
                    result.set(b.id, softened);
                }
                if self.bone_into(b.parent).is_none() {
                    let strength = if pinned_roots.contains(&b.parent) { 1.0 } else if driven_roots.contains(&b.parent) { 0.0 } else { sticky_roots.get(&b.parent).copied().unwrap_or(0.0) };
                    if strength > 0.0 {
                        let slide = result.slide(b.id) * (1.0 - strength);
                        result.set_slide(b.id, slide);
                    }
                }
            }
        };
        if !driven.is_empty() { project(&mut result); }
        if has_springs {
            let sweeps = 24u32;
            for _ in 0..sweeps {
                let mut largest_step = 0.0f32;
                for link in &self.angle_links {
                    if !link.enabled || link.stiffness <= 0.0 { continue; }
                    let Some((joint, first, second, rest)) = self.angle_link_geometry(link.first, link.second) else { continue };
                    if joint != link.joint { continue; }
                    let (Some(a), Some(b)) = (self.bone(first), self.bone(second)) else { continue };
                    let sibling = a.parent == joint && b.parent == joint;
                    let first_incoming = a.child == joint && b.parent == joint;
                    let second_incoming = b.child == joint && a.parent == joint;
                    if !sibling && !first_incoming && !second_incoming { continue; }
                    // Outward-facing world angles: for siblings, both local
                    // angles contribute. At a parent/child joint only the
                    // outgoing local bend changes the *relative* angle.
                    let relative = if sibling { result.angle(second) - result.angle(first) }
                        else if first_incoming { result.angle(second) }
                        else { -result.angle(first) };
                    // Subdivide stiffness across sweeps: independent links
                    // converge together without turning a soft spring into a
                    // rigid one merely because it is iterated 24 times.
                    let strength = 1.0 - (1.0 - link.stiffness.clamp(0.0, 1.0)).powf(1.0 / sweeps as f32);
                    let correction = wrapped_angle(link.rest_angle - rest - relative) * strength;
                    if !correction.is_finite() || correction.abs() <= 1e-6 { continue; }
                    let first_free = !frozen.contains(&first) && !driven.contains(&first);
                    let second_free = !frozen.contains(&second) && !driven.contains(&second);
                    let (da, db) = if sibling {
                        match (first_free, second_free) {
                            (true, true) => (-correction * 0.5, correction * 0.5),
                            (true, false) => (-correction, 0.0),
                            (false, true) => (0.0, correction),
                            (false, false) => (0.0, 0.0),
                        }
                    } else if first_incoming {
                        // Turning the incoming bone turns BOTH rays equally;
                        // compensate with the outgoing local angle so both
                        // world-space rays share the correction.
                        if second_free { (if first_free { -correction * 0.5 } else { 0.0 }, correction) }
                        else { (0.0, 0.0) }
                    } else if first_free {
                        (-correction, if second_free { correction * 0.5 } else { 0.0 })
                    } else { (0.0, 0.0) };
                    if da != 0.0 {
                        let before = result.angle(first);
                        let next = a.allow(before + da);
                        result.set(first, next);
                        largest_step = largest_step.max((next - before).abs());
                    }
                    if db != 0.0 {
                        let before = result.angle(second);
                        let next = b.allow(before + db);
                        result.set(second, next);
                        largest_step = largest_step.max((next - before).abs());
                    }
                }
                if largest_step < 1e-5 { break; }
            }
        }
        if driven.is_empty() { project(&mut result); }
        Cow::Owned(result)
    }

    pub fn joint_pinned(&self, joint: ElementId) -> bool {
        self.pinned_joints.contains(&joint) || self.bones.iter().any(|b| b.child == joint && legacy_pin(b))
    }

    pub fn set_joint_pin(&mut self, joint: ElementId, pinned: bool) {
        self.pinned_joints.retain(|j| *j != joint);
        if pinned {
            self.pinned_joints.push(joint);
            self.sticky_joints.retain(|item| item.joint != joint);
        }
        // Keep legacy storage inert on a newly edited rig.
        for b in &mut self.bones { if b.child == joint { clear_legacy_pin(b); } }
    }

    pub fn joint_stickiness(&self, joint: ElementId) -> Option<f32> {
        self.sticky_joints.iter().find(|item| item.joint == joint).map(|item| item.strength)
    }

    pub fn set_joint_sticky(&mut self, joint: ElementId, strength: Option<f32>) {
        self.sticky_joints.retain(|item| item.joint != joint);
        if let Some(strength) = strength.filter(|v| v.is_finite() && *v > 0.0) {
            self.set_joint_pin(joint, false);
            self.sticky_joints.push(StickyJoint { joint, strength: strength.clamp(0.01, 0.99) });
        }
    }

    pub(crate) fn root_pinned(&self, root: ElementId) -> bool {
        self.joint_pinned(root) || self.bones.iter().any(|b| self.joint_pinned(b.child)
            && self.chain(b.id).last().is_some_and(|r| r.parent == root))
    }

    };
}
