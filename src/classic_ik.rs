//! Classic CCD, specialized for CM rigs and for hosts with scene transforms.
//! The scene host supplies its own pin policy, transforms and rest geometry.
/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! scene_fk {
    () => { $crate::scene_fk!(@with |_: &Armature, _: &Bone, _: &Pose, _: Vec2, wc: Affine| (wc, wc)); };
    (@with $stretch:expr) => {
/// `R(angle)` about point `j`.
pub(crate) fn turn_about(j: Vec2, angle: f32) -> Affine {
    Affine::translate(j.x, j.y).mul(&Affine::rotate(angle)).mul(&Affine::translate(-j.x, -j.y))
}

fn wrapped_angle(value: f32) -> f32 {
    (value + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

/// A LayerRig joint is a topological node, not an independently sliding
/// endpoint of every incident bone. Only a root may translate; all its outgoing
/// bones use the SAME slide. For children, the parent bone's tail is the unique
/// authoritative location of the shared joint, even for old mismatched files.
pub(crate) fn layer_rig_rest_anchor(arm: &Armature, b: &Bone) -> Vec2 {
    arm.bone_into(b.parent).filter(|parent| parent.layer_joint).map_or_else(
        || arm.bones.iter().find(|root| root.layer_joint && root.parent == b.parent).map_or(b.head, |root| root.head),
        |parent| parent.tail,
    )
}

// Topology stays fixed during a solve. Keep the first outgoing bone as
// the shared root driver even when solving a different branch.
/// Forward kinematics: the transform (in the layer's space) of every instance in `elements`
/// once `pose` turns the armature's joints. A root keeps its own transform; a child is placed
/// from its parent: `R_joint(angle) · parent · rest`. An instance whose parent isn't on the
/// keyframe keeps its own transform. A shape armature's joint nodes (ADR 0071) are placed
/// the same way from the shape's transform.
pub fn place(arm: &Armature, elements: &[Arc<Element>], pose: &Pose) -> HashMap<ElementId, Affine> {
    let resolved = arm.constrained_pose(pose);
    let pose = resolved.as_ref();
    let mut world: HashMap<ElementId, Affine> = elements.iter().map(|e| (e.id, e.transform)).collect();
    let mut skin_world = HashMap::new();
    for b in &arm.bones {
        // Native rigs have one identity root joint in the armature coordinate system.
        // No proxy element is inserted in any keyframe or saved document.
        if (b.native.is_some() || b.layer_joint) && arm.bone_into(b.parent).is_none() { world.entry(b.parent).or_insert(Affine::IDENTITY); }
        let Some(wp) = world.get(&b.parent).copied() else { continue };
        // Shape and native joints are virtual; normal rigid children must exist.
        if b.shape.is_none() && b.native.is_none() && !b.layer_joint && !world.contains_key(&b.child) {
            continue;
        }
        let (head, wc, _) = if b.layer_joint { layer_rig_joint(arm, b, &wp, pose) } else {
            let (head, child) = joint(b, &wp, b.allow(pose.angle(b.id)), b.allow_slide(pose.slide(b.id)));
            (head, child, b.allow_slide(pose.slide(b.id)))
        };
        let (carrier, skin) = ($stretch)(arm, b, pose, head, wc);
        if carrier.is_finite() && skin.is_finite() {
            world.insert(b.child, carrier);
            skin_world.insert(b.child, skin);
        }
    }
    world.extend(skin_world);
    world
}

/// The layer-space step a joint slides by `s` (pixels along its parent `wp`'s x and y axes).
/// Exactly zero for no slide.
pub fn slide_step(wp: &Affine, s: Vec2) -> Vec2 {
    if s == Vec2::ZERO {
        return Vec2::ZERO;
    }
    let (ex, ey) = slide_axes(wp);
    ex * s.x + ey * s.y
}

/// The unit directions a joint on parent `wp` slides along: its x and y axes in layer space.
pub fn slide_axes(wp: &Affine) -> (Vec2, Vec2) {
    let ex = wp.apply_vector(Vec2::new(1.0, 0.0)).normalized();
    let ey = wp.apply_vector(Vec2::new(0.0, 1.0)).normalized();
    (if ex == Vec2::ZERO { Vec2::new(1.0, 0.0) } else { ex }, if ey == Vec2::ZERO { Vec2::new(0.0, 1.0) } else { ey })
}

/// One joint of forward kinematics: where bone `b`'s joint is and the transform of what it
/// moves, from its parent's transform `wp`, joint angle `a` and slide `s` (both as the joint
/// allows them). Without a slide this is exactly ADR 0043's `R_joint(a) · wp · rest`.
pub fn joint(b: &Bone, wp: &Affine, a: f32, s: Vec2) -> (Vec2, Affine) {
    let d = slide_step(wp, s);
    let base = wp.mul(&b.rest);
    if d == Vec2::ZERO {
        let j = wp.apply(b.head);
        return (j, turn_about(j, a).mul(&base));
    }
    let j = wp.apply(b.head) + d;
    (j, turn_about(j, a).mul(&Affine::translate(d.x, d.y).mul(&base)))
}

/// Every bone's joint and end with the instances in `elements` placed as they show (posed:
/// what [`crate::evaluate_layer_elements`] gives on an armature layer).
pub fn bones_at(arm: &Armature, elements: &[Arc<Element>], pose: &Pose) -> Vec<BoneAt> {
    let resolved = arm.constrained_pose(pose);
    let pose = resolved.as_ref();
    // The elements are where they show. Joint nodes inside shapes are no elements: forward
    // kinematics places them from what they hang from.
    let mut world: HashMap<ElementId, Affine> = elements.iter().map(|e| (e.id, e.transform)).collect();
    let mut skin_world = HashMap::new();
    for b in arm.bones.iter().filter(|b| b.shape.is_some() || b.native.is_some() || b.layer_joint) {
        if (b.native.is_some() || b.layer_joint) && arm.bone_into(b.parent).is_none() { world.entry(b.parent).or_insert(Affine::IDENTITY); }
        let Some(wp) = world.get(&b.parent).copied() else { continue };
        let (head, wc, _) = if b.layer_joint { layer_rig_joint(arm, b, &wp, pose) } else {
            let (head, child) = joint(b, &wp, b.allow(pose.angle(b.id)), b.allow_slide(pose.slide(b.id)));
            (head, child, b.allow_slide(pose.slide(b.id)))
        };
        let (carrier, skin) = ($stretch)(arm, b, pose, head, wc);
        if carrier.is_finite() && skin.is_finite() {
            world.insert(b.child, carrier);
            skin_world.insert(b.child, skin);
        }
    }
    arm.bones
        .iter()
        .filter_map(|b| {
            let (wp, wc) = (world.get(&b.parent)?, world.get(&b.child)?);
            let (head, slide) = if b.layer_joint {
                let (head, _, slide) = layer_rig_joint(arm, b, wp, pose);
                (head, slide)
            } else {
                let slide = b.allow_slide(pose.slide(b.id));
                (wp.apply(b.head) + slide_step(wp, slide), slide)
            };
            let tail = skin_world.get(&b.child).unwrap_or(wc).apply(b.tail);
            let tangent = (tail - head).normalized();
            let tangent = if tangent == Vec2::ZERO { Vec2::new(1.0, 0.0) } else { tangent };
            let pushup = if b.layer_joint { arm.joint_pushup(b.parent) } else { b.pushup };
            let (along, normal, scale) = pushup.allowed(pose.pushup(b.id).0, pose.pushup(b.id).1, pose.pushup(b.id).2);
            Some(BoneAt { id: b.id, head, tail, angle: b.allow(pose.angle(b.id)), slide,
                pushup_center: head + tangent * along + tangent.perp() * normal,
                pushup_radius: pushup.radius * scale,
                pushup_base: pushup.radius,
                pushup_falloff_radius: pushup.falloff(),
                pushup_enabled: pushup.enabled, reaction: None,
            })
        })
        .collect()
}


    };
}
/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! classic_ik_kernel {
    () => {
#[derive(Clone, Copy)]
struct RigStep<'a> {
    bone: &'a Bone,
    driver: &'a Bone,
    root: bool,
}

impl<'a> RigStep<'a> {
    fn new(arm: &'a Armature, bone: &'a Bone) -> Self {
        let incoming = arm.bone_into(bone.parent).filter(|b| is_layer_bone(&b));
        let driver = incoming.or_else(|| arm.bones.iter().find(|b| is_layer_bone(&b) && b.parent == bone.parent)).unwrap_or(bone);
        Self { bone, driver, root: incoming.is_none() }
    }

    fn anchor(self) -> Vec2 {
        if self.root { self.driver.head } else { self.driver.tail }
    }

    fn slide(self, pose: &Pose) -> Vec2 {
        if self.root { self.driver.allow_slide(pose.slide(self.driver.id)) } else { Vec2::ZERO }
    }
}

fn layer_rig_joint(arm: &Armature, b: &Bone, wp: &Affine, pose: &Pose) -> (Vec2, Affine, Vec2) {
    place_step(RigStep::new(arm, b), wp, pose)
}

fn place_step(step: RigStep<'_>, wp: &Affine, pose: &Pose) -> (Vec2, Affine, Vec2) {
    let b = step.bone;
    let anchor = step.anchor();
    let slide = step.slide(pose);
    let turn = pose.0.iter().find(|v| v.bone == step.driver.id)
        .map_or(0.0, |v| if step.root { v.root_turn } else { v.turn });
    let offset = slide_step(wp, slide);
    let center = wp.apply(anchor) + offset;
    // LayerRig's rest coordinates are in a single stage space; the bone's
    // rest transform cannot provide an alternative disconnected topology.
    let child = turn_about(center, b.allow(pose.angle(b.id)) + turn).mul(&Affine::translate(offset.x, offset.y).mul(wp));
    (center, child, slide)
}

/// IK stops once the effector is this close to its target (layer units, pixels).
pub const IK_TOLERANCE: f32 = 0.01;
/// Most CCD sweeps one solve takes.
pub const IK_SWEEPS: usize = 2048;
/// First try to preserve the direction of every bone within a quarter turn of the input pose.
const IK_PREFERRED_TURN: f32 = std::f32::consts::FRAC_PI_2;
/// Small per-sweep angular steps avoid a CCD jump between mirrored elbow branches.
const IK_MAX_STEP: f32 = 0.35;
/// How often a stalled solve gently unlocks a collinear chain, in radians.
const IK_KICKS: usize = 4;
const IK_KICK: f32 = 0.16;
/// The historical CCD perturbation is intentionally unchanged.
const IK_LEGACY_KICK: f32 = 0.3;
/// Configurations within half a stage pixel are equivalent for candidate ranking.
const IK_SELECTION_TOLERANCE: f32 = 0.5;
/// The bones a drag of bone `id` may turn: `id` and the bones it hangs from, up to the first
/// that must stay put: a pinned bone, or one a pinned bone hangs from (turning it would move
/// the pinned bone).
pub fn movable_chain(arm: &Armature, id: BoneId) -> Vec<&Bone> {
    let frozen: HashSet<BoneId> = arm.bones.iter().filter(|b| arm.joint_pinned(b.child)).flat_map(|p| arm.chain(p.id)).map(|b| b.id).collect();
    arm.chain(id).into_iter().take_while(|b| !frozen.contains(&b.id)).collect()
}

/// Inverse kinematics: bring a point in a bone's child space to a layer-space target. The
/// supplied `pose` is the continuity reference; it is not replaced by the T-pose when solving
/// a new keyframe. Hard pins, angle limits and the historical instance/shape skeletons work as
/// before. Preferred solutions preserve both local angles and world-space bone directions.
pub fn solve(arm: &Armature, elements: &[Arc<Element>], pose: &Pose, id: BoneId, local: Vec2, target: Vec2) -> Option<Solved> {
    solve_limited(arm, elements, pose, id, local, target, IK_SWEEPS)
}

// Include fixed ancestors above the movable chain. Constraints still
// see the entire rig, but only ancestors contribute to this endpoint.
fn ik_endpoint<'a>(arm: &'a Armature, elements: &'a [Arc<Element>], bone: &'a Bone, local: Vec2)
    -> impl Fn(&Pose) -> Option<(HashMap<ElementId, Affine>, Vec2)> + 'a
{
    let path = if is_layer_bone(&bone) && elements.is_empty() {
        let chain = arm.chain(bone.id);
        if chain.iter().all(|b| is_layer_bone(&b)) && chain.last().is_some_and(|b| arm.bone_into(b.parent).is_none()) {
            chain.into_iter().rev().map(|b| RigStep::new(arm, b)).collect::<Vec<_>>()
        } else { Vec::new() }
    } else { Vec::new() };
    move |pose| {
        if path.is_empty() {
            let world = place(arm, elements, pose);
            let endpoint = world.get(&bone.child)?.apply(local);
            return Some((world, endpoint));
        }
        let resolved = arm.constrained_pose(pose);
        let mut world = HashMap::with_capacity(path.len());
        let mut wp = Affine::IDENTITY;
        for &step in &path {
            world.insert(step.bone.parent, wp);
            wp = place_step(step, &wp, &resolved).1;
            if !wp.is_finite() { return None; }
        }
        Some((world, wp.apply(local)))
    }
}

/// Bounded IK for procedural effectors. The same continuity-aware solver is used for interactive
/// drags and for clip-driven targets, but procedural evaluations have a smaller iteration budget.
pub fn solve_limited(arm: &Armature, elements: &[Arc<Element>], pose: &Pose, id: BoneId, local: Vec2, target: Vec2, max_sweeps: usize) -> Option<Solved> {
    solve_limited_with_links(arm, elements, pose, id, local, target, max_sweeps, &arm.angle_links)
}

pub(crate) fn solve_limited_with_links(arm: &Armature, elements: &[Arc<Element>], pose: &Pose, id: BoneId, local: Vec2, target: Vec2, max_sweeps: usize, links: &[AngleLink]) -> Option<Solved> {
    let bone = arm.bone(id)?;
    if !(local.x.is_finite() && local.y.is_finite() && target.x.is_finite() && target.y.is_finite()) {
        return None;
    }
    let chain = movable_chain(arm, id);
    let effector = ik_endpoint(arm, elements, bone, local);
    let reference = pose.allowed(arm);
    let start = effector(&reference)?.1;
    if chain.is_empty() {
        let error = start.distance(target);
        return Some(Solved { pose: reference, error, chain: 0 });
    }
    if !arm.is_layer_rig() {
        let (mut output, mut error) = ccd_legacy(arm, &chain, &effector, reference, target, false, max_sweeps);
        if error > IK_TOLERANCE && chain.iter().any(|b| b.slides() && (!is_layer_bone(&b) || arm.bone_into(b.parent).is_none())) {
            let (next, miss) = ccd_legacy(arm, &chain, &effector, output.clone(), target, true, max_sweeps);
            if miss < error { (output, error) = (next, miss); }
        }
        return Some(Solved { pose: output, error, chain: chain.len() });
    }

    // The first candidate is warm-started from the pose being edited. A ninety-degree trust
    // region keeps CCD's singularity kicks from jumping to a mirrored configuration.
    let mut candidates = Vec::<(Pose, f32)>::new();
    candidates.push(ccd(arm, &chain, &effector, reference.clone(), &reference, target, false, max_sweeps, Some(IK_PREFERRED_TURN)));
    let primary_error = candidates[0].1;
    let primary_turn = chain.iter().map(|b| wrapped_angle(candidates[0].0.angle(b.id) - reference.angle(b.id)).abs()).fold(0.0f32, f32::max);

    // If the first branch stalls or bends close to the trust boundary, try both elbow signs.
    // These are *bounded* restarts, not random kicks or a reset to the T-pose. Never visit an
    // unrelated branch while ordinary small moves already reach their targets smoothly.
    if max_sweeps > 0 && (primary_error > IK_SELECTION_TOLERANCE || primary_turn > IK_PREFERRED_TURN * 0.75) {
        let mut seeds = Vec::with_capacity(4);
        let indices = [0usize, chain.len() / 2];
        for (which, index) in indices.into_iter().enumerate() {
            if which == 1 && index == indices[0] { continue; }
            let b = chain[index];
            for sign in [-1.0f32, 1.0] {
                let mut seed = reference.clone();
                let next = b.allow(reference.angle(b.id) + sign * 0.28);
                if next == reference.angle(b.id) { continue; }
                seed.set(b.id, next);
                seeds.push(seed);
            }
        }
        let retry = |seed| ccd(arm, &chain, &effector, seed, &reference, target, false, max_sweeps.min(256), Some(IK_PREFERRED_TURN));
        // Indexed collection preserves the original tie-breaking order.
        if seeds.len() > 1 && chain.len() >= 3 && max_sweeps >= 64 && rayon::current_num_threads() > 1 {
            use rayon::prelude::*;
            candidates.extend(seeds.into_par_iter().map(retry).collect::<Vec<_>>());
        } else {
            candidates.extend(seeds.into_iter().map(retry));
        }
    }

    // A genuinely large target displacement can require >90 degrees of articulation. Unlike a
    // hard angle limit, continuity is a preference; allow that move only when all nearby poses
    // still miss the target. Candidate scoring penalizes abrupt local *and world* flips.
    if candidates.iter().all(|(_, error)| *error > IK_SELECTION_TOLERANCE) && max_sweeps > 0 {
        candidates.push(ccd(arm, &chain, &effector, reference.clone(), &reference, target, false, max_sweeps, None));
    }

    let active: Vec<_> = links.iter().filter(|link| link.enabled && link.stiffness > 0.0
        && chain.iter().any(|b| b.parent == link.joint && (b.id == link.first || b.id == link.second))).collect();
    if !active.is_empty() && chain.len() >= 2 && max_sweeps > 0 {
        let primary = candidates[0].0.clone();
        spring_branches(arm, &chain, &effector, &primary, target, &mut candidates);
        if chain.len() > 2 {
            // Starting from the authored pose leaves the other hinges relaxed.
            spring_branches(arm, &chain, &effector, &reference, target, &mut candidates);
        }
        // Never exchange a reachable controller for lower spring energy.
        let closest = candidates.iter().map(|c| c.1).fold(f32::INFINITY, f32::min);
        if closest.is_finite() {
            candidates.retain(|c| c.1 <= IK_SELECTION_TOLERANCE.max(closest + 1e-4));
        }
    }
    if candidates.len() == 1 && candidates[0].1 <= IK_TOLERANCE {
        let (pose, error) = candidates.swap_remove(0);
        return Some(Solved { pose, error, chain: chain.len() });
    }
    let reference_bones = bones_at(arm, elements, &reference);
    let mut chosen = 0;
    let mut best_score = f32::INFINITY;
    for (i, (candidate, error)) in candidates.iter().enumerate() {
        let score = ik_candidate_cost(arm, elements, &chain, &reference, &reference_bones, &active, candidate, *error);
        if score < best_score {
            best_score = score;
            chosen = i;
        }
    }
    let (mut result, mut error) = candidates.swap_remove(chosen);

    // Preserve the existing rule: only use joint sliding if rotating cannot reach the target.
    // A LayerRig permits only shared root slide; the CCD slide branch enforces that invariant.
    if error > IK_SELECTION_TOLERANCE && chain.iter().any(|b| b.slides() && (!is_layer_bone(&b) || arm.bone_into(b.parent).is_none())) {
        let (alternative, miss) = ccd(arm, &chain, &effector, result.clone(), &reference, target, true, max_sweeps.min(256), Some(IK_PREFERRED_TURN));
        let selected_score = ik_candidate_cost(arm, elements, &chain, &reference, &reference_bones, &active, &result, error);
        let alternate_score = ik_candidate_cost(arm, elements, &chain, &reference, &reference_bones, &active, &alternative, miss);
        if alternate_score < selected_score {
            (result, error) = (alternative, miss);
        }
    }
    Some(Solved { pose: result, error, chain: chain.len() })
}

/// A clip-driven target is different from an interactive IK drag: at full
/// strength the controller is expected to stay attached throughout animation.
/// Keep the continuity-aware solve as the first choice, then prefer a closer
/// positional solution if it misses. A single free controller may also move its
/// unpinned root when no rotation of the chain can reach the target. Multiple
/// controllers cannot each translate the same root independently.
pub fn solve_effector_target(arm: &Armature, elements: &[Arc<Element>], pose: &Pose, id: BoneId, local: Vec2, target: Vec2, max_sweeps: usize, allow_root_slide: bool) -> Option<Solved> {
    solve_effector_target_with_links(arm, elements, pose, id, local, target, max_sweeps, allow_root_slide, &arm.angle_links)
}

pub(crate) fn solve_effector_target_with_links(arm: &Armature, elements: &[Arc<Element>], pose: &Pose, id: BoneId, local: Vec2, target: Vec2, max_sweeps: usize, allow_root_slide: bool, links: &[AngleLink]) -> Option<Solved> {
    let mut result = solve_limited_with_links(arm, elements, pose, id, local, target, max_sweeps, links)?;
    if !arm.is_layer_rig() || result.error <= IK_SELECTION_TOLERANCE { return Some(result); }
    let bone = arm.bone(id)?;
    let chain = movable_chain(arm, id);
    if chain.is_empty() { return Some(result); }
    let reference = pose.allowed(arm);
    let effector = ik_endpoint(arm, elements, bone, local);
    // An intentionally moving controller values an exact reachable target
    // more strongly than the ordinary pointer-drag solver's pose preference.
    // Warm-starting from that solver keeps the previous bend when possible.
    let (refined, miss) = ccd(arm, &chain, &effector, result.pose.clone(), &reference, target, false, max_sweeps.max(96), None);
    if miss.is_finite() && miss + 0.1 < result.error && (result.error > 4.0 || chain.iter().all(|b| wrapped_angle(refined.angle(b.id) - reference.angle(b.id)).abs() <= IK_PREFERRED_TURN)) {
        result.pose = refined;
        result.error = miss;
    }
    if result.error <= IK_SELECTION_TOLERANCE || !allow_root_slide { return Some(result); }
    let root = chain.last().copied()?;
    if !is_layer_bone(&root) || arm.bone_into(root.parent).is_some() || arm.joint_pinned(root.parent) { return Some(result); }
    // Root motion must never move a pinned descendant or fight another clip
    // controlling this rig. Non-root motion remains the first IK solution.
    if arm.bones.iter().any(|b| arm.joint_pinned(b.child) && arm.chain(b.id).last().is_some_and(|r| r.parent == root.parent)) { return Some(result); }
    let (_, current) = effector(&result.pose)?;
    let residual = target - current;
    let first_root = arm.bones.iter().find(|b| is_layer_bone(&b) && b.parent == root.parent)?;
    let slide = first_root.allow_slide(result.pose.slide(first_root.id) + residual);
    if slide != result.pose.slide(first_root.id) {
        for sibling in arm.bones.iter().filter(|b| is_layer_bone(&b) && b.parent == root.parent) {
            result.pose.set_slide(sibling.id, slide);
        }
        result.error = effector(&result.pose)?.1.distance(target);
    }
    Some(result)
}

// Rotate two pivots while keeping all intervening local angles fixed. The
// two circles give both bend signs, even if CCD already hit the target.
// Re-evaluate FK after limits and any interactive pose constraints.
fn spring_branches(arm: &Armature, chain: &[&Bone], effector: &Effector<'_>, seed: &Pose,
    target: Vec2, candidates: &mut Vec<(Pose, f32)>) {
    let Some((world, end)) = effector(seed) else { return };
    let pivot = |bone: &Bone| {
        let step = RigStep::new(arm, bone);
        world.get(&bone.parent).map(|wp| wp.apply(step.anchor()) + slide_step(wp, step.slide(seed)))
    };
    let root = chain.len() - 1;
    // Bound extra FK work on long chains while sampling both ends.
    let count = root.min(16);
    for sample in 0..count {
        let i = sample * (root - 1) / (count - 1).max(1);
        let distal = chain[i];
        let Some(elbow) = pivot(distal) else { continue };
        for j in [i + 1, root] {
            let proximal = chain[j];
            let Some(base) = pivot(proximal) else { continue };
            let (u, v, goal) = (elbow - base, end - elbow, target - base);
            let (a, b, d) = (u.length(), v.length(), goal.length());
            if a.min(b).min(d) > 1e-5 {
                let opening = ((d*d - a*a - b*b) / (2.0*a*b)).clamp(-1.0, 1.0).acos();
                let bend = u.cross(v).atan2(u.dot(v));
                let aim = u.cross(goal).atan2(u.dot(goal));
                for sign in [-1.0f32, 1.0] {
                    let theta = sign * opening;
                    let shoulder = aim - (b * theta.sin()).atan2(a + b * theta.cos());
                    let mut trial = seed.clone();
                    for (bone, by) in [(proximal, shoulder), (distal, theta - bend)] {
                        trial.set(bone.id, bone.allow(seed.angle(bone.id) + wrapped_angle(by)));
                    }
                    if let Some((_, at)) = effector(&trial) {
                        candidates.push((trial, at.distance(target)));
                    }
                    if opening.sin().abs() < 1e-6 { break; }
                }
            }
            if i + 1 == root { break; }
        }
    }
}

// Evaluate signed angles on the displayed rays. Incoming rays point back
// to their heads. This includes joint rotation channels and sibling links.
fn spring_cost(arm: &Armature, links: &[&AngleLink], shown: &[BoneAt]) -> f32 {
    let mut energy = 0.0;
    for link in links {
        let ray = |id: BoneId| {
            let bone = arm.bone(id)?;
            let at = shown.iter().find(|at| at.id == id)?;
            if bone.parent == link.joint { Some(at.tail - at.head) }
            else if bone.child == link.joint { Some(at.head - at.tail) }
            else { None }
        };
        let (Some(u), Some(v)) = (ray(link.first), ray(link.second)) else { continue };
        if u.length().min(v.length()) < 1e-5 { continue; }
        let strain = wrapped_angle(u.cross(v).atan2(u.dot(v)) - link.rest_angle);
        energy += link.stiffness.clamp(0.0, 1.0) * strain * strain;
    }
    energy
}

/// Stage-space pose comparison: local joint angles alone miss flips caused by an ancestor.
/// Evaluate the actual bone rays too, so a nearly unchanged endpoint never wins at the price
/// of a limb suddenly reversing its world-space direction. Angles beyond 90° have a much
/// steeper penalty, but are still available for genuinely large motions.
fn ik_candidate_cost(arm: &Armature, elements: &[Arc<Element>], chain: &[&Bone], reference: &Pose, reference_bones: &[BoneAt], links: &[&AngleLink], pose: &Pose, error: f32) -> f32 {
    if !error.is_finite() { return f32::INFINITY; }
    let shown = bones_at(arm, elements, pose);
    let mut deviation = 0.0f32;
    for b in chain {
        let local = (pose.angle(b.id) - reference.angle(b.id)).abs();
        deviation += local * local + 150.0 * (local - IK_PREFERRED_TURN).max(0.0).powi(2);
        let previous = reference_bones.iter().find(|at| at.id == b.id);
        let current = shown.iter().find(|at| at.id == b.id);
        if let (Some(a), Some(c)) = (previous, current) {
            let (u, v) = (a.tail - a.head, c.tail - c.head);
            if u.length() > 1e-6 && v.length() > 1e-6 {
                let direction = u.cross(v).atan2(u.dot(v)).abs();
                deviation += 0.5 * direction * direction + 150.0 * (direction - IK_PREFERRED_TURN).max(0.0).powi(2);
            }
        }
    }
    // Once the effector is within a sub-pixel distance, select the least distorted solution
    // instead of chasing an irrelevant extra 0.01 px at the expense of a flipped elbow.
    let miss = (error - IK_SELECTION_TOLERANCE).max(0.0);
    // Keep the historical continuity penalty for unsprung chains. With
    // springs, bound the flip penalty so a 90-degree crossing cannot
    // overwhelm a stiff link. Weak springs still favour continuity.
    let cost = if links.is_empty() { miss * miss + deviation } else {
        let stiffness = links.iter().map(|l| l.stiffness).fold(0.0f32, f32::max).clamp(0.0, 1.0);
        let continuity = deviation / (1.0 + stiffness * deviation);
        miss * miss + continuity + 16.0 * spring_cost(arm, links, &shown)
    };
    if cost.is_finite() { cost } else { f32::INFINITY }
}

/// The effector (with every instance's placement) for a pose; see [`solve`].
type Effector<'a> = dyn Fn(&Pose) -> Option<(HashMap<ElementId, Affine>, Vec2)> + 'a;

/// Unmodified R172 solver for historical instance/shape armatures. Keep their old accuracy,
/// joint slide rules and deterministic recovery behaviour; LayerRig uses the new solver below.
fn ccd_legacy(arm: &Armature, chain: &[&Bone], effector: &Effector<'_>, mut pose: Pose, target: Vec2, slide: bool, max_sweeps: usize) -> (Pose, f32) {
    let chain: Vec<(BoneId, ElementId, Vec2)> = chain.iter().map(|b| (b.id, b.parent, b.head)).collect();
    let Some((_, start)) = effector(&pose) else { return (pose, f32::INFINITY) };
    let mut error = start.distance(target);
    let mut best = (pose.clone(), error);
    let mut kicks = 0;
    for _ in 0..max_sweeps.min(IK_SWEEPS) {
        if error < best.1 {
            best = (pose.clone(), error);
        }
        if error <= IK_TOLERANCE || chain.is_empty() {
            break;
        }
        let Some((world, mut e)) = effector(&pose) else { break };
        let mut turned = 0.0f32;
        // From the dragged bone up: turning a joint moves only what is below it, so the joints
        // above keep the places this sweep began with.
        for &(b, parent, head) in &chain {
            let Some(wp) = world.get(&parent) else { continue };
            let Some(joint) = arm.bone(b) else { continue };
            let j = if is_layer_bone(&joint) { layer_rig_joint(arm, joint, wp, &pose).0 }
                else { wp.apply(head) + slide_step(wp, pose.slide(b)) };
            let (u, v) = (e - j, target - j);
            if u.length() >= 1e-6 && v.length() >= 1e-6 {
                let want = u.cross(v).atan2(u.dot(v));
                let cur = pose.angle(b);
                let next = joint.allow(cur + want);
                let by = next - cur;
                if by != 0.0 {
                    pose.set(b, next);
                    e = turn_about(j, by).apply(e);
                    turned = turned.max(by.abs());
                }
            }
            // Then slide the joint (and all below it) toward the target, along the axes it
            // slides on: the effector moves by the same step.
            if slide && joint.slides() && (!is_layer_bone(&joint) || (arm.bone_into(joint.parent).is_none() && !arm.root_pinned(joint.parent))) {
                let (ex, ey) = slide_axes(wp);
                let r = target - e;
                let cur = pose.slide(b);
                let want = match (joint.slide_x.is_some(), joint.slide_y.is_some()) {
                    (true, false) => Vec2::new(r.dot(ex), 0.0),
                    (false, true) => Vec2::new(0.0, r.dot(ey)),
                    _ => {
                        // r = ex·sx + ey·sy (the axes may be skewed).
                        let det = ex.cross(ey);
                        if det.abs() < 1e-6 { Vec2::new(r.dot(ex), r.dot(ey)) } else { Vec2::new(r.cross(ey) / det, ex.cross(r) / det) }
                    }
                };
                let next = joint.allow_slide(cur + want);
                let by = next - cur;
                if by != Vec2::ZERO {
                    if is_layer_bone(&joint) {
                        for sibling in arm.bones.iter().filter(|other| is_layer_bone(&other) && other.parent == joint.parent) {
                            pose.set_slide(sibling.id, next);
                        }
                    } else { pose.set_slide(b, next); }
                    e = e + ex * by.x + ey * by.y;
                    turned = turned.max(by.length() * 1e-2);
                }
            }
        }
        let Some((_, e)) = effector(&pose) else { break };
        let was = error;
        error = e.distance(target);
        // Stuck: limits, a chain stretched straight at an unreachable target, or CCD's blind
        // spot, a straight chain whose target lies on its own line (every joint sees angle 0).
        // A few kicks bend the joints a little and descent goes on; the best pose seen wins.
        if turned < 1e-7 || ((was - error).abs() < 1e-6 * was.max(1.0) && turned < 1e-4) {
            if error < best.1 {
                best = (pose.clone(), error);
            }
            if kicks >= IK_KICKS {
                break;
            }
            kicks += 1;
            for (i, &(b, _, _)) in chain.iter().enumerate() {
                let Some(joint) = arm.bone(b) else { continue };
                let cur = pose.angle(b);
                let kick = IK_LEGACY_KICK * if (i + kicks) % 2 == 0 { 1.0 } else { -1.0 };
                let next = joint.allow(cur + kick);
                pose.set(b, if next != cur { next } else { joint.allow(cur - kick) });
            }
            error = effector(&pose).map_or(error, |(_, e)| e.distance(target));
            continue;
        }
    }
    if error < best.1 {
        best = (pose, error);
    }
    best
}


/// Small-step, reference-bounded CCD. A separate unlimited run is permitted for large target
/// motions, but a continuous branch is always tried first. A stalled collinear chain receives
/// short deterministic bends rather than a large random perturbation.
fn ccd(arm: &Armature, chain: &[&Bone], effector: &Effector<'_>, mut pose: Pose, reference: &Pose, target: Vec2, slide: bool, max_sweeps: usize, trust: Option<f32>) -> (Pose, f32) {
    let chain: Vec<_> = chain.iter().map(|&b| (b, is_layer_bone(&b).then(|| RigStep::new(arm, b)))).collect();
    let Some(mut state) = effector(&pose) else { return (pose, f32::INFINITY) };
    let mut error = state.1.distance(target);
    let mut best = (pose.clone(), error);
    let mut kicks = 0;
    for _ in 0..max_sweeps.min(IK_SWEEPS) {
        if error < best.1 { best = (pose.clone(), error); }
        if error <= IK_TOLERANCE || chain.is_empty() { break; }
        let (world, mut e) = state;
        let mut turned = 0.0f32;
        for &(joint, step) in &chain {
            let b = joint.id;
            let Some(wp) = world.get(&joint.parent) else { continue };
            let j = if let Some(step) = step { wp.apply(step.anchor()) + slide_step(wp, step.slide(&pose)) }
                else { wp.apply(joint.head) + slide_step(wp, pose.slide(b)) };
            let (u, v) = (e - j, target - j);
            if u.length() >= 1e-6 && v.length() >= 1e-6 {
                let want = u.cross(v).atan2(u.dot(v));
                let cur = pose.angle(b);
                let proposed = cur + want.clamp(-IK_MAX_STEP, IK_MAX_STEP);
                let proposed = trust.map_or(proposed, |limit| proposed.clamp(reference.angle(b) - limit, reference.angle(b) + limit));
                let next = joint.allow(proposed);
                let by = next - cur;
                if by != 0.0 {
                    pose.set(b, next);
                    e = turn_about(j, by).apply(e);
                    turned = turned.max(by.abs());
                }
            }
            if slide && joint.slides() && (!is_layer_bone(&joint) || (arm.bone_into(joint.parent).is_none() && !arm.root_pinned(joint.parent))) {
                let (ex, ey) = slide_axes(wp);
                let r = target - e;
                let cur = pose.slide(b);
                let want = match (joint.slide_x.is_some(), joint.slide_y.is_some()) {
                    (true, false) => Vec2::new(r.dot(ex), 0.0),
                    (false, true) => Vec2::new(0.0, r.dot(ey)),
                    _ => {
                        let det = ex.cross(ey);
                        if det.abs() < 1e-6 { Vec2::new(r.dot(ex), r.dot(ey)) } else { Vec2::new(r.cross(ey) / det, ex.cross(r) / det) }
                    }
                };
                let next = joint.allow_slide(cur + want);
                let by = next - cur;
                if by != Vec2::ZERO {
                    if is_layer_bone(&joint) {
                        for sibling in arm.bones.iter().filter(|other| is_layer_bone(&other) && other.parent == joint.parent) {
                            pose.set_slide(sibling.id, next);
                        }
                    } else { pose.set_slide(b, next); }
                    e = e + ex * by.x + ey * by.y;
                    turned = turned.max(by.length() * 1e-2);
                }
            }
        }
        drop(world);
        let Some(next_state) = effector(&pose) else { break };
        state = next_state;
        let was = error;
        error = state.1.distance(target);
        if turned < 1e-7 || ((was - error).abs() < 1e-6 * was.max(1.0) && turned < 1e-4) {
            if error < best.1 { best = (pose.clone(), error); }
            if kicks >= IK_KICKS { break; }
            kicks += 1;
            for (i, &(joint, _)) in chain.iter().enumerate() {
                let b = joint.id;
                let cur = pose.angle(b);
                let kick = IK_KICK * if (i + kicks) % 2 == 0 { 1.0 } else { -1.0 };
                let trial = |amount: f32| {
                    let angle = cur + amount;
                    let angle = trust.map_or(angle, |limit| angle.clamp(reference.angle(b) - limit, reference.angle(b) + limit));
                    joint.allow(angle)
                };
                let next = trial(kick);
                pose.set(b, if next != cur { next } else { trial(-kick) });
            }
            let Some(kicked) = effector(&pose) else { break };
            state = kicked;
            error = state.1.distance(target);
            continue;
        }
    }
    if error < best.1 { best = (pose, error); }
    best
}

    };
}

use crate::{Armature, BoneId, Pose, Solved, Vec2};
pub use native::{IK_SWEEPS, IK_TOLERANCE, movable_chain};

pub fn solve(arm: &Armature, pose: &Pose, id: BoneId, local: Vec2, target: Vec2) -> Option<Solved> {
    native::solve(arm, &[], pose, id, local, target)
}

pub fn solve_limited(arm: &Armature, pose: &Pose, id: BoneId, local: Vec2, target: Vec2, sweeps: usize) -> Option<Solved> {
    native::solve_limited(arm, &[], pose, id, local, target, sweeps)
}

pub fn solve_effector_target(arm: &Armature, pose: &Pose, id: BoneId, local: Vec2, target: Vec2, sweeps: usize, slide: bool) -> Option<Solved> {
    native::solve_effector_target(arm, &[], pose, id, local, target, sweeps, slide)
}

mod native {
use super::{Armature, BoneId, Pose, Solved, Vec2};
use crate::{Bone, ElementId, Link as AngleLink, wrapped_angle};
use std::{collections::{HashMap, HashSet}, sync::Arc};

type Element = ();
struct BoneAt { id: BoneId, head: Vec2, tail: Vec2 }
fn is_layer_bone(_: &Bone) -> bool { true }
impl Bone {
    fn slides(&self) -> bool { self.slide_x.is_some() || self.slide_y.is_some() }
}

#[derive(Clone,Copy)]
struct Affine { axis: Vec2, origin: Vec2 }
impl Affine {
    const IDENTITY: Self = Self { axis: Vec2::new(1.,0.), origin: Vec2::ZERO };
    fn translate(x:f32,y:f32)->Self { Self {origin: Vec2::new(x,y), ..Self::IDENTITY} }
    fn rotate(angle:f32)->Self {
        let (s,c)=angle.sin_cos();
        Self {axis:Vec2::new(c,s), ..Self::IDENTITY}
    }
    fn apply_vector(self,p:Vec2)->Vec2 { self.axis*p.x + Vec2::new(-self.axis.y,self.axis.x)*p.y }
    fn apply(self,p:Vec2)->Vec2 { self.origin+self.apply_vector(p) }
    fn mul(self,b:&Self)->Self { Self {axis:self.apply_vector(b.axis),origin:self.apply(b.origin)} }
    fn is_finite(self)->bool { self.axis.is_finite() && self.origin.is_finite() }
}
/// `R(angle)` about point `j`.
fn turn_about(j: Vec2, angle: f32) -> Affine {
    Affine::translate(j.x, j.y).mul(&Affine::rotate(angle)).mul(&Affine::translate(-j.x, -j.y))
}

/// The layer-space step a joint slides by `s` (pixels along its parent `wp`'s x and y axes).
/// Exactly zero for no slide.
fn slide_step(wp: &Affine, s: Vec2) -> Vec2 {
    if s == Vec2::ZERO {
        return Vec2::ZERO;
    }
    let (ex, ey) = slide_axes(wp);
    ex * s.x + ey * s.y
}

/// The unit directions a joint on parent `wp` slides along: its x and y axes in layer space.
fn slide_axes(wp: &Affine) -> (Vec2, Vec2) {
    let ex = wp.apply_vector(Vec2::new(1.0, 0.0)).normalized();
    let ey = wp.apply_vector(Vec2::new(0.0, 1.0)).normalized();
    (if ex == Vec2::ZERO { Vec2::new(1.0, 0.0) } else { ex }, if ey == Vec2::ZERO { Vec2::new(0.0, 1.0) } else { ey })
}


fn place(arm:&Armature,_:&[Arc<Element>],pose:&Pose)->HashMap<ElementId,Affine>{
    let resolved=arm.constrained_pose(pose);
    let mut world=HashMap::new();
    for b in &arm.bones {
        if world.contains_key(&b.child) { continue; }
        for joint in arm.chain(b.id).into_iter().rev() {
            let wp=*world.entry(joint.parent).or_insert(Affine::IDENTITY);
            world.insert(joint.child,layer_rig_joint(arm,joint,&wp,&resolved).1);
        }
    }
    world
}
fn bones_at(arm:&Armature,elements:&[Arc<Element>],pose:&Pose)->Vec<BoneAt>{
    let world=place(arm,elements,pose);
    arm.bones.iter().map(|b|{
        let xf=world[&b.child];
        BoneAt{id:b.id,head:xf.apply(RigStep::new(arm,b).anchor()),tail:xf.apply(b.tail)}
    }).collect()
}
classic_ik_kernel!();
}
