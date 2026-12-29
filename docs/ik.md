# Inverse kinematics

## Classic IK

Native entry points in `classic_ik`:

- `solve(arm, pose, id, local, target) -> Option<Solved>`
- `solve_limited(arm, pose, id, local, target, sweeps) -> Option<Solved>`
- `solve_effector_target(arm, pose, id, local, target, sweeps, slide) -> Option<Solved>`

`id` is a bone ID; `local` is the rest-space grab point. `Solved` contains the pose, residual error and chain length. `slide` controls root translation in the effector entry point. `movable_chain` exposes the movable ancestor chain.

Use `Armature::set_joint_pin` / `joint_pinned` and `set_joint_sticky` / `joint_stickiness`. A pin locks the ancestor chain and root translation, including shared ancestors when an adjacent branch is dragged. Positive finite Sticky strength clears Pin and is bounded to 0.01–0.99; `None` clears Sticky. These settings are preserved but ignored by Stable IK. Driven channels are transient and exempt from secondary soft corrections.

## Stable IK

`stable_ik::Target = (ElementId, Vec2, f32, Option<f32>)`: joint, target position, strength, optional rotation in radians.

```rust
use craft_motion::{Armature, Pose, Vec2, stable_ik};
let arm = Armature::default();
let base = Pose::default();
let targets: Vec<stable_ik::Target> = Vec::new();
let pose = stable_ik::solve_sample(
    &arm, &base, None, None, &targets, 5.0,
    Vec2::ZERO, false, None,
);
```

Arguments after targets: gate (degrees), offset (host units), interactive flag and optional mutable `stable_ik::Dynamics` response state. The previous pose and previous targets precede targets. This response state is distinct from secondary `JointDynamics`.

Stable IK reconstructs a continuous target path, uses accepted frame-relative configurations and preserves unrelated authored FK branches. The noninteractive continuation uses 1–32 intermediate target steps based on travel and rig scale. It is not a promise of exact target reachability. Limits, springs and competing effectors may prevent a solution. Preferred-angle correction rejects changes that worsen its objective or violate solver bounds; the documented R5 endpoint tolerance for an accepted preference step is 0.0005 host units.

`solve_drag` supports direct manipulation; `restore_carriers` restores authored carrier channels; `segments` evaluates world-space bone endpoints. `Armature::driven_bones` marks effector paths and descendants; adjacent sibling branches remain free unless their shared parent is controlled. Use `angle_driven` to guard direct angle editing. An assigned zero-strength effector still counts for ownership policy.

After solving, use the separate [secondary dynamics pass](dynamics.md) for joint dynamics and per-bone springs. Do not feed its evaluated pose back into the accepted IK history.

Stable IK is intended for forward sequential evaluation. Reverse scrubbing must reconstruct history rather than integrate backwards. No absolute guarantee of convergence, zero flips or exact physical behavior is implied.
