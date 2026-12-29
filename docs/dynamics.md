# Secondary joint dynamics and bone springs (CM-R12)

`stable_ik::Gravity { direction, strength }` defaults to 0 degrees and 1.0. In Y-down host coordinates the acceleration vector is `980 * strength * (sin(direction), cos(direction))`, with degrees converted to radians. 0 points down, 90 right, 180 up, 270 left. Negative strength is treated as zero; nonfinite strength falls back to 1.0.

| JointStyle field | Default | Meaning |
|---|---:|---|
| `dynamic` | false | Enable dynamics for outgoing bones and inherited descendants |
| `mass` | 1.0 | Positive mass parameter; runtime minimum 0.001 |
| `stiffness` | 1.0 | Restoring angular response; nonnegative at runtime |
| `damp` | 0.9 | Retained angular velocity per 1/24 second, clamped to [0,1] |

Mass is also sanitized during deserialization. Public fields can still be assigned invalid values; the runtime sanitizes them. Mass scales the restoring term, not gravitational acceleration. This is a procedural angular simulation, not a general rigid-body engine.

## Runtime

```rust
use craft_motion::{Armature, Pose, stable_ik::{Gravity, JointDynamics}};
let arm = Armature::default();
let mut pose = Pose::default();
let mut dynamics = JointDynamics::default();
dynamics.apply(&arm, &mut pose, Gravity::default(), 24.0);
```

In actual playback supply the complete IK pose in bone order. Call once per frame, after Stable IK and before skinning. State is keyed by bone ID and includes angular velocity, previous head position and velocity, owning dynamic joint and previous target angle. A fresh state starts at the input pose without a simulation step. T-pose and empty rigs clear state. Reset with `JointDynamics::default()` on discontinuity. The history is cloneable (CM-R11) for host playback caches.

The solver estimates parent acceleration from successive head positions and combines gravity with inertial acceleration. It integrates angular response in substeps (target 240 Hz, at most 240 steps per sample), applies damping and clamps angular acceleration and velocity. Angular limits clamp local motion and clear velocity on impact. FK is refreshed as bones are processed.

## Per-bone springs (CM-R12)

`stable_ik::BoneSpring { strength, damping }` is a serializable, default-zero settings value. The host supplies a `BTreeMap<u64, BoneSpring>` keyed by bone ID. It owns persistence, UI and the layer-level enable switch.

| Field | Range | Meaning |
|---|---|---|
| `strength` | 0–1 | Angular restoring response; zero disables the spring contribution. |
| `damping` | 0–1 | Damping relative to the moving target; 1 disables the spring contribution. |

```rust
use std::collections::BTreeMap;
use craft_motion::{Armature, Pose, stable_ik::{Gravity, JointDynamics, BoneSpring}};
let arm = Armature::default();
let mut pose = Pose::default();
let mut dynamics = JointDynamics::default();
let mut springs = BTreeMap::new();
// Replace 42 with an actual bone ID.
springs.insert(42, BoneSpring { strength: 0.5, damping: 0.3 });
dynamics.apply_with_springs(&arm, &mut pose, Gravity::default(), 24.0, &springs);
```

Call this instead of `apply`, not in addition to it. `apply` delegates to the same implementation with an empty map. Pass an empty map when layer springs are disabled; joint dynamics remains active. Spring-only bones use mass 1, joint stiffness 0 and joint velocity retention 1, with inertial acceleration but no gravity. When both mechanisms are enabled they share the same world angle and angular velocity. The spring uses an implicit velocity update with angular frequency `w = pi * 20^strength / sqrt(mass)`, restoring coefficient `w²` and damping coefficient `w * damping / (1 - damping)`. Strength is capped at 1, negative damping is clamped to zero, and nonfinite settings disable the spring. The moving target is interpolated across substeps using wrapped angular travel. This is distinct from the existing `Link` constraints.

A spring is suppressed when an assigned effector lies in the subtree rooted at the bone's child joint. This includes zero-strength assignments. The joint-dynamics ownership check remains separate. State is retained only for bones with an active contribution and reinitialized when ownership changes; a spring toggle alone does not reset history if joint dynamics remains active.

## Effector priority and scope

A dynamic joint whose subtree contains an assigned effector is blocked, including zero-strength effectors. The check uses `Armature::joint_effectors`, not the separate target slice. Descendants inherit their parent's dynamic owner unless a nested dynamic joint establishes its own ownership. A nested independently enabled joint can therefore start its own eligible subtree; this is the current implementation, not a blanket prohibition on all nested dynamics.

## Limitations

No collision detection, contact response or general rigid-body constraints. The secondary pass enforces individual bone angle limits but does not re-run the full coupled constraint/IK solve. It does not itself serialize history. The host must maintain playback continuity and FPS. MotionCraft stores gravity on its rig layer and joint parameters in the rig; these settings were introduced without separate animated channels.

## Axial springs (CM-R14)

MotionCraft R103 calls `JointDynamics::apply_axial` with the same arguments as `apply_with_springs`. Choose one method per sample. AniCraft R434 uses the axial method; R432–R433 used the angular method. In axial mode a spring changes length along the bone. Joint dynamics controls rotation. The two modes reuse the same normalized settings and downstream effector exclusion.

The solver projects pivot acceleration onto the current axis. Gravity contributes only with an active dynamic owner. The implicit update uses the frequency and damping coefficients above, with extension in scene units and speed in units per second. For rest lengths of at least one unit the extension is limited to −35% through +50%. Shorter bones use one unit as the integration length. Hitting a bound clears axial speed. Zero strength or full damping restores rest length.

The display pose carries transient `JointAngle::axial_strain`. FK multiplies the rest vector by `1 + axial_strain` and attaches children to the resulting tail. Keep rest geometry unchanged. Reset history when switching modes. See [curve deformation](binding.md#axial-deformation-and-independent-chains).


### CM-R16 — Host axial FK

`scene_fk!(@with callback)` accepts a host function `(arm, bone, pose, head, rigid_transform) -> (carrier, skin_transform)`. The carrier propagates to descendants; the skin transform maps rest geometry and determines the displayed tail. Use a translated rigid carrier and a longitudinally scaled skin transform for axial springs. The no-argument macro retains rigid behavior. AniCraft R434 uses this extension; native MotionCraft FK and the axial integrator are unchanged.
