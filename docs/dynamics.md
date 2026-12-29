# Secondary joint dynamics (CM-R7+)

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

In actual playback supply the complete IK pose in bone order. Call once per frame, after Stable IK and before skinning. State is keyed by bone ID and includes angular velocity, previous head position and velocity, and owning dynamic joint. A fresh state starts at the input pose without a simulation step. T-pose and empty rigs clear state. Reset with `JointDynamics::default()` on discontinuity.

The solver estimates parent acceleration from successive head positions and combines gravity with inertial acceleration. It integrates angular response in substeps (target 240 Hz, at most 240 steps per sample), applies damping and clamps angular acceleration and velocity. Angular limits clamp local motion and clear velocity on impact. FK is refreshed as bones are processed.

## Effector priority and scope

A dynamic joint whose subtree contains an assigned effector is blocked, including zero-strength effectors. The check uses `Armature::joint_effectors`, not the separate target slice. Descendants inherit their parent's dynamic owner unless a nested dynamic joint establishes its own ownership. A nested independently enabled joint can therefore start its own eligible subtree; this is the current implementation, not a blanket prohibition on all nested dynamics.

## Limitations

No collision detection, contact response or general rigid-body constraints. The secondary pass enforces individual bone angle limits but does not re-run the full coupled spring/IK solve. It does not itself serialize history. The host must maintain playback continuity and FPS. MotionCraft stores gravity on its rig layer and joint parameters in the rig; these settings were introduced without separate animated channels.
