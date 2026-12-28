## CM-R6 - Shared CurveFile type

Use the explicit main branch of https://github.com/iqch/craft-nurbs.git across AniCraft, craft-motion and composecraft-runtime. Publish CM-R6 first, then run `cargo update -p craft-motion` in the AC-R420 workspace before the normal build.

# craft-motion CM-R5

Use classic_ik::solve, solve_limited or solve_effector_target with an Armature,
Pose, bone ID, rest-space grab point and target. The bounded calls take a sweep
budget; the effector call also takes a root slide switch. Use constrained_pose
for display, keeping the authored pose separate. Stable IK ignores pins.

Armature stores pinned_joints and sticky_joints. Empty lists are omitted and
default to empty for old files. Use set_joint_pin / joint_pinned and
set_joint_sticky / joint_stickiness. A positive finite Sticky strength clears
Pin and is clamped to 0.01..0.99. None clears Sticky. A pin locks its ancestor
chain and root translation, including when an adjacent branch is dragged.
Driven channels are transient and exempt from secondary soft corrections.

The exported scene macros specialize FK, Classic CCD, constraints and skinning
on the host's element, affine and document types. AC expands these in armature,
skin and native_motion; CM instantiates the same CCD and constraint kernels for
its native types. No dependency on the AniCraft application is needed.
Use curves::owned_spline_attachments_in for nonidentity host metrics.

## Initial integration

Rust 2024 library, package craft-motion 0.1.0. Source modules are independent of the editor, file dialogs, scene format, playback clock and GPU. Publish Cargo.toml, REVISION and src at repository root on main. Preserve the repository's README and license.

## Host contract

Use stable u64 IDs and parent-first bones. Positions are in the host's 2D coordinates, rotations in radians. The host owns the frame clock and separate histories per rig. Evaluate successive frames in order. Rebuild playback on backwards seeks.

- armature provides Armature, Pose, JointAngle, limits, springs and driven_bones. A joint effector marks the path to its root and its descendants. Adjacent sibling branches stay free unless their shared parent has an effector.
- stable_ik provides solve_sample, solve_drag, restore_carriers and segments. Targets carry joint, position, strength and optional orientation. Solve the pose before evaluating muscle motion. Preferred angles are optional and off for legacy data. The secondary step projects angular changes against endpoint and spring constraints and rejects steps that increase the preference error, violate the solver's bounds or move an achieved endpoint by more than 0.0005 host units within a step of solve_step. A constrained chain may have no usable motion.
- pushup and pushup::viper implement single reactive muscles, Hermite and quadratic NURBS chains, arc-length placement, inertia, radius splines and contour support. Maintain pushup::Motion per instance and apply it to a display rig.
- skin and weights provide automatic weights, geodesic and harmonic binding, capture and manual weight editing. curves owns NURBS preparation, region overrides and deformation. Use Curve::posed or prepare once on the cache-owning thread and call Curve::deform on an immutable matching snapshot. Refresh prepared input after geometry, rest rig or bind changes.
- skin_mush::delta_mush_contour is the standalone open/closed curve pass. Curve::deform already applies skinning, muscle deformation, optional smoothing and optional contour correction in order.

KC-R75 is the first consumer. This package contains the KC Stable IK implementation and its direct manipulation path. AniCraft Classic IK and AniCraft-specific adapters remain in their original repository.
