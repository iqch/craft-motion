# craft-motion · CM-R1

Rust 2024 library, package craft-motion 0.1.0. Source modules are independent of the editor, file dialogs, scene format, playback clock and GPU. Publish Cargo.toml, REVISION and src at repository root on main. Preserve the repository's README and license.

## Host contract

Use stable u64 IDs and parent-first bones. Positions are in the host's 2D coordinates, rotations in radians. The host owns the frame clock and separate histories per rig. Evaluate successive frames in order. Rebuild playback on backwards seeks.

- armature provides Armature, Pose, JointAngle, limits, springs and driven_bones. A joint effector marks the path to its root and its descendants. Adjacent sibling branches stay free unless their shared parent has an effector.
- stable_ik provides solve_sample, solve_drag, restore_carriers and segments. Targets carry joint, position, strength and optional orientation. Solve the pose before evaluating muscle motion. Preferred angles are optional and off for legacy data. The secondary step projects angular changes against endpoint and spring constraints and rejects steps that increase the preference error, violate the solver's bounds or move an achieved endpoint by more than 0.0005 host units within a step of solve_step. A constrained chain may have no usable motion.
- pushup and pushup::viper implement single reactive muscles, Hermite and quadratic NURBS chains, arc-length placement, inertia, radius splines and contour support. Maintain pushup::Motion per instance and apply it to a display rig.
- skin and weights provide automatic weights, geodesic and harmonic binding, capture and manual weight editing. curves owns NURBS preparation, region overrides and deformation. Use Curve::posed or prepare once on the cache-owning thread and call Curve::deform on an immutable matching snapshot. Refresh prepared input after geometry, rest rig or bind changes.
- skin_mush::delta_mush_contour is the standalone open/closed curve pass. Curve::deform already applies skinning, muscle deformation, optional smoothing and optional contour correction in order.

KC-R75 is the first consumer. This package contains the KC Stable IK implementation and its direct manipulation path. AniCraft Classic IK and AniCraft-specific adapters remain in their original repository.
