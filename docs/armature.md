# Armature and pose

`armature` defines the native rig. `ElementId` and `BoneId` are `u64`. A bone has a parent joint and child joint, rest-space head/tail, color, name, optional angular `Limits` and optional `slide_x`/`slide_y` limits. The host supplies an acyclic parent-first hierarchy and consistent shared joint coordinates. IDs, not display names, identify topology.

`Armature` contains `bones`, `angle_links`, `joint_styles`, `pinned_joints`, `sticky_joints`, `pushups`, `muscles` and transient evaluation data. `branch(joint)` traverses the joint subtree; `bone`, `bone_into`, `parent_bone`, `chain` and `point` provide topology queries. `move_joint` and `rotate_rest_joint` edit rest geometry. Rest edits require binding cache invalidation.

`Pose(Vec<JointAngle>)` stores per-bone angle, turn, root turn and slide channels. `JointAngle::new` creates an angle entry. `Pose::angle`, `set`, `slide`, `set_slide`, `joint_rotation` and `set_joint_rotation` expose pose editing. `Pose::allowed` applies bounds. `Armature::constrained_pose` projects Classic constraints and limits. Keep authored and evaluated poses separate. Angular values are radians; `wrapped_angle` maps to the principal interval. Limits must be ordered (`min <= max`).

## Springs and preferences

`Link` relates two bones at a joint with `enabled`, `rest_angle` and `stiffness`. `channel_prefix` identifies its spring channels. `JointAngle::preferred_enabled` activates the optional `preferred` angle; it is a secondary objective, not an effector or hard limit.

Per-bone secondary angular springs (`stable_ik::BoneSpring`) are separate from `Link` and are supplied by the host as a map keyed by bone ID. See [dynamics](dynamics.md).

## Names

`armature::valid_rig_identifier` accepts ASCII `[A-Za-z_][A-Za-z0-9_]*`. `normalize_rig_identifier` replaces unsupported characters with underscores and prefixes an underscore when needed. Empty stored names are preserved by serde as automatic-name sentinels; `Bone::display_name` and `Armature::joint_name` resolve defaults such as `Bone_12` and `Joint_15`. Public fields remain mutable; callers must validate direct edits. CM does not enforce uniqueness across scenes. MotionCraft enforces unique bone names at scene scope.

## Effector data

`Effector` contains its own `name` (serde default empty), joint ID, position, strength, scale, rotation, orient flag and color. Position and orientation are distinct objectives. A joint rotation affects outgoing bones; it is not equivalent to rotating the incoming bone. Host-side pins to geometry must resolve into effector targets before solving.

`Effector::display_name()` returns `Effector_<joint>` for empty names and normalizes explicit names. `Armature::ensure_effector_names(&mut [Effector])` normalizes and resolves collisions within the supplied collection using numeric suffixes. It does not enforce scene-wide uniqueness or add a separate effector ID. `joint_effectors` is transient; the host persists effectors. Existing Rust literals must supply `name`.

`Armature::muscles` is a serialized vector of `pushup::MuscleChain`; `muscle_viper` is a transient map keyed by muscle ID, separate from the legacy joint-keyed `viper`. See [muscles](muscles.md).
