# Host integration

Craft Motion uses host-space 2D positions, `u64` element and bone IDs, and radians for rig angles. Gravity direction is an exception: degrees in Y-down coordinates. Supply parent-first bones and stable IDs. Keep authored data separate from evaluated data. The host owns persistence of its scene, timeline, frame clock, effector attachment resolution, UI and rendering.

## Evaluation lifecycle

1. Sample the authored rig, pose, springs, effectors and muscle parameters at the requested frame. Resolve external attachments in host space. Populate `Armature::joint_effectors` as well as the Stable IK target list: secondary dynamics consult the former.
2. Use `stable_ik::solve_sample` with previous accepted IK pose and previous targets for continuous playback. For Classic IK use `classic_ik::solve`, `solve_limited` or `solve_effector_target` and keep authored and constrained poses separate.
3. Copy the IK result to a display pose. Call `JointDynamics::apply_axial` for length response (MC-R103 and AC-R434) or `JointDynamics::apply_with_springs` for legacy angular response once per timeline sample with gravity, FPS and the enabled per-bone spring map. Use `apply` if no springs are supplied. Never invoke both for the same sample. Do not feed the secondary pose back as the previous IK solution.
4. Sample independent `Armature::muscles` channels, constrain settings, and evaluate reactive muscles using per-instance `pushup::Motion` history and a display rig. Use `viper::muscle_sections` for independent chain rendering.
5. Compute posed segments using `stable_ik::segments`. Deform bound curves using `Curve::posed` or the prepared path described below.
6. Render the evaluated geometry. Never write secondary motion back into authored keys implicitly.

Persist spring settings in the host document and remap bone IDs on duplication. An empty map disables only the spring contribution. See [dynamics](docs/dynamics.md) for the normalized settings and effector rules.

Maintain independent IK response, joint dynamics and muscle histories for each rig instance. Reset histories on discontinuity, incompatible topology, scene changes and backwards seeks. For deterministic scrubbing and export, replay from a known initial frame in ascending order. Do not advance simulation on repaint or repeated evaluation of the same frame. T-pose is an authoring state, not a simulation frame.

## Geometry cache and parallelism

Call `Curve::prepared` on the cache-owning thread. Reuse the returned `Arc<Prepared>` only with matching rest geometry, rig and binding data. Call `Curve::deform` with immutable snapshots and posed segments in the same bone order. Independent curves may be evaluated in parallel after sequential rig and muscle history evaluation. Refresh preparation after rest geometry, binding or topology edits.

## Host specialization

The exported macros `scene_fk!`, `classic_ik_kernel!`, `scene_constraints!`, `scene_skinning!`, `scene_curve_skinning!` and `scene_layer_skinning!` specialize shared kernels on host types. These are integration-level contracts, not generic drop-in functions: the host must provide the expected element, affine, skin and document types and helper methods. AniCraft expands these kernels; CM instantiates native Classic IK and constraints. Use `curves::owned_spline_attachments_in` when the host metric is nonidentity.

## Compatibility

Use `serde` defaults for legacy optional settings. `t_pose`, evaluated Viper sections, joint effectors and transient pose flags are not serialized by the native armature model; the host reconstructs them. Empty names represent automatic names. CM normalizes explicit names during serialization/deserialization; host UI should validate edits before assignment. Scene-wide uniqueness is a MotionCraft policy, not a CM invariant.

See the individual module guides for limits and parameter semantics.


### CM-R16 — Host axial FK

`scene_fk!(@with callback)` accepts a host function `(arm, bone, pose, head, rigid_transform) -> (carrier, skin_transform)`. The carrier propagates to descendants; the skin transform maps rest geometry and determines the displayed tail. Use a translated rigid carrier and a longitudinally scaled skin transform for axial springs. The no-argument macro retains rigid behavior. AniCraft R434 uses this extension; native MotionCraft FK and the axial integrator are unchanged.

## CM-R17 consumer migration

Update Effector and Armature struct literals for the new fields. Persist effector names in the host collection and normalize them with `ensure_effector_names`. Explicitly migrate old joint muscles using `migrate_joint_muscles`, remap host animation channels to `muscle/<id>`, and maintain independent IDs on duplication. Remap both anchors and guide_joint when duplicating or deleting topology. Keep runtime `muscle_viper` and Motion histories out of saved scenes. The planned MC Muscles track belongs below Bones and above Effectors; its visibility must not change Active. CM-R17 does not implement that UI or migrate host animation automatically. AniCraft macro integration remains legacy. Consumer adoption and CM-R17 build status are not confirmed.
