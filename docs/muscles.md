# Reactive muscles

`pushup` and `pushup::viper` implement secondary deformation around bones and joints. Push-up represents a localized reactive displacement; Viper represents a chain of muscle sections with a changing target contour. The rig stores authored Push-up settings and transient evaluated Viper sections. Maintain a separate `pushup::Motion` history per instance.

Viper supports Hermite target paths and quadratic rational NURBS paths through endpoints and a guiding joint. The Hermite mode uses bone-aligned tangents; the NURBS mode supports a joint weight. Endpoints anchor the muscle while the internal guide can respond with inertia. Arc-length placement distributes sections along the target path. Radius splines control the profile.

Evaluate muscles after the final skeletal pose, including joint dynamics. Apply their displacement during skinning. Optional contour support runs after Delta Mush to restore the muscle's contour influence; disabling support does not disable the underlying muscle displacement. Do not accumulate displacement into the rest curve or advance motion state on repeated redraws. Reset history on discontinuity and replay sequentially for export.

This guide describes the established integration contract from the CM-R5 integration notes and MotionCraft development history. Exact Push-up/Viper field signatures are not reproduced here because their source modules are not present in the available revision deltas.

## CM-R17 independent chains

`Armature::muscles` stores `MuscleChain` objects with independent IDs, names, RGB colors, active flags and full Pushup settings. Anchors reference two bones; `guide_joint` is a geometric reference only. `MuscleChain::new` chooses a shared endpoint if present, otherwise the first bone's tail. Multiple chains can share anchors. `Motion::apply` maintains separate histories and `viper::muscle_sections` exposes evaluated sections by ID. `visit_channels` includes active and RGB channels (0–255). `migrate_joint_muscles` explicitly moves legacy settings and returns joint-to-muscle IDs for host animation remapping; the old pushup is disabled to prevent double deformation. Hosts must remap channels and remove obsolete legacy records. Effector names default to empty on old data; use `Armature::ensure_effector_names` on the host collection. Rust struct literals must supply the new fields. The legacy host-specialization macros are unchanged.
