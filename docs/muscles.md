# Reactive muscles

`pushup` and `pushup::viper` implement secondary deformation around bones and joints. Push-up represents a localized reactive displacement; Viper represents a chain of muscle sections with a changing target contour. The rig stores authored Push-up settings and transient evaluated Viper sections. Maintain a separate `pushup::Motion` history per instance.

Viper supports Hermite target paths and quadratic rational NURBS paths through endpoints and a guiding joint. The Hermite mode uses bone-aligned tangents; the NURBS mode supports a joint weight. Endpoints anchor the muscle while the internal guide can respond with inertia. Arc-length placement distributes sections along the target path. Radius splines control the profile.

Evaluate muscles after the final skeletal pose, including joint dynamics. Apply their displacement during skinning. Optional contour support runs after Delta Mush to restore the muscle's contour influence; disabling support does not disable the underlying muscle displacement. Do not accumulate displacement into the rest curve or advance motion state on repeated redraws. Reset history on discontinuity and replay sequentially for export.

This guide is based on the CM-R16 source snapshot with the CM-R17 delta applied.

## CM-R17 independent chains

`Armature::muscles` stores `MuscleChain` objects with independent IDs, names, RGB colors, active flags and full Pushup settings. Anchors reference two bones; `guide_joint` is a geometric reference only. `MuscleChain::new` chooses a shared endpoint if present, otherwise the first bone's tail. Multiple chains can share anchors. `Motion::apply` maintains separate histories and `viper::muscle_sections` exposes evaluated sections by ID. `visit_channels` includes active and RGB channels (0–255). `migrate_joint_muscles` explicitly moves legacy settings and returns joint-to-muscle IDs for host animation remapping; the old pushup is disabled to prevent double deformation. Hosts must remap channels and remove obsolete legacy records. Effector names default to empty on old data; use `Armature::ensure_effector_names` on the host collection. Rust struct literals must supply the new fields. The legacy host-specialization macros are unchanged.

### Data and construction

`MuscleChain { id: u64, name: String, color: [u8;3], active: bool, guide_joint: u64, settings: Pushup }`.
`MuscleChain::new(&arm, id, first, second) -> Option<MuscleChain>` rejects identical or missing bones and duplicate muscle IDs. It does not insert the result into the rig. Defaults: `Muscle_<id>`, RGB [182,140,67], active true; both anchors at u=0.5, normal=0. The host owns stable IDs, name validation, uniqueness, deletion and remapping. The guide must remain a valid joint; it is not an ownership relation.

| Setting | Default | Bounds / meaning |
|---|---|---|
| Pushup enabled | true | master local enable |
| radius, falloff | 24, 24 | 1–10000 host units |
| along, normal | 0, 0 | ±10000 host units, optional limits |
| scale | 1 | 0.05–8, optional limits |
| reactive enabled, chain enabled, contour enabled | true for new muscle | independent switches |
| nurbs | false | Hermite by default |
| joint_weight | 1 | 0.01–100 |
| links | 16 | section count setting |
| tension | 0.65 | 0–1 |
| strength | 1 | 0–1 |
| bulge | 0.5 | −2–2 |
| anchor u | 0.5 | 0–1 |
| anchor normal | 0 | host units |
| center/radius dynamics | enabled for new muscle | independent configurations |
| lag_ms | 20 | 0–500 ms |
| frequency | 4 | 0.25–12 Hz |
| damping | 0.7 | 0–2 |

Bounds refer to `Pushup::constrain_animated` and `MuscleDynamics::bounded`; callers must apply them to sampled values. Standalone `MuscleDynamics::default()` is disabled. Legacy serde defaults for `chain_enabled` are false. Profile and response are Viper splines; they are not scalar channels.

### Channels and evaluation

Use `MuscleChain::channel_prefix()` (`muscle/<id>`) plus the local channel name returned by `visit_channels`. The visitor exposes `active`, `color_r/g/b`, `enabled`, `along`, `normal`, `scale`, `radius`, `falloff`, `reactive_enabled`, `chain_enabled`, `contour_enabled`, `joint_weight`, `tension`, `strength`, `bulge`, `anchor_a_bone`, `anchor_b_bone`, `anchor_a_u`, `anchor_b_u`, `anchor_a_offset`, `anchor_b_offset`, and `center_` / `radius_` suffixed `enabled`, `lag_ms`, `frequency`, `damping`. Booleans use threshold 0.5; RGB rounds to bytes. Bone IDs travel through f32 in this legacy visitor: avoid lossy conversion of large IDs and use discrete sampling for references and flags. Name, guide, links, NURBS mode and spline editing are not exposed by this visitor.

`Motion::apply(&mut arm, world, fps)` evaluates legacy and independent chains with distinct history keys. `world` must follow bone order. `viper::muscle_sections(&arm, id, world)` is the independent-chain geometry accessor. Inactive chains are excluded from displacement and history evaluation; their history is dropped on the next apply. Visibility and locking are host UI concerns. Native deformation supports independent chains; host-specialized macros have not been adapted in R17.

### Migration

`Armature::migrate_joint_muscles()` returns `(old_joint_id, new_muscle_id)` pairs. It copies the complete Pushup settings for each legacy record containing a muscle, clears the old muscle and disables the old Pushup. Records without a muscle are untouched. The host must migrate animation paths, selection references and persistence, and remove obsolete records as appropriate. The migration is explicit, not automatically invoked by serde. Allocate/remap IDs consistently with the host scene. Do not evaluate both the old and migrated records.
