# Reactive muscles

`pushup` and `pushup::viper` implement secondary deformation around bones and joints. Push-up represents a localized reactive displacement; Viper represents a chain of muscle sections with a changing target contour. The rig stores authored Push-up settings and transient evaluated Viper sections. Maintain a separate `pushup::Motion` history per instance.

Viper supports Hermite target paths and quadratic rational NURBS paths through endpoints and a guiding joint. The Hermite mode uses bone-aligned tangents; the NURBS mode supports a joint weight. Endpoints anchor the muscle while the internal guide can respond with inertia. Arc-length placement distributes sections along the target path. Radius splines control the profile.

Evaluate muscles after the final skeletal pose, including joint dynamics. Apply their displacement during skinning. Optional contour support runs after Delta Mush to restore the muscle's contour influence; disabling support does not disable the underlying muscle displacement. Do not accumulate displacement into the rest curve or advance motion state on repeated redraws. Reset history on discontinuity and replay sequentially for export.

This guide describes the established integration contract from the CM-R5 integration notes and MotionCraft development history. Exact Push-up/Viper field signatures are not reproduced here because their source modules are not present in the available revision deltas.
