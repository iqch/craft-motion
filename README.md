# Craft Motion

Shared Rust library for 2D skeletal animation, inverse kinematics, secondary motion and NURBS deformation. Part of the Any Crafts ecosystem; used by MotionCraft and AniCraft. The library owns numerical algorithms and rig data, not editor widgets, document timelines or rendering.

## Features

- Hierarchical armatures, forward kinematics, angular and translation limits, angle springs.
- Classic CCD IK with Pin and Sticky constraints; Stable IK with frame-relative continuation, multiple effectors and optional preferred angles.
- Stable IK secondary joint dynamics with gravity, inertia, stiffness and damping, integrated with independent per-bone angular springs.
- Axial bone springs in MotionCraft and AniCraft Stable LayerRig. See [spring modes](docs/dynamics.md#axial-springs-cm-r14).
- Reactive Push-up and independent named Viper muscle chains, Hermite and rational quadratic NURBS muscle paths; multiple chains per bone pair. Named effectors.
- Geodesic and harmonic binding, capture zones, manual weights and region overrides.
- NURBS skinning, Delta Mush and contour support.
- Shared host-specialized scene kernels for AniCraft integration.

## Install

Rust edition 2024. Add to the host's `Cargo.toml`:

```toml
[dependencies]
craft-motion = { git = "https://github.com/iqch/craft-motion", branch = "main" }
```

Use the same Craft-NURBS Git source identity throughout the dependency graph. Update with `cargo update -p craft-motion`. Commit the host lockfile as appropriate.

## Quick start

```rust
use craft_motion::{Armature, Pose, stable_ik};

let rig = Armature::default();
let pose = Pose::default();
let segments = stable_ik::segments(&rig, &pose);
```

Populate the rig with parent-first bones before solving. Maintain independent playback histories per rig. Solve IK, apply secondary dynamics, evaluate muscles and deform geometry in that order. See [integration](INTEGRATION.md) for the complete lifecycle.

## Documentation

- [Armature and pose](docs/armature.md)
- [Inverse kinematics](docs/ik.md)
- [Joint dynamics](docs/dynamics.md)
- [Binding and deformation](docs/binding.md)
- [Reactive muscles](docs/muscles.md)
- [Build and publish](docs/build.md)
- [Revision history](docs/changelog.md)

Current revision: CM-R18 (documentation only; numerical implementation CM-R17).

## Maintaining documentation

Every substantial Craft Motion change must update this README and the affected documentation in the same revision. Follow the [release checklist](docs/build.md#documentation-checklist).


### CM-R16 — Host axial FK

`scene_fk!(@with callback)` accepts a host function `(arm, bone, pose, head, rigid_transform) -> (carrier, skin_transform)`. The carrier propagates to descendants; the skin transform maps rest geometry and determines the displayed tail. Use a translated rigid carrier and a longitudinally scaled skin transform for axial springs. The no-argument macro retains rigid behavior. AniCraft R434 uses this extension; native MotionCraft FK and the axial integrator are unchanged.
