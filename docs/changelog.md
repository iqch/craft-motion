# Revision history

| Revision | Change |
|---|---|
| R1 | Extracted shared Stable IK, interactive IK, reactive muscles and binding/deformation algorithms. |
| R2 | Added Windows check/build/publication scripts. |
| R3 | Dependency and lockfile handling corrections, including serde_json. |
| R4 | Updated Craft-NURBS dependency resolution to follow GitHub main. |
| R5 | Shared Classic IK, Pin/Sticky constraints, host-specialized scene kernels and integration contract. |
| R6 | Unified Craft-NURBS Git source identity with consumers. |
| R7 | Added gravity and secondary joint dynamics. |
| R8 | Removed hard-coded revision check; updated publication allowlist for dynamics. |
| R9 | Added ASCII rig identifier validation and serialization normalization. |
| R10 | Documentation and publication allowlist update; no numerical changes. |
| R11 | Made secondary joint dynamics history cloneable for host caches. |
| R12 | Unified per-bone angular springs and joint dynamics in a shared secondary pass; added `BoneSpring` and `apply_with_springs`. |
| R13 | Updated README and integration/module documentation for R11–R12; no numerical changes. |
| R14 | Added axial springs, transient FK strain, longitudinal skinning and independent-tree filtering for open curves. |
| R15 | Documented R14 and added the same-revision README and documentation requirement. |

R1–R4 and R6 entries summarize recorded development history; complete source snapshots for those revisions were not available when writing this guide. R5, R7–R9 documentation is based on available revision deltas. MotionCraft-specific scene-wide name uniqueness is not a CM revision feature.


### CM-R16 — Host axial FK

`scene_fk!(@with callback)` accepts a host function `(arm, bone, pose, head, rigid_transform) -> (carrier, skin_transform)`. The carrier propagates to descendants; the skin transform maps rest geometry and determines the displayed tail. Use a translated rigid carrier and a longitudinally scaled skin transform for axial springs. The no-argument macro retains rigid behavior. AniCraft R434 uses this extension; native MotionCraft FK and the axial integrator are unchanged.

## CM-R17
Independent muscle chains and named effectors.

## CM-R18
Documentation-only update covering the CM-R17 native APIs, defaults, channel enumeration, migration and outstanding consumer integration. No Rust changes.
