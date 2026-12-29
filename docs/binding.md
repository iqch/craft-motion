# Binding and NURBS deformation

`skin::Binding` holds `Influence(BoneId, f32)` values and a manual flag. `weight` reads an influence; `normalize` filters and normalizes weights against a caller-supplied bone predicate. `skin::Capture` specifies inner and outer attraction radii at both ends of a bone. `Capture::from_legacy` converts older head/tail radius values. `weights` contains shared weight editing algorithms.

## Methods

- Direct single-bone binding: `Bind::bone` assigns full influence to the selected bone.
- Geodesic: `surface_geodesic_with_capture` and `geodesic_polyline_bindings_with_capture` use contour-aware distances and capture zones.
- Harmonic: `surface_harmonic_with_capture` computes harmonic fields on a contour domain; `open_curve_binding_domain` constructs a ribbon for open curves.
- `auto_binding` provides a basic automatic binding operation.

`curves::Bind` defaults to geodesic (`harmonic=false`), ribbon width 40 and 64 harmonic iterations. It stores region overrides, manual weights and their source path, per-bone capture limits and legacy radii. A `BindRegion` has two contours, an active flag, value and `Add`, `Mult` or `Replace` mode. The host owns editing and layer association.

## NURBS pipeline

`Curve` stores a `craft_nurbs::NurbsPath`, stroke/fill attributes, opacity and optional binding. `owned_spline_attachments` calculates binding sites; the `_in` variant supports a host metric transform. `uniform_rig_parameters` selects length-distributed parameters. Automatic binding can refine the source curve. Surface binding falls back to polyline geodesic binding if the domain method fails. Manual weights are remapped from their source path when the sampling topology changes.

`Curve::prepared(&arm)` returns optional cached preparation; `Curve::binding_points` exposes the prepared path and weights for editor overlays. `Curve::posed(&arm, &world, delta_mush)` is the convenience evaluation path. `Curve::deform(&arm, &world, delta_mush, &prepared)` uses matching prepared data. `world` contains posed head/tail pairs in rest bone order.

Deformation order: weighted bone transforms, reactive muscle displacement, optional `skin_mush::delta_mush_contour`, then Viper contour support. Corner controls are excluded from the smoothing mask. Invalid reconstruction falls back to source geometry. Preserve source NURBS and authored weights separately from output. Independent curves may be processed concurrently using immutable matching prepared data.

## Axial deformation and independent chains

CM-R14 maps longitudinal coordinates by the posed-to-rest length ratio and preserves the normal offset for each influence. Blending, muscle displacement, optional Delta Mush and contour support follow. Use segments from the current display pose for both guides and deformation.

For automatic open curves on a layer with multiple disconnected trees, CM limits candidate bones to one tree if every attachment site has its nearest segment in that tree. A shared root counts as one tree. Periodic curves, mixed nearest trees, explicit bone bindings, active regions and manual weights retain their existing scope. The preparation cache includes root membership. Existing automatic weights may change without editing the scene.
