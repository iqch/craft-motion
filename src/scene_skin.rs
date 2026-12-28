/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! scene_skinning {
    () => {
/// Prepared region fields for the current key only. Normalize jointly after all corrections.
pub struct BindRegionFields(Vec<(BoneId, crate::armature::BindRegionMode, f32, craft_nurbs::geom::BezPath, craft_nurbs::region::Field)>);

impl BindRegionFields {
    pub fn new(arm: &Armature) -> Self {
        use craft_nurbs::{CurveFile, geom::BezPath};
        let outline = |value: &serde_json::Value| -> Option<BezPath> {
            let file: CurveFile = serde_json::from_value(value.clone()).ok()?;
            let curve = file.curve(file.root)?;
            let mut path = curve.path.to_bezpath(0.025).ok()?;
            path.apply_affine(curve.xf);
            Some(path)
        };
        let mut fields = Vec::new();
        for bone in arm.bones.iter().filter(|b| b.layer_joint) {
            for region in bone.bind_regions.iter().filter(|r| r.active && r.value.is_finite()) {
                let (Some(inner), Some(outer)) = (outline(&region.contours[0]), outline(&region.contours[1])) else { continue };
                let profile = craft_nurbs::colored::Profile { points: vec![[0.0, 1.0], [1.0, 0.0]] };
                if let Ok(field) = craft_nurbs::region::Field::new(&outer, &inner, profile, 0.025) {
                    fields.push((bone.id, region.mode, region.value, outer, field));
                }
            }
        }
        Self(fields)
    }

    pub fn apply(&self, sites: impl IntoIterator<Item = Vec2>, bindings: &mut [Binding]) -> bool {
        use crate::armature::BindRegionMode;
        use craft_nurbs::geom::{Point, Shape};
        let mut corrected = false;
        for (site, binding) in sites.into_iter().zip(bindings) {
            let point = Point::new(f64::from(site.x), f64::from(site.y));
            for (bone, mode, value, outer, field) in &self.0 {
                if outer.winding(point) == 0 { continue; }
                let alpha = field.alpha(point) as f32;
                let old = binding.weight(*bone);
                let weight = match mode {
                    BindRegionMode::Add => old + *value * alpha,
                    BindRegionMode::Mult => old * (1.0 + (*value - 1.0) * alpha),
                    BindRegionMode::Replace => *value,
                };
                if !weight.is_finite() { continue; }
                corrected = true;
                if let Some(i) = binding.bones.iter_mut().find(|i| i.0 == *bone) { i.1 = weight; }
                else if weight != 0.0 { binding.bones.push(Influence(*bone, weight)); }
            }
            binding.bones.retain(|i| i.1.is_finite() && i.1 > 0.0);
            let sum: f64 = binding.bones.iter().map(|i| f64::from(i.1)).sum();
            if sum > 0.0 {
                for i in &mut binding.bones {
                    i.1 = (f64::from(i.1) / sum) as f32;
                }
                binding.bones.retain(|i| i.1 > 0.0);
            }
        }
        corrected
    }
}
/// Binds every anchor not bound by hand afresh (after the bones changed), and repairs the hand
/// bound ones: bones that went away leave them, and one left with none goes back to automatic
/// (an anchor unbound by hand on purpose stays unbound). Keeps one binding per anchor. Every
/// skin of the armature, each against the bones inside its own shape.
pub fn rebind(arm: &mut Armature) {
    for i in 0..arm.skins.len() {
        let Some(shape) = arm.skins.get(i).map(|k| k.shape) else { continue };
        let segments = rest_segments(arm, shape);
        let Some(skin) = arm.skins.get_mut(i) else { continue };
        let pts = anchors(&skin.rest);
        skin.points.resize(pts.len(), Binding::default());
        for (b, &p) in skin.points.iter_mut().zip(&pts) {
            if b.manual {
                let had = !b.bones.is_empty();
                b.normalize(|id| segments.iter().any(|s| s.0 == id));
                if !had || !b.bones.is_empty() {
                    continue;
                }
            }
            *b = auto_binding(&segments, p);
        }
    }
}

/// The skinning matrix under `pose` of every bone inside `skin`'s shape: how the pose moves the
/// shape's space near it (the identity at rest, exactly).
pub fn matrices(arm: &Armature, skin: &Skin, pose: &Pose) -> HashMap<BoneId, Affine> {
    let mut node: HashMap<ElementId, Affine> = HashMap::new();
    node.insert(skin.shape, Affine::IDENTITY);
    let mut out = HashMap::new();
    for b in arm.bones_in(skin.shape) {
        let Some(wp) = node.get(&b.parent).copied() else { continue };
        let (a, s) = (b.allow(pose.angle(b.id)), b.allow_slide(pose.slide(b.id)));
        let wc = if a == 0.0 && s == anicraft_geom::Vec2::ZERO { wp.mul(&b.rest) } else { crate::armature::joint(b, &wp, a, s).1 };
        if wc.is_finite() {
            node.insert(b.child, wc);
            out.insert(b.id, wc);
        }
    }
    out
}

/// The blend of `binding`'s bone matrices; `None` when it doesn't move (no bones, or every one
/// of them at rest), so a point at rest is kept bit for bit.
fn blend(binding: &Binding, m: &HashMap<BoneId, Affine>, raw: bool) -> Option<Affine> {
    let mut moved = false;
    let mut acc = [0.0f32; 6];
    let mut total = 0.0f32;
    for &Influence(b, w) in &binding.bones {
        let x = m.get(&b).copied().unwrap_or(Affine::IDENTITY);
        moved |= x != Affine::IDENTITY;
        for (a, v) in acc.iter_mut().zip(x.m) {
            *a += w * v;
        }
        total += w;
    }
    if raw {
        if !moved { return None; }
        let identity = Affine::IDENTITY.m;
        return Some(Affine { m: std::array::from_fn(|i| acc[i] + (1.0 - total) * identity[i]) });
    }
    if !moved || total <= 0.0 {
        return None;
    }
    // Weights sum to 1; dividing keeps a hand-edited file's rounding from scaling the shape.
    Some(Affine { m: acc.map(|v| v / total) })
}

fn mix(a: Option<Affine>, b: Option<Affine>) -> Option<Affine> {
    match (a, b) {
        (None, None) => None,
        (a, b) => {
            let (a, b) = (a.unwrap_or(Affine::IDENTITY), b.unwrap_or(Affine::IDENTITY));
            let mut m = [0.0f32; 6];
            for (i, v) in m.iter_mut().enumerate() {
                *v = 0.5 * (a.m.get(i).copied().unwrap_or(0.0) + b.m.get(i).copied().unwrap_or(0.0));
            }
            Some(Affine { m })
        }
    }
}

/// The outline `pose` bends `skin`'s shape into (the shape's space): linear blend skinning of
/// every anchor, each cubic handle moving with the anchor it leaves or enters and a quadratic's
/// control with the mean of its two ends. At rest (or where no bound bone turned) points are
/// exactly as drawn.
pub fn deform(arm: &Armature, skin: &Skin, pose: &Pose) -> Arc<Path> {
    let m = matrices(arm, skin, pose);
    deform_with_matrices(skin, &m)
}

/// Apply a precomputed rest-to-pose transform for each bone. Shared by traditional
/// per-shape skins and automatic layer-wide skinning (no extra Shape proxies).
pub fn deform_with_matrices(skin: &Skin, m: &HashMap<BoneId, Affine>) -> Arc<Path> {
    deform_with_region_matrices(skin, m, false)
}

/// Preserve corrected region weights without renormalizing when raw is enabled.
pub fn deform_with_region_matrices(skin: &Skin, m: &HashMap<BoneId, Affine>, raw: bool) -> Arc<Path> {
    if m.values().all(|x| *x == Affine::IDENTITY) {
        return skin.rest.clone();
    }
    let none = Binding::default();
    let mut idx = 0usize;
    let at = |i: usize| blend(skin.points.get(i).unwrap_or(&none), m, raw);
    let on = |x: Option<Affine>, p: Vec2| x.map_or(p, |x| x.apply(p));
    let mut prev: Option<Affine> = None;
    let mut cmds = Vec::with_capacity(skin.rest.cmds.len());
    for c in &skin.rest.cmds {
        let next = match *c {
            PathCmd::Close => {
                cmds.push(PathCmd::Close);
                continue;
            }
            _ => at(idx),
        };
        idx += 1;
        cmds.push(match *c {
            PathCmd::MoveTo(p) => PathCmd::MoveTo(on(next, p)),
            PathCmd::LineTo(p) => PathCmd::LineTo(on(next, p)),
            PathCmd::QuadTo(q, p) => PathCmd::QuadTo(on(mix(prev, next), q), on(next, p)),
            PathCmd::CubicTo(c1, c2, p) => PathCmd::CubicTo(on(prev, c1), on(next, c2), on(next, p)),
            PathCmd::Close => PathCmd::Close,
        });
        prev = next;
    }
    Arc::new(Path { cmds })
}


    };
}
/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! scene_curve_skinning {
    () => {
// Lifetime is one evaluated layer, including all stacking slots in that layer.
// None is a valid identity/T-pose, distinct from a legacy object without a rig.
pub(crate) struct LayerSkin<'a> {
    arm: &'a armature::Armature,
    data: Option<SkinData>,
}
struct SkinData {
    segments: Vec<(armature::BoneId, anicraft_geom::Vec2, anicraft_geom::Vec2)>,
    captures: Vec<crate::skin::Capture>,
    matrices: std::collections::HashMap<armature::BoneId, anicraft_geom::Affine>,
    circles: Vec<armature::BoneAt>,
    regions: crate::skin::BindRegionFields,
}
impl<'a> LayerSkin<'a> {
    pub(crate) fn new(arm: &'a armature::Armature, pose: &armature::Pose) -> Self {
        let _time = crate::render_perf::RIG.start();
        Self { arm, data: SkinData::prepare(arm, pose) }
    }

    pub(crate) fn apply(&self, file: &mut CurveFile, object: &NativeNurbsObject, authored_indices: bool, delta_mush: bool) -> Result<(), String> {
        let Some(SkinData { segments, captures, matrices, circles, regions }) = &self.data else { return Ok(()) };
        let arm = self.arm;
        let inv_object = object.transform.inverse().ok_or("non-invertible native object in layer rig")?;
        // Only the root curve is the layer-rig target. Additional CurveRecords are
        // source geometry (e.g. hidden Debris phases), not separate skin members.
        let root = file.root;
        let refined_root = if authored_indices { file.curve(root).ok_or("missing root")?.clone() } else { layer_root_bind_geometry(file, object)? };
        for rec in file.curves.iter_mut().filter(|record| record.id == root) {
            // The evaluated CurveFile is transient: enhance only the root's skin
            // geometry before computing weights; authored CV indices are untouched.
            rec.curve = refined_root.clone();
            let inv_curve = rec.curve.xf.inverse();
            if !inv_curve.as_coeffs().iter().all(|v| v.is_finite()) { return Err("non-invertible native curve in layer rig".into()); }
            let (sites, mut bindings) = layer_curve_sites_and_bindings_with_capture(&rec.curve, object, segments, captures, arm.skinning_method, arm.harmonic_iterations, arm.harmonic_open_width)?;
            regions.apply(sites, &mut bindings);
            // Evaluate every original control in stage space, then refine the transient
            // contour as one object. A point-by-point edit would hide neighbourhood
            // information from the rest-relative Delta Mush pass.
            let curve_xf = rec.curve.xf;
            let object_xf = object.transform;
            let rest = map_cv(rec.curve.path.controls(), 256, |_, cp| {
                let control = curve_xf * cp.position;
                object_xf.apply(anicraft_geom::Vec2::new(control.x as f32, control.y as f32))
            });
            let posed = map_cv(&rest, 64, |index, &point| {
                let mut offset = anicraft_geom::Vec2::ZERO;
                if let Some(binding) = bindings.get(index) {
                    for &crate::skin::Influence(bone, weight) in &binding.bones {
                        if let Some(matrix) = matrices.get(&bone) { offset = offset + (matrix.apply(point) - point) * weight; }
                    }
                }
                let moved = point + offset;
                moved + armature::layer_displacement(circles,&arm.viper,moved)
            });
            let mut smoothed = if delta_mush {
                let mut bound: Vec<bool> = bindings.iter().map(|binding| !binding.bones.is_empty()).collect();
                // Corners separate smoothing spans.
                for &i in rec.curve.path.corners() {
                    if let Some(flag) = bound.get_mut(i) { *flag = false; }
                }
                crate::skin::delta_mush_contour(&rest, &posed, &bound, rec.curve.path.is_periodic())
            } else { posed };
            crate::viper::support_contour(arm,&rest,&mut smoothed);
            if smoothed != rest {
                let controls = rec.curve.path.controls();
                let positions = map_cv(&smoothed, 256, |i, &moved| {
                    if moved == rest[i] { return controls[i].position; }
                    let local = inv_object.apply(moved);
                    inv_curve * Point::new(f64::from(local.x), f64::from(local.y))
                });
                rec.curve.path = rec.curve.path.with_control_positions(&positions).map_err(|e| e.to_string())?;
            }
        }
        file.validate().map_err(|e| e.to_string())
    }
}

impl SkinData {
    fn prepare(arm: &armature::Armature, pose: &armature::Pose) -> Option<Self> {
        // In T-pose the live editor must display authored NURBS immediately;
        // only the off-thread diagnostics recalculate rest-space bindings.
        if arm.t_pose { return None; }
        let segments = armature::layer_segments(arm);
        let captures = armature::layer_captures(arm);
        if segments.is_empty() { return None }
        // Shape instances, Native NURBS and FX exports must all use the same
        // scene-evaluated pose, including keyed motion, springs and clip effectors.
        let placed = armature::place(arm, &[], pose);
        let matrices: std::collections::HashMap<armature::BoneId, anicraft_geom::Affine> = arm.bones.iter().filter(|b| b.layer_joint)
            .filter_map(|b| placed.get(&b.child).copied().map(|m| (b.id, m))).collect();
        let circles = armature::active_layer_pushups(arm, pose);
        let active_pushups = !circles.is_empty() || !arm.viper.is_empty();
        if matrices.values().all(|m| *m == anicraft_geom::Affine::IDENTITY) && !active_pushups { return None }
        Some(Self { segments, captures, matrices, circles, regions: crate::skin::BindRegionFields::new(arm) })
    }
}


    };
}
/// Specialize the shared kernel on the host rig and geometry types.
#[macro_export]
macro_rules! scene_layer_skinning {
    () => {
/// The rest skeleton is authored in stage space. Every virtual child has an
/// identity rest frame; its posed FK matrix therefore maps rest points into pose.
pub fn layer_segments(arm: &Armature) -> Vec<(BoneId, Vec2, Vec2)> {
    arm.bones.iter().filter(|b| b.layer_joint).map(|b| (b.id, layer_rig_rest_anchor(arm, b), b.tail)).collect()
}

/// Editable endpoint capture areas for the modern geodesic binder.
pub fn layer_attractions(arm: &Armature) -> Vec<(BoneId, f32, f32)> {
    arm.bones.iter().filter(|b| b.layer_joint).map(|b| (b.id, b.attraction_head, b.attraction_tail)).collect()
}

pub fn layer_captures(arm: &Armature) -> Vec<skin::Capture> {
    arm.bones.iter().filter(|b| b.layer_joint).map(|b| skin::Capture {
        bone: b.id,
        head_inner: b.head_inner(), head_outer: b.attraction_head,
        tail_inner: b.tail_inner(), tail_outer: b.attraction_tail,
    }).collect()
}

pub(crate) fn active_layer_pushups(arm: &Armature, pose: &Pose) -> Vec<BoneAt> {
    let mut circles = pushup_circles(arm, &[], pose);
    circles.retain(|b| b.pushup_enabled && b.pushup_base > 0.0 && b.pushup_falloff_radius > 0.0 &&
        (b.reaction.is_some() || b.pushup_center != b.head || (b.pushup_radius / b.pushup_base - 1.0).abs() >= 1e-6));
    circles
}

/// Rest-space weights shared by deformation and the binding inspector.
pub fn warp_pin_bindings(warp: &crate::warp::Warp, xf: Affine, rule: anicraft_geom::FillRule, segments: &[(BoneId, Vec2, Vec2)], captures: &[skin::Capture], method: SkinningMethod, iterations: u16, regions: &skin::BindRegionFields) -> (Vec<Vec2>, Vec<skin::Binding>) {
        let sites: Vec<_> = warp.pins.iter().map(|p| xf.apply(p.rest)).collect();
        let contours = warp.rest.flatten(&xf, 0.75);
        let mut bindings = match method {
            SkinningMethod::Geodesic => skin::surface_geodesic_with_capture(&sites, &contours, rule, segments, captures),
            SkinningMethod::Harmonic => skin::surface_harmonic_with_capture(&sites, &contours, rule, segments, captures, iterations),
        }.unwrap_or_else(|| skin::geodesic_polyline_bindings_with_capture(&sites, segments, false, captures));
        // A surface solve can succeed while leaving sites outside its sampled domain unbound.
        // Fall back per site, before explicit Bind Regions (which may intentionally zero weights).
        if bindings.len() != sites.len() || bindings.iter().any(|b| b.bones.is_empty()) {
            let fallback = skin::geodesic_polyline_bindings_with_capture(&sites, segments, false, captures);
            if bindings.len() != sites.len() { bindings = fallback; }
            else { for (b, f) in bindings.iter_mut().zip(fallback) { if b.bones.is_empty() { *b = f; } } }
        }
        regions.apply(sites.iter().copied(), &mut bindings);
    (sites, bindings)
}

/// Immutable layer-local skinning data, also used by the Asset Warp overlay
/// and commands so the editor and the renderer agree on pin positions.
pub struct LayerPinRig {
    segments: Vec<(BoneId, Vec2, Vec2)>,
    captures: Vec<skin::Capture>,
    transforms: HashMap<BoneId, Affine>,
    chains:Vec<crate::viper::Chain>,
    circles: Vec<BoneAt>,
    regions: skin::BindRegionFields,
    method: SkinningMethod,
    iterations: u16,
}

impl LayerPinRig {
    pub fn at(doc: &crate::Document, tl: &crate::Timeline, layer: crate::LayerId, frame: u32) -> Option<Self> {
        let bones = tl.bone_sublayer(layer)?;
        let (arm, pose) = crate::eval::scoped_skeleton(doc, tl, bones, layer, frame, None)?;
        Self::new(&arm, &pose)
    }

    fn new(arm: &Armature, pose: &Pose) -> Option<Self> {
        if arm.t_pose { return None; }
        let segments = layer_segments(arm);
        if segments.is_empty() { return None; }
        let placed = place(arm, &[], pose);
        let transforms: HashMap<_, _> = arm.bones.iter().filter(|b| b.layer_joint)
            .filter_map(|b| placed.get(&b.child).copied().map(|m| (b.id, m))).collect();
        let circles = active_layer_pushups(arm, pose);
        if arm.viper.is_empty() && circles.is_empty() && transforms.values().all(|m| *m == Affine::IDENTITY) { return None; }
        Some(Self { chains:arm.viper.clone(),segments, captures: layer_captures(arm), transforms, circles,
            regions: skin::BindRegionFields::new(arm), method: arm.skinning_method, iterations: arm.harmonic_iterations })
    }

    // Weights belong to the rest sites. Transform the animated pin, including
    // its hand-authored offset. Push-up translates the pin's local frame.
    pub fn pin_maps(&self, warp: &crate::warp::Warp, xf: Affine, rule: anicraft_geom::FillRule) -> Vec<Affine> {
        let Some(inv) = xf.inverse() else { return vec![Affine::IDENTITY; warp.pins.len()] };
        if !warp.bind_pins { return vec![Affine::IDENTITY; warp.pins.len()]; }
        if warp.pins.is_empty() { return Vec::new(); }
        let (sites, bindings) = warp_pin_bindings(warp, xf, rule, &self.segments, &self.captures, self.method, self.iterations, &self.regions);
        sites.into_iter().zip(bindings).map(|(site, binding)| {
            let mut blend = Affine::IDENTITY;
            for skin::Influence(id, weight) in binding.bones {
                if let Some(m) = self.transforms.get(&id) {
                    for i in 0..6 { blend.m[i] += weight * (m.m[i] - Affine::IDENTITY.m[i]); }
                }
            }
            let shift = layer_displacement(&self.circles,&self.chains,blend.apply(site));
            blend.m[4] += shift.x;
            blend.m[5] += shift.y;
            if blend == Affine::IDENTITY { return blend; }
            let local = inv.mul(&blend).mul(&xf);
            if local.is_finite() { local } else { Affine::IDENTITY }
        }).collect()
    }

    pub fn posed(&self, warp: &crate::warp::Warp, xf: Affine, rule: anicraft_geom::FillRule) -> crate::warp::Warp {
        let mut result = warp.clone();
        for (pin, map) in result.pins.iter_mut().zip(self.pin_maps(warp, xf, rule)) {
            let at = map.apply(pin.at);
            if at.is_finite() { pin.at = at; }
        }
        if warp.bind_contour {
            let mut probe = warp.clone();
            probe.bind_pins = true;
            probe.pins = warp.contour_constraints();
            let maps = self.pin_maps(&probe, xf, rule);
            for (mut pin, map) in probe.pins.into_iter().zip(maps) {
                let at = map.apply(pin.at);
                if at.is_finite() { pin.at = at; result.pins.push(pin); }
            }
        }
        result
    }
}

pub(crate) fn apply_layer_rig(arm: &Armature, elements: &mut [Arc<Element>], pose: &Pose) -> bool {
    let Some(rig) = LayerPinRig::new(arm, pose) else { return false };
    let LayerPinRig { segments, captures, transforms, chains,circles, regions, .. } = &rig;
    let active_pushups = !circles.is_empty() || !chains.is_empty();
    let deform = |element: &mut Arc<Element>| {
        let mut changed = false;
        // A referenced clip is an independent controller even when authored
        // on the host artwork layer. Avoid following its own driven rig.
        if arm.joint_effectors.iter().any(|target| target.clip == element.id) { return false; }
        let original = element.transform;
        match &element.kind {
            crate::ElementKind::Shape(shape) => {
                let Some(inv) = original.inverse() else { return false };
                // A live pinned mesh owns the outline AND the bitmap UVs.
                // Never pass its bent outline through ordinary vertex skinning.
                if let Some(warp) = shape.live_warp() {
                    let posed = rig.posed(warp, original, shape.fill_rule);
                    if posed.pins == warp.pins { return false; }
                    if let crate::ElementKind::Shape(sh) = &mut Arc::make_mut(element).kind {
                        sh.set_warp(posed);
                        return true;
                    }
                    return false;
                }
                let mut skin = skin::Skin::new(element.id, shape.path.clone());
                skin.points = if arm.skinning_method == SkinningMethod::Harmonic {
                    skin::harmonic_path_bindings_with_capture(&skin.rest, &original, shape.fill_rule, shape.fill.is_some(), shape.stroke.as_ref().map(|s| s.width), segments, captures, arm.harmonic_iterations, arm.harmonic_open_width)
                } else if shape.fill.is_some() {
                    skin::geodesic_filled_path_bindings_with_capture(&skin.rest, &original, shape.fill_rule, segments, captures)
                } else { skin::geodesic_path_bindings_with_capture(&skin.rest, &original, segments, captures) };
                let local_matrices: HashMap<BoneId, Affine> = transforms.iter().map(|(id, m)| (*id, inv.mul(m).mul(&original))).collect();
                regions.apply(skin::anchors(&skin.rest).into_iter().map(|p| original.apply(p)), &mut skin.points);
                let bent = skin::deform_with_matrices(&skin, &local_matrices);
                let bent = if active_pushups {
                    let remap = |p: Vec2| { let q = original.apply(p); inv.apply(q + layer_displacement(circles,chains,q)) };
                    Arc::new(anicraft_geom::Path { cmds: bent.cmds.iter().map(|c| match *c {
                        anicraft_geom::PathCmd::MoveTo(p) => anicraft_geom::PathCmd::MoveTo(remap(p)),
                        anicraft_geom::PathCmd::LineTo(p) => anicraft_geom::PathCmd::LineTo(remap(p)),
                        anicraft_geom::PathCmd::QuadTo(h, p) => anicraft_geom::PathCmd::QuadTo(remap(h), remap(p)),
                        anicraft_geom::PathCmd::CubicTo(h, j, p) => anicraft_geom::PathCmd::CubicTo(remap(h), remap(j), remap(p)),
                        anicraft_geom::PathCmd::Close => anicraft_geom::PathCmd::Close,
                    }).collect() })
                } else { bent };
                if *bent != *shape.path {
                    if let crate::ElementKind::Shape(sh) = &mut Arc::make_mut(element).kind { sh.path = bent; changed = true; }
                }
            },
            crate::ElementKind::Camera => {},
            // Symbols are rigidly parented to the bone closest to their origin.
            // Text, groups and placed art follow the same whole-object rule.
            _ => {
                let origin = original.translation();
                let nearest = segments.iter().min_by(|a, b| {
                    let da = anicraft_geom::segment_distance(origin, a.1, a.2);
                    let db = anicraft_geom::segment_distance(origin, b.1, b.2);
                    da.total_cmp(&db)
                });
                if let Some((id, _, _)) = nearest && let Some(m) = transforms.get(id) {
                    let next = m.mul(&original);
                    if next.is_finite() && next != original { Arc::make_mut(element).transform = next; changed = true; }
                }
            }
        }
        changed
    };
    // Avoid dispatching a layer containing only inexpensive rigid transforms.
    if rayon::current_num_threads() > 1 && elements.iter().filter(|el| matches!(el.kind, crate::ElementKind::Shape(_))).take(2).count() == 2 {
        use rayon::prelude::*;
        elements.par_iter_mut().map(deform).reduce(|| false, |a, b| a | b)
    } else {
        elements.iter_mut().map(deform).fold(false, |a, b| a | b)
    }
}

/// One Pushup circle per *joint*, not one per incident bone. This prevents
/// doubled correction at branches and covers terminal joints as well as roots.
/// Legacy shape/instance armatures continue to use their original per-bone data.
pub fn pushup_circles(arm: &Armature, elements: &[Arc<Element>], pose: &Pose) -> Vec<BoneAt> {
    circles_with(arm,elements,pose,|_,_,_|{})
}

/// Stage overlays use the same evaluated rig as skinning.
pub fn layer_rig_pushups(doc:&crate::Document,tl:&crate::Timeline,bones:&crate::Layer,host:crate::LayerId,frame:u32)->Vec<BoneAt> {
    crate::eval::scoped_skeleton(doc,tl,bones,host,frame,None)
        .map(|(rig,pose)|pushup_circles(&rig,&[],&pose)).unwrap_or_default()
}

pub(crate) fn circles_with(arm:&Armature,elements:&[Arc<Element>],pose:&Pose,mut visit:impl FnMut(ElementId,Pushup,&BoneAt))->Vec<BoneAt> {
    let placed = bones_at(arm, elements, pose);
    if !arm.is_layer_rig() { return placed; }
    let mut visited = HashSet::new();
    let mut circles = Vec::new();
    for at in &placed {
        let Some(bone) = arm.bone(at.id) else { continue };
        for (joint, center) in [(bone.parent, at.head), (bone.child, at.tail)] {
            if !visited.insert(joint) { continue; }
            let style = arm.joint_pushup(joint);
            let driver = arm.bones.iter().find(|next| next.parent == joint).map(|next| next.id).unwrap_or(at.id);
            let driven = placed.iter().find(|next| next.id == driver).unwrap_or(at);
            let tangent = (driven.tail - driven.head).normalized();
            let tangent = if tangent == Vec2::ZERO { Vec2::new(1.0, 0.0) } else { tangent };
            let (along, normal, scale) = style.allowed(pose.pushup(driver).0, pose.pushup(driver).1, pose.pushup(driver).2);
            let manual = tangent * along + tangent.perp() * normal;
            let mut shift = manual;
            let mut size = scale;
            let mut reaction = None;
            if style.enabled && let Some((extra,mult)) = style.muscle.and_then(|m|m.response(arm,&placed,style.radius)) {
                let (x,y,s) = style.allowed(along+extra.dot(tangent), normal+extra.dot(tangent.perp()), scale*mult);
                shift = tangent*x + tangent.perp()*y;
                size = s;
                if shift!=manual || size!=scale { reaction=Some((shift-manual,size-scale)); }
            }
            if style.enabled && !arm.t_pose && let Some((offset,dr))=style.muscle.and_then(|m|m.motion) {
                let delta=shift+offset;
                let (x,y,s)=style.allowed(delta.dot(tangent),delta.dot(tangent.perp()),size+dr/style.radius);
                shift=tangent*x+tangent.perp()*y;
                size=s;
                reaction=Some((shift-manual,size-scale));
            }
            let circle=BoneAt {
                reaction,
                head: center, tail: center + tangent, id: driver,
                pushup_center: center + shift,
                pushup_radius: style.radius * size,
                pushup_base: style.radius,
                pushup_falloff_radius: style.falloff(),
                pushup_enabled: style.enabled && !style.muscle.is_some_and(|m|m.enabled && m.viper.enabled),
                ..*at
            };
            visit(joint,style,&circle);
            circles.push(circle);
        }
    }
    circles
}

/// Positional correction from all active Pushup circles. This is a separate,
/// additive local volume modifier *after* normal bone skinning. Neutral radius
/// and zero offset are exactly identity, so changing joint positions at bind
/// time never changes the authored reference geometry. All calculations occur
/// in layer coordinates; the circle frame rotates with the joint tangent.
pub fn pushup_displacement(bones: &[BoneAt], point: Vec2) -> Vec2 {
    layer_displacement(bones,&[],point)
}
pub(crate) fn layer_displacement(bones:&[BoneAt],chains:&[crate::viper::Chain],point:Vec2)->Vec2 {
    let mut delta = Vec2::ZERO;
    let mut reactive = Vec2::ZERO;
    let mut total = 0f32;
    for b in bones.iter().filter(|b| b.pushup_enabled && b.pushup_base > 0.0 && b.pushup_falloff_radius > 0.0) {
        let shift = b.pushup_center - b.head;
        let scale = b.pushup_radius / b.pushup_base;
        if b.reaction.is_none() && shift == Vec2::ZERO && (scale - 1.0).abs() < 1e-6 { continue; }
        let distance = (point - b.head).length();
        let t = (1.0 - distance / b.pushup_falloff_radius).clamp(0.0, 1.0);
        if t == 0.0 { continue; }
        let weight = t * t * (3.0 - 2.0 * t);
        delta = delta + (shift + (point - b.head) * (scale - 1.0)) * weight;
        if let Some((extra,growth)) = b.reaction {
            reactive = reactive + (extra + (point-b.head)*growth)*weight;
            total += weight;
        }
    }
    for chain in chains {
        let (local,w)=chain.displacement(point);
        if local!=Vec2::ZERO {delta=delta+local;reactive=reactive+local;total+=w;}
    }
    if total>1. { delta = delta - reactive*(1.-total.recip()); }
    if delta.is_finite() { delta } else { Vec2::ZERO }
}


    };
}
