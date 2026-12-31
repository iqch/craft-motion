//! AC-R415 native_motion.rs. KC stores geometry directly in stage space.
use crate::{Vec2,skin::*,Armature};
use std::sync::Arc;
use serde::{Serialize,Deserialize};
pub use craft_nurbs::{NurbsPath,ControlPoint,geom::Point};
fn closest_point_on_owned_span(piece: &craft_nurbs::NurbsCurve, start: f64, end: f64, authored: Vec2, transform: &impl Fn(Point)->Vec2) -> Result<(f32, Vec2), String> {
    let at = |u: f64| -> Result<Vec2, String> {
        let point = piece.evaluate(u).map_err(|error| format!("NURBS binding evaluation failed: {error}"))?;
        let stage = transform(point);
        if !stage.is_finite() { return Err("non-finite NURBS binding site".into()); }
        Ok(stage)
    };
    let mut best_at = at(start)?;
    let mut best_distance = (best_at - authored).dot(best_at - authored);
    let mut best_index = 0;
    const STEPS: usize = 12;
    for i in 1..=STEPS {
        let u = start + (end - start) * i as f64 / STEPS as f64;
        let candidate = at(u)?;
        let delta = candidate - authored;
        let distance = delta.dot(delta);
        if distance < best_distance { best_distance = distance; best_at = candidate; best_index = i; }
    }
    // Refine the best local interval and return an evaluated point, not the
    // straight-chord projection of a tessellated polyline segment.
    let mut lo = start + (end - start) * best_index.saturating_sub(1) as f64 / STEPS as f64;
    let mut hi = start + (end - start) * (best_index + 1).min(STEPS) as f64 / STEPS as f64;
    const RATIO: f64 = 0.618_033_988_749_894_9;
    for _ in 0..16 {
        let a = hi - (hi - lo) * RATIO;
        let b = lo + (hi - lo) * RATIO;
        let da = at(a)? - authored;
        let db = at(b)? - authored;
        if da.dot(da) <= db.dot(db) { hi = b; } else { lo = a; }
    }
    let refined = at((lo + hi) * 0.5)?;
    let delta = refined - authored;
    let distance = delta.dot(delta);
    if distance < best_distance { Ok((distance, refined)) } else { Ok((best_distance, best_at)) }
}
pub fn owned_spline_attachments(path:&NurbsPath) -> Result<Vec<Vec2>, String> {

    owned_spline_attachments_in(path, |p|Vec2::new(p.x as f32,p.y as f32))
}

/// Evaluate distances in the host's metric, including shear and nonuniform scaling.
pub fn owned_spline_attachments_in(path:&NurbsPath, transform:impl Fn(Point)->Vec2)->Result<Vec<Vec2>,String> {
    let count = path.controls().len();
    if count == 0 { return Ok(Vec::new()); }
    let metadata = serde_json::to_value(path).map_err(|error| format!("NURBS binding topology read failed: {error}"))?;
    let control_start = metadata.get("control_start").and_then(serde_json::Value::as_u64).unwrap_or(0) as usize;
    if control_start >= count { return Err("invalid NURBS control order for bone binding".into()); }
    let controls: Vec<Vec2> = path.controls().iter().map(|cp| {
        transform(cp.position)
    }).collect();
    if controls.iter().any(|p| !p.is_finite()) { return Err("non-finite authored NURBS controls".into()); }
    let mut best: Vec<Option<(f32, Vec2)>> = vec![None; count];
    let mut offset = 0usize;
    for piece in path.pieces() {
        let n = piece.controls().len();
        let degree = piece.degree();
        let knots = piece.knots();
        let span_end = n + if piece.is_periodic() { degree } else { 0 };
        // Visit each knot span once and only its p+1 owning basis controls.
        // Iterating all (control, span) pairs would be quadratic for a large
        // authored NURBS and could stall animation and weight previews.
        for k in degree..span_end {
            let start = knots[k].max(0.0);
            let end = knots[k + 1].min(1.0);
            if end - start <= f64::EPSILON { continue; }
            for basis in k - degree..=k {
                let local_index = basis % n;
                let raw_index = (offset + local_index) % count;
                let control_index = (raw_index + control_start) % count;
                let (distance, site) = closest_point_on_owned_span(piece, start, end, controls[control_index], &transform)?;
                if best[control_index].is_none_or(|(old, _)| distance < old) { best[control_index] = Some((distance, site)); }
            }
        }
        offset += n - 1;
    }
    best.into_iter().enumerate().map(|(index, match_)| {
        match_.map(|(_, site)| site).ok_or_else(|| format!("NURBS control {index} has no owning spline span"))
    }).collect()
}
pub const MAX_RIG_SPAN_PX: f64 = 12.0;
const MAX_RIG_EXTRA_CONTROLS: usize = 512;
const MAX_RIG_CONTROLS: usize = 1_024;

/// Choose insertion parameters from equal **cumulative contour lengths**, not
/// from each adaptive tessellation sample. A max-segment-length sampler also
/// splits at source knot boundaries, corners, and curvature hot spots: inserting
/// at all of those samples over-refines their neighbourhoods and can exhaust
/// the work budget before reaching the remainder of the contour.
///
/// The samples are monotonically ordered by parameter; length_px is measured
/// in stage units. Interpolation only inverts the sampled arclength map to
/// recover knot parameters. Knot insertion itself preserves the exact NURBS.
pub fn uniform_rig_parameters(samples: &[craft_nurbs::CurveSample], budget: usize) -> Vec<f64> {
    let length = samples.last().map_or(0.0, |s| s.length_px);
    if samples.len() < 2 || !length.is_finite() || length <= MAX_RIG_SPAN_PX || budget == 0 { return Vec::new(); }
    // Keep the insert count bounded *before* processing the contour. Even when
    // saturated, the allocation stays uniform across its entire length.
    let count = ((length / MAX_RIG_SPAN_PX).ceil() as usize).saturating_sub(1).min(budget);
    if count == 0 { return Vec::new(); }
    let spacing = length / (count + 1) as f64;
    let mut parameters = Vec::with_capacity(count);
    for i in 1..=count {
        let distance = spacing * i as f64;
        let upper = samples.partition_point(|sample| sample.length_px < distance).clamp(1, samples.len() - 1);
        let lower = upper - 1;
        let before = &samples[lower];
        let after = &samples[upper];
        let d = after.length_px - before.length_px;
        let fraction = if d > 0.0 { ((distance - before.length_px) / d).clamp(0.0, 1.0) } else { 0.0 };
        let u = before.u + (after.u - before.u) * fraction;
        // A zero-length span or a full-multiplicity corner can map targets to
        // identical parameters. Never spend the same knot twice.
        if u.is_finite() && u > 1e-9 && u < 1.0 - 1e-9 && parameters.last().is_none_or(|prev| u - *prev > 1e-10) {
            parameters.push(u);
        }
    }
    parameters
}


#[derive(Clone,PartialEq,Serialize,Deserialize)]
pub struct Curve {
    pub id:u64,pub name:String,pub path:NurbsPath,pub stroke:[u8;3],pub width:f32,
    pub fill:Option<[u8;3]>,pub opacity:f32,pub bind:Option<Bind>,
}
#[derive(Clone,PartialEq,Serialize,Deserialize)]
pub struct Bind {
    #[serde(default)] pub regions: Vec<(u64, BindRegion)>,
    #[serde(default)] pub manual: Vec<Binding>,
    #[serde(default)] pub manual_source: Option<NurbsPath>,
    pub layer:usize,pub harmonic:bool,pub ribbon:f32,pub iterations:u16,
    #[serde(default)] pub capture_limits:Vec<(u64,[f32;4])>,
    #[serde(default)] pub radii:Vec<(u64,f32,f32)>,pub bone:Option<u64>,pub head:f32,pub tail:f32,
}
impl Default for Bind {
    fn default()->Self {Self{regions:Vec::new(),manual:Vec::new(),manual_source:None,layer:0,harmonic:false,ribbon:40.,iterations:64,capture_limits:Vec::new(),radii:Vec::new(),bone:None,head:0.,tail:0.}}
}
impl Bind {
    pub fn capture(&self,id:u64,length:f32)->Capture {
        let (_,h,t)=self.radii.iter().find(|r|r.0==id).copied().unwrap_or((id,self.head,self.tail));
        let default=length.max(1.)*2.;
        let legacy=Capture::from_legacy(id,if h>0.{h}else{default},if t>0.{t}else{default});
        if let Some((_,v))=self.capture_limits.iter().find(|r|r.0==id) {
            Capture{bone:id,head_inner:v[0].clamp(0.01,v[1].max(0.01)),head_outer:v[1].max(0.01),tail_inner:v[2].clamp(0.01,v[3].max(0.01)),tail_outer:v[3].max(0.01)}
        }else{legacy}
    }
}
#[derive(Clone,Debug,PartialEq,Serialize,Deserialize)]
pub struct BindRegion { pub contours:[NurbsPath;2], pub active:bool, pub value:f32, pub mode:BindRegionMode }
#[derive(Clone,Copy,Debug,PartialEq,Eq,Serialize,Deserialize)]
#[serde(rename_all="snake_case")]
pub enum BindRegionMode { Add, Mult, Replace }
pub fn point(cp:&ControlPoint)->Vec2 {Vec2::new(cp.position.x as f32,cp.position.y as f32)}
pub fn sample(path:&NurbsPath)->Vec<Vec2> {
    let n=(path.controls().len()*16).clamp(32,768);
    (0..=n).filter_map(|i|path.evaluate(i as f64/n as f64).ok().map(|p|Vec2::new(p.x as f32,p.y as f32))).collect()
}
type Segment=(u64,Vec2,Vec2);
// Match the shared joint anchors used by FK and AC layer_segments.
fn rest_segments(arm:&Armature)->Vec<Segment> {
    let mut roots=std::collections::HashMap::new();
    let by_child:std::collections::HashMap<_,_>=arm.bones.iter().enumerate().map(|(i,b)|(b.child,i)).collect();
    arm.bones.iter().enumerate().map(|(i,b)| {
        let head=if let Some(j)=by_child.get(&b.parent).copied().filter(|&j|j<i) {
            arm.bones[j].tail
        } else { *roots.entry(b.parent).or_insert(b.head) };
        (b.id,head,b.tail)
    }).collect()
}

// Independent skeletons can share a layer. Include topology in the cache
// since coincident rest points do not imply a shared joint.
fn components(arm:&Armature)->Vec<u64> {
    let mut roots=std::collections::HashMap::new();
    arm.bones.iter().map(|b|{
        let root=roots.get(&b.parent).copied().unwrap_or(b.parent);
        roots.insert(b.child,root);
        root
    }).collect()
}

fn nearest_component(p:Vec2,rest:&[Segment],roots:&[u64])->Option<u64>{
    let mut best=f32::INFINITY;
    let mut result=None;
    for (&(_,a,b),&root) in rest.iter().zip(roots) {
        let ab=b-a;
        let t=((p-a).dot(ab)/ab.dot(ab).max(1e-10)).clamp(0.,1.);
        let distance=p.distance(a+ab*t);
        if distance<best {best=distance;result=Some(root);}
    }
    result
}

pub struct Prepared {roots:Vec<u64>,source:NurbsPath,bind:Bind,rest:Vec<Segment>,path:NurbsPath,weights:Vec<Binding>}
thread_local! {static CACHE:std::cell::RefCell<std::collections::VecDeque<Arc<Prepared>>>=Default::default();}
fn refine(source:&NurbsPath)->NurbsPath {
    let budget=MAX_RIG_CONTROLS.saturating_sub(source.controls().len()).min(MAX_RIG_EXTRA_CONTROLS);
    let mut path=source.clone();
    if budget>3 && let Ok(samples)=source.sample_by_length(craft_nurbs::geom::Affine::new([1.,0.,0.,1.,0.,0.]),craft_nurbs::SamplingOptions{max_segment_length_px:4.,max_deviation_px:0.75}) {
        for u in uniform_rig_parameters(&samples,budget-3) {
            if let Ok(next)=path.insert_vertex(u) {
                if next.controls().len()>source.controls().len()+budget {break}
                path=next;
            }
        }
    }
    path
}
impl Curve {
    pub fn visit_channels(&mut self, mut visit:impl FnMut(&str,&mut f32)) {
        for (name,value) in [("width",&mut self.width),("opacity",&mut self.opacity)] {visit(name,value);}
        self.width=self.width.max(0.);self.opacity=self.opacity.clamp(0.,1.);
        for (prefix,color) in [("stroke",Some(&mut self.stroke)),("fill",self.fill.as_mut())] {
            if let Some(color)=color {for (i,component) in ["r","g","b"].iter().enumerate(){let mut v=color[i] as f32;visit(&format!("{prefix}/{component}"),&mut v);color[i]=v.round().clamp(0.,255.) as u8;}}
        }
        let controls=self.path.controls().to_vec();
        for (i,cp) in controls.iter().enumerate(){
            let (mut x,mut y,mut w)=(cp.position.x as f32,cp.position.y as f32,cp.weight as f32);
            let old=(x,y,w);
            for (name,value) in [("x",&mut x),("y",&mut y),("weight",&mut w)] {visit(&format!("cv/{i}/{name}"),value);}
            if old!=(x,y,w) {if let Ok(path)=self.path.set_control(i,ControlPoint::new(Point::new(x as f64,y as f64),w.max(0.0001) as f64)){self.path=path;}}
        }
    }
    pub fn tween(&mut self,b:&Self,t:f32) {
        if self.path.controls().len()!=b.path.controls().len() || self.path.corners()!=b.path.corners() || self.path.is_periodic()!=b.path.is_periodic(){return}
        let mut path=self.path.clone();
        for (i,(a,z)) in self.path.controls().iter().zip(b.path.controls().iter()).enumerate(){
            let v=point(a).lerp(point(z),t);
            let cp=ControlPoint::new(Point::new(v.x as f64,v.y as f64),a.weight+(z.weight-a.weight)*t as f64);
            let Ok(updated)=path.set_control(i,cp) else{return};
            path=updated;
        }
        self.path=path;
        self.stroke=crate::tint(self.stroke,b.stroke,t);
        if let (Some(x),Some(y))=(self.fill,b.fill){self.fill=Some(crate::tint(x,y,t));}
        self.width=crate::mix(self.width,b.width,t);
        self.opacity=crate::mix(self.opacity,b.opacity,t);
    }
    pub fn posed(&self,arm:&Armature,world:&[(Vec2,Vec2)],delta_mush:bool)->NurbsPath {
        self.prepared(arm).map_or_else(||self.path.clone(),|data|self.deform(arm,world,delta_mush,&data))
    }
    pub fn prepared(&self,arm:&Armature)->Option<Arc<Prepared>> {
        let bind=self.bind.as_ref()?;
        let rest=rest_segments(arm);
        let roots=components(arm);
        if rest.is_empty(){return None}
        CACHE.with(|cache|{
            let mut cache=cache.borrow_mut();
            let index=cache.iter().position(|p|p.source==self.path && p.bind==*bind && p.rest==rest && p.roots==roots);
            if let Some(i)=index {let hit=cache.remove(i).unwrap();cache.push_front(hit);}
            else {
                let (path,weights)=prepare(self,bind,&rest,&roots);
                cache.push_front(Arc::new(Prepared{roots,source:self.path.clone(),path,bind:bind.clone(),rest,weights}));
                cache.truncate(32);
            }
            cache.front().cloned()
        })
    }
    pub fn deform(&self,arm:&Armature,world:&[(Vec2,Vec2)],delta_mush:bool,data:&Prepared)->NurbsPath {
            
            let rest_points:Vec<_>=data.path.controls().iter().map(point).collect();
            let mut posed=Vec::with_capacity(rest_points.len());
            for (cp,w) in data.path.controls().iter().zip(&data.weights) {
                let p=point(cp);
                let mut q=p;
                for &Influence(id,weight) in &w.bones {
                    let Some(j)=data.rest.iter().position(|s|s.0==id) else{continue};
                    let (_,a,b)=data.rest[j];
                    let Some(&(x,y))=world.get(j) else{continue};
                    if (b-a).length()<=1e-6 || (y-x).length()<=1e-6 {continue}
                    let u=(b-a).normalized();let v=(y-x).normalized();
                    let dest=x+(y-x)*((p-a).dot(u)/(b-a).length())+v.perp()*((p-a).dot(u.perp()));
                    q=q+(dest-p)*weight;
                }
                q=q+crate::pushup::displacement(arm,world,q);
                posed.push(q);
            }
            if posed.len()!=rest_points.len(){return self.path.clone()}
            if delta_mush {
                let mut bound:Vec<_>=data.weights.iter().map(|w|!w.bones.is_empty()).collect();
                for &i in data.path.corners(){if let Some(flag)=bound.get_mut(i){*flag=false;}}
                posed=crate::skin_mush::delta_mush_contour(&rest_points,&posed,&bound,data.path.is_periodic());
            }
            if !arm.viper.is_empty() || !arm.muscle_viper.is_empty() {
                crate::pushup::viper::support_contour(arm,&rest_points,&mut posed);
            }
            if posed==rest_points {return data.path.clone()}
            let positions:Vec<_>=posed.iter().map(|q|Point::new(q.x as f64,q.y as f64)).collect();
            data.path.with_control_positions(&positions).unwrap_or_else(|_|self.path.clone())
    }
}

fn prepare(curve:&Curve,bind:&Bind,rest:&[Segment],roots:&[u64])->(NurbsPath,Vec<Binding>){
                let path=if bind.bone.is_some(){curve.path.clone()}else{refine(&curve.path)};
                let sites=owned_spline_attachments(&path).unwrap_or_else(|_|path.controls().iter().map(point).collect());
                // Restrict only unambiguous, automatically bound open paths.
                // Explicit regions, manual painting and multi-rig paths keep their scope.
                let local;
                let rest=if !path.is_periodic() && bind.bone.is_none()
                    && !bind.regions.iter().any(|(_,r)|r.active) && !bind.manual.iter().any(|m|m.manual)
                    && roots.iter().any(|r|Some(r)!=roots.first())
                    && let Some(root)=sites.first().and_then(|&p|nearest_component(p,rest,roots))
                    && sites.iter().all(|&p|nearest_component(p,rest,roots)==Some(root)) {
                    local=rest.iter().zip(roots).filter_map(|(&s,&r)|(r==root).then_some(s)).collect::<Vec<_>>();
                    local.as_slice()
                }else{rest};
                let captures:Vec<_>=rest.iter().map(|s|bind.capture(s.0,s.1.distance(s.2))).collect();
                let mut weights=if let Some(id)=bind.bone {
                    vec![Binding{bones:vec![Influence(id,1.)],manual:true};sites.len()]
                } else {
                    let mut boundary=path.sample_by_length(craft_nurbs::geom::Affine::new([1.,0.,0.,1.,0.,0.]),craft_nurbs::SamplingOptions{max_segment_length_px:4.,max_deviation_px:0.1})
                        .map(|samples|samples.iter().map(|s|Vec2::new(s.point.x as f32,s.point.y as f32)).collect::<Vec<_>>()).unwrap_or_else(|_|sample(&path));
                    boundary.dedup_by(|a,b|a.distance(*b)<1e-5);
                    if path.is_periodic() && boundary.len()>3 && boundary[0].distance(*boundary.last().unwrap())<1e-5 {boundary.pop();}
                    let domain=if path.is_periodic(){Some(Polyline{points:boundary,closed:true})}
                        else if bind.harmonic {open_curve_binding_domain(&boundary,bind.ribbon)}else{None};
                    domain.and_then(|d|if bind.harmonic {
                        surface_harmonic_with_capture(&sites,&[d],FillRule::NonZero,rest,&captures,bind.iterations)
                    } else {surface_geodesic_with_capture(&sites,&[d],FillRule::NonZero,rest,&captures)})
                    .unwrap_or_else(||geodesic_polyline_bindings_with_capture(&sites,rest,path.is_periodic(),&captures))
                };
                apply_regions(bind,&sites,&mut weights);
                for w in &mut weights {w.bones.retain(|i|rest.iter().any(|s|s.0==i.0));}
                if let Some(source)=&bind.manual_source {
                    let old_sites=owned_spline_attachments(source).unwrap_or_else(|_|source.controls().iter().map(point).collect());
                    for (i,w) in weights.iter_mut().enumerate() {
                        if old_sites.len()==sites.len() {
                            if let Some(m)=bind.manual.get(i).filter(|m|m.manual){*w=m.clone();w.normalize(|id|rest.iter().any(|s|s.0==id));}
                            continue
                        }
                        let q=sites[i];
                        let count=old_sites.len().min(bind.manual.len());
                        if count==0 {continue}
                        if let Some(j)=(0..count).find(|&j|old_sites[j].distance(q)<1e-5){if bind.manual[j].manual{*w=bind.manual[j].clone();w.normalize(|id|rest.iter().any(|s|s.0==id));}continue}
                        let mut best=None;
                        for j in 0..count.saturating_sub(if source.is_periodic(){0}else{1}) {
                            let k=(j+1)%count;let d=old_sites[k]-old_sites[j];let t=((q-old_sites[j]).dot(d)/d.dot(d).max(1e-8)).clamp(0.,1.);
                            let dist=q.distance(old_sites[j]+d*t);
                            if best.is_none_or(|(_,_,_,v)|dist<v){best=Some((j,k,t,dist));}
                        }
                        if let Some((j,k,t,_))=best {
                            let mut sums=std::collections::BTreeMap::new();let mut manual=false;
                            for (idx,share) in [(j,1.-t),(k,t)] {let m=&bind.manual[idx];manual|=m.manual && share>0.;for inf in &m.bones{*sums.entry(inf.0).or_insert(0.)+=inf.1*share;}}
                            if manual {*w=Binding{bones:sums.into_iter().map(|(id,v)|Influence(id,v)).collect(),manual:true};w.normalize(|id|rest.iter().any(|s|s.0==id));}
                        }
                    }
                }
    (path,weights)
}

impl Curve {
    pub fn binding_points(&self,arm:&Armature)->Option<(NurbsPath,Vec<Binding>)>{
        let bind=self.bind.as_ref()?;
        let rest=rest_segments(arm);
        let roots=components(arm);
        Some(CACHE.with(|cache|{
            let mut cache=cache.borrow_mut();
            if let Some(i)=cache.iter().position(|p|p.source==self.path && p.bind==*bind && p.rest==rest && p.roots==roots) {let hit=cache.remove(i).unwrap();cache.push_front(hit);}
            else {let (path,weights)=prepare(self,bind,&rest,&roots);cache.push_front(Arc::new(Prepared{roots,source:self.path.clone(),bind:bind.clone(),rest,path,weights}));cache.truncate(32);}
            (cache[0].path.clone(),cache[0].weights.clone())
        }))
    }
}
fn apply_regions(bind:&Bind, sites:&[Vec2], bindings:&mut [Binding]) -> bool {

        use craft_nurbs::geom::{Point, Shape};
        let mut fields=Vec::new();
        for (bone,region) in &bind.regions {
            if !region.active || !region.value.is_finite() {continue;}
            let (Ok(inner),Ok(outer))=(region.contours[0].to_bezpath(0.025),region.contours[1].to_bezpath(0.025)) else {continue};
            let profile=craft_nurbs::colored::Profile{points:vec![[0.,1.],[1.,0.]]};
            if let Ok(field)=craft_nurbs::region::Field::new(&outer,&inner,profile,0.025){fields.push((*bone,region.mode,region.value,outer,field));}
        }
        let mut corrected = false;
        for (site, binding) in sites.iter().zip(bindings) {
            let point = Point::new(f64::from(site.x), f64::from(site.y));
            for (bone, mode, value, outer, field) in &fields {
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
