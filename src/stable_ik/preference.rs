//! Secondary objective in the null space of the achieved endpoint positions.
use super::*;

// Incremental orthogonal projection onto one more linear constraint.
// Re-orthogonalize near straight chains, where the two rows can be dependent.
fn constrain(basis:&mut Vec<Vec<f64>>,step:&mut [f64],mut row:Vec<f64>,rhs:f64){
    let dot=|a:&[f64],b:&[f64]|a.iter().zip(b).map(|(x,y)|x*y).sum::<f64>();
    let error=rhs-dot(&row,step);
    let scale=dot(&row,&row);
    for _ in 0..2 {
        for v in basis.iter(){
            let k=dot(&row,v);
            for (a,b) in row.iter_mut().zip(v){*a-=k*b;}
        }
    }
    let len=dot(&row,&row).sqrt();
    if len<=1e-8*scale.sqrt().max(1.) {return}
    for (d,x) in step.iter_mut().zip(&mut row){*x/=len;*d+=*x*(error/len);}
    basis.push(row);
}

pub(super) fn relax(s:&mut Search<'_>,authored:&Pose,targets:&[Target]){
    let n=s.rays.len();
    let mut active=vec![false;n];
    let mut ends=Vec::new();
    for &(joint,_,strength,_) in targets {
        if strength<=0. {continue}
        let Some(end)=s.arm.bones.iter().position(|b|b.child==joint) else{continue};
        ends.push(end);
        let mut cursor=Some(end);
        while let Some(i)=cursor {active[i]=true;cursor=s.model.parent[i];}
    }
    // An anchor on an ancestor leaves the downstream angles free.
    let driven=s.arm.driven_bones(targets.iter().filter(|t|t.2>0.).map(|t|t.0));
    for (i,j) in authored.0.iter().enumerate(){
        if j.preferred_enabled && driven.contains(&j.bone){active[i]=true;}
    }
    let cost=|p:&Pose|->f32{
        p.0.iter().zip(&authored.0).enumerate().filter(|(i,(_,j))|active[*i] && j.preferred_enabled)
            .map(|(i,(a,j))|wrap(s.arm.bones[i].allow(j.preferred)-a.angle).powi(2)).sum()
    };
    if cost(&s.pose)<1e-10{return}
    let start=s.rays.clone();
    let strain=s.model.strain(&start);
    let mut trial=s.pose.clone();
    let mut rays=start.clone();
    // Reproject after each bounded rotation to remove second-order endpoint drift.
    for _ in 0..8 {
        let old=cost(&s.pose);
        if old<1e-10 {break}
        let mut accepted=false;
        for cut in 0..5 {
            trial.clone_from(&s.pose);
            rays.clone_from(&s.rays);
            for iteration in 0..4 {
                let mut step=vec![0.;n];
                if iteration==0 {
                    for (i,j) in authored.0.iter().enumerate(){
                        if active[i] && j.preferred_enabled {
                            step[i]=wrap(s.arm.bones[i].allow(j.preferred)-trial.0[i].angle) as f64;
                        }
                    }
                }
                let mut basis=Vec::new();
                for &end in &ends{
                    let mut x=vec![0.;n];
                    let mut y=vec![0.;n];
                    let mut cursor=Some(end);
                    while let Some(i)=cursor{
                        let v=rays[end].tail-rays[i].head;
                        x[i]=-v.y as f64;y[i]=v.x as f64;
                        cursor=s.model.parent[i];
                    }
                    let err=start[end].tail-rays[end].tail;
                    constrain(&mut basis,&mut step,x,err.x as f64);
                    constrain(&mut basis,&mut step,y,err.y as f64);
                }
                // Preserve existing spring deflection, including rigid couplings.
                for link in &s.model.springs {
                    let mut row=vec![0.;n];
                    for (k,sign) in [(link.a,-1.),(link.b,1.)]{
                        let mut cursor=Some(k);
                        while let Some(i)=cursor{
                            if active[i]{row[i]+=sign;}
                            cursor=s.model.parent[i];
                        }
                    }
                    constrain(&mut basis,&mut step,row,0.);
                }
                let peak=step.iter().fold(0.0_f64,|a,x|a.max(x.abs()));
                if peak<1e-9 {break}
                let bound=if iteration==0 {0.018*0.5f64.powi(cut)}else{0.006};
                let scale=(bound/peak).min(1.);
                for (i,d) in step.into_iter().enumerate(){
                    if active[i] {trial.0[i].angle=s.arm.bones[i].allow(trial.0[i].angle+(scale*d) as f32);}
                }
                s.model.fk(&trial,&mut rays);
            }
            if cost(&trial)<old-1e-10 && s.accepts(&rays)
                && s.model.strain(&rays)<=strain+1e-5
                && ends.iter().all(|&i|rays[i].tail.distance(start[i].tail)<=0.0005) {
                s.pose.clone_from(&trial);
                s.rays.clone_from(&rays);
                accepted=true;
                break
            }
        }
        if !accepted {break}
    }
}
