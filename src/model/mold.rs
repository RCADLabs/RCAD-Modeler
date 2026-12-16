//! Mold design: an oversized block around a part, the part (optionally shrunk for the
//! material) cut out, and the cavity split into core and cavity halves at a parting plane.
use super::meshbool::{self, Op};
use super::{Part, Solid, TriMesh};

/// `parting` is a face of `STUDY_FACES`-style naming; `offset` places the plane.
pub fn mold(
    part: &Part,
    parting: [f64; 3],
    offset: f64,
    margin: f64,
    shrink: f64,
) -> Result<(Solid, Solid, Solid, TriMesh), String> {
    if !margin.is_finite() || margin <= 0. || !(0.0..=0.2).contains(&shrink) {
        return Err("Margin must be positive and shrink 0 to 0.2.".into());
    }
    if parting.iter().filter(|x| x.abs() > 1e-9).count() != 1 {
        return Err("Pick one axis for the parting plane.".into());
    }
    let mut all = TriMesh::default();
    let mut solids: Vec<Solid> = vec![];
    for s in part.values() {
        solids.push(s.as_ref().clone());
        all.append(super::solid_mesh(s));
    }
    if solids.is_empty() {
        return Err("There is no body to mold.".into());
    }
    let (lo, hi) = all.bounds().ok_or("Empty part.")?;
    let (mut blo, mut bhi) = (lo, hi);
    let axis = parting.iter().position(|x| x.abs() > 1e-9).unwrap();
    for a in 0..3 {
        blo[a] -= margin;
        bhi[a] += margin;
    }
    blo[axis] = lo[axis] - margin - (offset - lo[axis]).abs() * shrink;
    bhi[axis] = hi[axis] + margin + (hi[axis] - offset).abs() * shrink;
    if offset <= blo[axis] || offset >= bhi[axis] {
        return Err("The parting plane must cut through the block.".into());
    }
    // The block: a unit cube mapped to the bounds.
    let block = super::cube(blo, bhi)?;
    // The pattern: the part scaled about the origin by the shrink factor.
    let mut pattern = super::solid_mesh(&block);
    for s in &solids {
        let t = if shrink == 0. {
            s.clone()
        } else {
            super::scale_about(s, 1. - shrink)
        };
        pattern = meshbool::boolean(&pattern, &super::solid_mesh(&t), Op::Subtract)?;
    }
    let cavity = meshbool::solid(&pattern)?;
    // The core is the cavity below the plane, the cavity half above it.
    let box_at = |along: f64, d: f64| {
        let (mut lo, mut hi) = (blo, bhi);
        lo[axis] = along;
        hi[axis] = along + d;
        super::cube(lo, hi).map_err(|e| e.to_string())
    };
    let core_slab = box_at(blo[axis], offset - blo[axis])?;
    let cavity_slab = box_at(offset, bhi[axis] - offset)?;
    let core = meshbool::solid(&meshbool::boolean(
        &super::solid_mesh(&cavity),
        &super::solid_mesh(&core_slab),
        Op::Intersect,
    )?)?;
    let cavity_half = meshbool::solid(&meshbool::boolean(
        &super::solid_mesh(&cavity),
        &super::solid_mesh(&cavity_slab),
        Op::Intersect,
    )?)?;
    Ok((block, core, cavity_half, all))
}
