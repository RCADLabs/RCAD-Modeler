// Immutable solids are shared by successive history entries and tentative rebuilds.
use super::{Feature, Kind, Shape, Solid, TOL, apply, dot, solid_mesh, tools};
use std::{collections::BTreeMap, sync::Arc};

pub type Part = BTreeMap<String, Arc<Solid>>;
pub const OPS: [&str; 8] = [
    "union",
    "subtract",
    "intersect",
    "split",
    "copy",
    "delete",
    "keep",
    "join",
];

fn split(s: &Solid, f: &Feature) -> Result<(Solid, Solid), String> {
    let original = solid_mesh(s);
    let (lo, hi) = original.bounds().ok_or("Cannot split an empty solid.")?;
    let (u, v, n) = f.plane.axes();
    let range = |axis| {
        let a = dot(lo, axis);
        let b = dot(hi, axis);
        (a.min(b), a.max(b))
    };
    let (a, b) = range(n);
    if !(f.offset > a + TOL && f.offset < b - TOL) {
        return Err("The split plane must cross the body.".into());
    }
    let (x, x1) = range(u);
    let (y, y1) = range(v);
    let mut cutter = Feature::new(Kind::Extrude, false, 0);
    cutter.plane = f.plane;
    cutter.offset = f.offset;
    cutter.amount = b - f.offset + 1.;
    cutter.shapes.push(Shape::Rect {
        x: x - 1.,
        y: y - 1.,
        w: x1 - x + 2.,
        h: y1 - y + 2.,
    });
    let tool = tools(&cutter, (0., 0.), &[])?
        .pop()
        .ok_or("Missing split tool.")?;
    let positive = super::meshbool::combine(s, &tool, super::meshbool::Op::Intersect)?;
    let negative = super::meshbool::combine(s, &tool, super::meshbool::Op::Subtract)?;
    let va = solid_mesh(&positive).volume();
    let vb = solid_mesh(&negative).volume();
    let volume = original.volume();
    if !(va > 0. && vb > 0. && (va + vb - volume).abs() <= volume * 0.01) {
        return Err("The split failed its volume check.".into());
    }
    Ok((negative, positive))
}

fn update(mut part: Part, f: &Feature, all: &[Feature]) -> Result<Part, String> {
    let valid = |s: &str| {
        !s.is_empty() && s.len() <= 120 && s.trim() == s && !s.chars().any(char::is_control)
    };
    if !valid(&f.target) {
        return Err("Enter a body name without surrounding spaces.".into());
    }
    if f.kind == Kind::InsertPart {
        let solids = super::extras::insert(f)?;
        let many = solids.len() > 1;
        for (i, s) in solids.into_iter().enumerate() {
            let name = if many {
                format!("{}-{}", f.target, i + 1)
            } else {
                f.target.clone()
            };
            if part.contains_key(&name) {
                return Err(format!(
                    "A body named {name} already exists. Give the inserted part another body name."
                ));
            }
            part.insert(name, Arc::new(s));
        }
        return Ok(part);
    }
    if f.kind == Kind::Thicken {
        let body = part
            .get(&f.target)
            .cloned()
            .ok_or_else(|| format!("No body named {}.", f.target))?;
        if !valid(&f.other) || part.contains_key(&f.other) {
            return Err("Thicken needs an unused name for the new body.".into());
        }
        let at = *f.locations.first().ok_or("Pick a face to thicken.")?;
        let new = super::brep::thicken(&body, at, f.amount, f.reverse, f.mid)?;
        part.insert(f.other.clone(), Arc::new(new));
        return Ok(part);
    }
    if f.kind == Kind::Member {
        // A weldment is a multibody part: one body per cut piece.
        for (i, solid) in f.member_solids()?.into_iter().enumerate() {
            let name = format!("{}-{}", f.target, i + 1);
            if part.contains_key(&name) {
                return Err(format!(
                    "A body named {name} already exists. Rename the member's body."
                ));
            }
            part.insert(name, Arc::new(solid));
        }
        return Ok(part);
    }
    let existing = part.get(&f.target).cloned();
    if f.kind != Kind::Body {
        if f.new_body {
            if existing.is_some() || !f.kind.base() || f.cut {
                return Err("New body needs a boss and an unused body name.".into());
            }
        } else if existing.is_none() && !(part.is_empty() && f.kind.base() && !f.cut) {
            return Err(format!("No body named {}.", f.target));
        }
        let result = apply(existing.as_deref().cloned(), f, all)?.ok_or("Empty result.")?;
        part.insert(f.target.clone(), Arc::new(result));
        return Ok(part);
    }
    let body = existing.ok_or_else(|| format!("No body named {}.", f.target))?;
    if !matches!(f.operation.as_str(), "keep" | "delete")
        && (!valid(&f.other) || f.other == f.target)
    {
        return Err("Specify a distinct second body name.".into());
    }
    match f.operation.as_str() {
        "delete" => {
            if part.len() == 1 {
                return Err("Cannot delete the last body.".into());
            }
            part.remove(&f.target);
        }
        "keep" => part.retain(|name, _| name == &f.target),
        "split" | "copy" => {
            if part.contains_key(&f.other) {
                return Err("The output body name is already taken.".into());
            }
            let new = if f.operation == "split" {
                let (a, b) = split(&body, f)?;
                part.insert(f.target.clone(), Arc::new(a));
                b
            } else {
                let mut movement = f.clone();
                movement.kind = Kind::MoveBody;
                apply(Some((*body).clone()), &movement, all)?.ok_or("Empty copy.")?
            };
            part.insert(f.other.clone(), Arc::new(new));
        }
        "union" | "join" | "subtract" | "intersect" => {
            let other = part
                .remove(&f.other)
                .ok_or_else(|| format!("No body named {}.", f.other))?;
            use super::meshbool::{self, Op};
            let op = match f.operation.as_str() {
                "union" => Op::Union,
                "subtract" => Op::Subtract,
                _ => Op::Intersect,
            };
            let result = if f.p[5] == 0. {
                meshbool::combine(&body, &other, op)?
            } else {
                meshbool::faceted(&body, &other, op, f.p[5])?
            };
            let volume = solid_mesh(&result).volume();
            if !volume.is_finite() || volume <= 0. {
                return Err("Invalid body operation result.".into());
            }
            part.insert(f.target.clone(), Arc::new(result));
        }
        _ => return Err("Unknown body operation.".into()),
    }
    Ok(part)
}

pub(super) fn rebuild_step(
    previous: Option<Part>,
    f: &Feature,
    all: &[Feature],
) -> Result<Option<Part>, String> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        update(previous.unwrap_or_default(), f, all)
    }))
    .map_err(|_| "The geometry kernel failed on this body.".to_string())?
    .map(Some)
}
