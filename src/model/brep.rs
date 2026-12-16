//! Direct edits of the boundary representation: true rounds on straight edges, and
//! face-driven operations (move face, shell, draft, thicken, heal) on flat-faced bodies.
use super::meshbool::{self, Op};
use super::{
    Curve, Edge, Face, Point3, Shell, Solid, Surface, TriMesh, Wire, builder, cross, dot, outward,
    p3, polygon, solid_mesh, sub, v3,
};
use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;
use truck_modeling::{BSplineSurface, InnerSpace, NurbsSurface, Vertex};

type P = [f64; 3];
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: P, s: f64) -> P {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn unit(a: P) -> P {
    scale(a, 1. / dot(a, a).sqrt())
}

/// Replace one straight edge between two flat faces by a cylindrical face tangent to
/// both. Works on outside and inside edges whose ends each meet exactly one more face,
/// square to the edge. `None` when the edge is not of that kind.
pub(super) fn round_edge(body: &Solid, ends: [Point3; 2], r: f64) -> Result<Option<Solid>, String> {
    let near = |p: Point3, q: Point3| (p - q).magnitude() < 1e-6;
    for (si, shell) in body.boundaries().iter().enumerate() {
        let faces: Vec<Face> = shell.face_iter().cloned().collect();
        let mut users: HashMap<_, Vec<usize>> = HashMap::new();
        let mut at: HashMap<_, Vec<Edge>> = HashMap::new();
        let mut hit = None;
        for (i, face) in faces.iter().enumerate() {
            for wire in face.absolute_boundaries() {
                for e in wire.edge_iter() {
                    let list = users.entry(e.id()).or_default();
                    if !list.contains(&i) {
                        list.push(i)
                    }
                    let e = e.absolute_clone();
                    for v in [e.absolute_front(), e.absolute_back()] {
                        let list = at.entry(v.id()).or_default();
                        if !list.iter().any(|x: &Edge| x.id() == e.id()) {
                            list.push(e.clone())
                        }
                    }
                    let (p, q) = (e.absolute_front().point(), e.absolute_back().point());
                    if matches!(e.curve(), Curve::Line(_))
                        && ((near(p, ends[0]) && near(q, ends[1]))
                            || (near(p, ends[1]) && near(q, ends[0])))
                    {
                        hit = Some(e)
                    }
                }
            }
        }
        let Some(e) = hit else { continue };
        let &[f1, f2] = users[&e.id()].as_slice() else {
            return Ok(None);
        };
        if ![f1, f2]
            .iter()
            .all(|&i| matches!(faces[i].surface(), Surface::Plane(_)))
        {
            return Ok(None);
        }
        let (va, vb) = (e.absolute_front().clone(), e.absolute_back().clone());
        let (a, b) = (va.point(), vb.point());
        let len = (b - a).magnitude();
        let t = (b - a) / len;
        // At each end: the neighbouring edge in the first face and the one in the second.
        let side = |v: &Vertex| -> Option<[Edge; 2]> {
            let list = at.get(&v.id())?;
            if list.len() != 3 {
                return None;
            }
            let mut out = [None, None];
            for x in list {
                if x.id() == e.id() {
                    continue;
                }
                if !matches!(x.curve(), Curve::Line(_)) {
                    return None;
                }
                let u = &users[&x.id()];
                if u.contains(&f1) {
                    out[0] = Some(x.clone())
                } else if u.contains(&f2) {
                    out[1] = Some(x.clone())
                }
            }
            let [x, y] = out;
            Some([x?, y?])
        };
        let (Some(ea), Some(eb)) = (side(&va), side(&vb)) else {
            return Ok(None);
        };
        let away = |x: &Edge, v: &Vertex| {
            let o = if x.absolute_front().id() == v.id() {
                x.absolute_back()
            } else {
                x.absolute_front()
            };
            let d = o.point() - v.point();
            (d.magnitude(), d.normalize())
        };
        let da = [away(&ea[0], &va), away(&ea[1], &va)];
        let db = [away(&eb[0], &vb), away(&eb[1], &vb)];
        for k in 0..2 {
            if da[k].1.dot(t).abs() > 1e-9 || (da[k].1 - db[k].1).magnitude() > 1e-9 {
                return Ok(None);
            }
        }
        let (d1, d2) = (da[0].1, da[1].1);
        let half = d1.dot(d2).clamp(-1., 1.).acos() / 2.;
        if !(1e-3..FRAC_PI_2 - 1e-3).contains(&half) {
            return Ok(None);
        }
        let reach = r / half.tan();
        if [da[0].0, da[1].0, db[0].0, db[1].0]
            .iter()
            .any(|&l| reach > l - 1e-6)
        {
            return Err("The fillet radius consumes an adjoining edge.".into());
        }
        let mid = (d1 + d2).normalize() * (r / half.sin() - r);
        let (a1, a2) = (
            builder::vertex(a + d1 * reach),
            builder::vertex(a + d2 * reach),
        );
        let (b1, b2) = (
            builder::vertex(b + d1 * reach),
            builder::vertex(b + d2 * reach),
        );
        let (l1, l2) = (builder::line(&a1, &b1), builder::line(&a2, &b2));
        let arc_a = builder::circle_arc(&a1, &a2, a + mid);
        let arc_b = builder::circle_arc(&b1, &b2, b + mid);
        let mut rep: HashMap<_, Edge> = HashMap::new();
        for (x, old, new) in [
            (&ea[0], &va, &a1),
            (&ea[1], &va, &a2),
            (&eb[0], &vb, &b1),
            (&eb[1], &vb, &b2),
        ] {
            let n = if x.absolute_front().id() == old.id() {
                builder::line(new, x.absolute_back())
            } else {
                builder::line(x.absolute_front(), new)
            };
            rep.insert(x.id(), n);
        }
        let rebuild = |i: usize| -> Result<Face, String> {
            let face = &faces[i];
            let mut wires = vec![];
            for wire in face.absolute_boundaries() {
                let mut list: Vec<Edge> = vec![];
                for x in wire.edge_iter() {
                    let n = if x.id() == e.id() {
                        Some(if i == f1 { &l1 } else { &l2 })
                    } else {
                        rep.get(&x.id())
                    };
                    list.push(match n {
                        Some(n) if x.orientation() => n.clone(),
                        Some(n) => n.inverse(),
                        None => x.clone(),
                    });
                }
                let mut closed = vec![];
                for k in 0..list.len() {
                    let (cur, next) = (&list[k], &list[(k + 1) % list.len()]);
                    closed.push(cur.clone());
                    if cur.back().id() != next.front().id() {
                        let (from, to) = (cur.back().id(), next.front().id());
                        let arc = [&arc_a, &arc_b]
                            .into_iter()
                            .find_map(|arc| {
                                if arc.front().id() == from && arc.back().id() == to {
                                    Some(arc.clone())
                                } else if arc.back().id() == from && arc.front().id() == to {
                                    Some(arc.inverse())
                                } else {
                                    None
                                }
                            })
                            .ok_or("Broken fillet loop.")?;
                        closed.push(arc);
                    }
                }
                wires.push(closed.into_iter().collect::<Wire>());
            }
            let mut out = Face::try_new(wires, face.surface()).map_err(|e| e.to_string())?;
            if !face.orientation() {
                out.invert();
            }
            Ok(out)
        };
        let forward = faces[f1]
            .boundaries()
            .iter()
            .flat_map(|w| w.edge_iter().cloned().collect::<Vec<_>>())
            .find(|x| x.id() == e.id())
            .map(|x| x.front().id() == va.id())
            .ok_or("Missing fillet edge.")?;
        let ring: Wire = if forward {
            vec![l1.inverse(), arc_a.clone(), l2.clone(), arc_b.inverse()]
        } else {
            vec![l1.clone(), arc_b.clone(), l2.inverse(), arc_a.inverse()]
        }
        .into();
        let (Curve::NurbsCurve(c0), Curve::NurbsCurve(c1)) = (arc_a.curve(), arc_b.curve()) else {
            return Ok(None);
        };
        let surface: Surface = NurbsSurface::new(BSplineSurface::homotopy(
            c0.non_rationalized().clone(),
            c1.non_rationalized().clone(),
        ))
        .into();
        let touched = |i: usize| {
            i == f1
                || i == f2
                || faces[i]
                    .absolute_boundaries()
                    .iter()
                    .any(|w| w.edge_iter().any(|x| rep.contains_key(&x.id())))
        };
        let shape = solid_mesh(body);
        let old = shape.volume();
        let expected = r * r * (1. / half.tan() - (FRAC_PI_2 - half)) * len;
        // Convexity: the bisector of the two into-face directions points outside the
        // material for a convex edge (which loses material) and inside for a concave one.
        // Convexity by sampling the material around the edge: a convex edge has the
        // material in less than half the circle, a concave one more than half. This is
        // robust to the extrude leaving faces inverted.
        let mid = a + (b - a) * 0.5;
        let convex = {
            let n0 = d1; // a side-edge direction, in the plane across the edge
            let v0 = t.cross(n0).normalize();
            let step = (r * 0.05).max(1e-3);
            let mut inside = 0;
            for k in 0..8 {
                let ang = std::f64::consts::TAU * k as f64 / 8.;
                let dir = n0 * ang.cos() + v0 * ang.sin();
                let probe = mid + dir * step;
                if shape.contains([probe.x, probe.y, probe.z]) {
                    inside += 1;
                }
            }
            inside <= 4
        };
        if !convex {
            // A concave edge needs a cylinder whose surface matches the arcs from the
            // other side; truck cannot tessellate that boundary consistently.
            return Err("Inside (concave) corners are not rounded yet.".into());
        }
        for flip in [false, true] {
            let blend = if flip {
                let mut f = Face::try_new(vec![ring.inverse()], surface.clone())
                    .map_err(|e| e.to_string())?;
                f.invert();
                f
            } else {
                Face::try_new(vec![ring.clone()], surface.clone()).map_err(|e| e.to_string())?
            };
            let mut out = vec![blend];
            for i in 0..faces.len() {
                out.push(if touched(i) {
                    rebuild(i)?
                } else {
                    faces[i].clone()
                })
            }
            let mut shells = body.boundaries().clone();
            shells[si] = out.into_iter().collect::<Shell>();
            let Ok(done) = Solid::try_new(shells) else {
                continue;
            };
            let measured = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                solid_mesh(&done).volume()
            }));
            if let Ok(v) = measured {
                let change = old - v; // positive removes material, negative adds it
                let ok = if convex {
                    (change - expected).abs() <= expected * 0.02 + old.abs() * 1e-6
                } else {
                    (change + expected).abs() <= expected * 0.02 + old.abs() * 1e-6
                };
                if ok {
                    return Ok(Some(done));
                }
            }
        }
        return Ok(None);
    }
    Ok(None)
}

/// A flat face bounded by straight edges, with loops wound counter-clockwise seen from outside
/// (holes clockwise).
#[derive(Clone, Debug, PartialEq)]
pub struct FlatFace {
    pub normal: P,
    pub point: P,
    pub area: f64,
    pub loops: Vec<Vec<P>>,
}

fn newell(l: &[P]) -> P {
    let mut n = [0.; 3];
    for i in 0..l.len() {
        let (a, b) = (l[i], l[(i + 1) % l.len()]);
        n = add(n, scale(cross(a, b), 0.5));
    }
    n
}

pub fn flat_faces(body: &Solid) -> Vec<FlatFace> {
    let mut out = vec![];
    for shell in body.boundaries() {
        for face in shell.face_iter() {
            if !matches!(face.surface(), Surface::Plane(_)) {
                continue;
            }
            let wires = face.boundaries();
            if wires
                .iter()
                .any(|w| w.edge_iter().any(|e| !matches!(e.curve(), Curve::Line(_))))
            {
                continue;
            }
            let loops: Vec<Vec<P>> = wires
                .iter()
                .map(|w| {
                    w.edge_iter()
                        .map(|e| {
                            let p = e.front().point();
                            [p.x, p.y, p.z]
                        })
                        .collect()
                })
                .collect();
            let total = loops.iter().fold([0.; 3], |n, l| add(n, newell(l)));
            let area = dot(total, total).sqrt();
            if area < 1e-9 {
                continue;
            }
            let outer = loops
                .iter()
                .max_by(|a, b| {
                    let (x, y) = (newell(a), newell(b));
                    dot(x, x).total_cmp(&dot(y, y))
                })
                .unwrap()
                .clone();
            let point = scale(
                outer.iter().fold([0.; 3], |c, p| add(c, *p)),
                1. / outer.len() as f64,
            );
            let mut face = FlatFace {
                normal: scale(total, 1. / area),
                point,
                area,
                loops,
            };
            // The stored point must lie strictly inside, so it can identify the face later.
            let n = outer.len();
            let inner = (0..n)
                .map(|i| {
                    let (a, b, c) = (outer[(i + n - 1) % n], outer[i], outer[(i + 1) % n]);
                    scale(add(add(a, b), c), 1. / 3.)
                })
                .chain((0..n).map(|i| {
                    let (a, b) = (outer[i], outer[(i + 1) % n]);
                    let mid = scale(add(a, b), 0.5);
                    add(mid, scale(unit(cross(face.normal, sub(b, a))), 1e-3))
                }))
                .find(|p| locate(&face, *p) == (false, true));
            if locate(&face, face.point) != (false, true)
                && let Some(p) = inner
            {
                face.point = p;
            }
            out.push(face);
        }
    }
    out
}

fn inside(f: &FlatFace, p: P) -> bool {
    let (edge, odd) = locate(f, p);
    edge || odd
}
/// Whether a point of the face plane is on a boundary edge, and whether it is inside.
fn locate(f: &FlatFace, p: P) -> (bool, bool) {
    let n = f.normal;
    let u = unit(cross(
        n,
        if n[0].abs() < 0.9 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        },
    ));
    let v = cross(n, u);
    let to = |q: P| {
        let d = sub(q, f.point);
        [dot(d, u), dot(d, v)]
    };
    let c = to(p);
    let mut odd = false;
    for l in &f.loops {
        for i in 0..l.len() {
            let (a, b) = (to(l[i]), to(l[(i + 1) % l.len()]));
            let (ab, ac) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
            let len2 = ab[0] * ab[0] + ab[1] * ab[1];
            let t = ((ac[0] * ab[0] + ac[1] * ab[1]) / len2).clamp(0., 1.);
            let e = [ac[0] - ab[0] * t, ac[1] - ab[1] * t];
            if e[0] * e[0] + e[1] * e[1] < 1e-10 {
                return (true, false);
            }
            if (a[1] > c[1]) != (b[1] > c[1])
                && c[0] < a[0] + (c[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
            {
                odd = !odd
            }
        }
    }
    (false, odd)
}

fn pick(faces: &[FlatFace], p: P) -> Result<usize, String> {
    faces
        .iter()
        .position(|f| dot(f.normal, sub(p, f.point)).abs() < 1e-4 && inside(f, p))
        .ok_or_else(|| {
            "No flat face with straight edges lies at a chosen point. Pick the face again.".into()
        })
}

fn prism(loops: &[Vec<P>], start: P, sweep: P) -> Result<Solid, String> {
    let wires: Vec<Wire> = loops
        .iter()
        .map(|l| polygon(&l.iter().map(|p| p3(add(*p, start))).collect::<Vec<_>>()))
        .collect();
    let face = builder::try_attach_plane(&wires).map_err(|e| e.to_string())?;
    outward(builder::tsweep(&face, v3(sweep)))
}

/// Push a flat face out (positive) or in (negative) along its normal. Exact where the
/// neighbouring faces are square to it; sloped neighbours are not extended.
pub(super) fn move_face(body: &Solid, at: P, d: f64) -> Result<Solid, String> {
    if !d.is_finite() || d.abs() < 1e-9 {
        return Err("Enter a distance to move the face.".into());
    }
    let faces = flat_faces(body);
    let f = &faces[pick(&faces, at)?];
    if d > 0. {
        meshbool::combine(
            body,
            &prism(&f.loops, [0.; 3], scale(f.normal, d))?,
            Op::Union,
        )
    } else {
        let tool = prism(&f.loops, scale(f.normal, d), scale(f.normal, -d))?;
        meshbool::combine(body, &tool, Op::Subtract)
    }
}

/// A new solid made by thickening one flat face.
pub(super) fn thicken(
    body: &Solid,
    at: P,
    t: f64,
    reverse: bool,
    mid: bool,
) -> Result<Solid, String> {
    if !t.is_finite() || t <= 1e-9 {
        return Err("Enter a positive thickness.".into());
    }
    let faces = flat_faces(body);
    let f = &faces[pick(&faces, at)?];
    let (start, sweep) = if mid {
        (scale(f.normal, -t / 2.), scale(f.normal, t))
    } else if reverse {
        (scale(f.normal, -t), scale(f.normal, t))
    } else {
        ([0.; 3], scale(f.normal, t))
    };
    prism(&f.loops, start, sweep)
}

fn flat_only(body: &Solid, what: &str) -> Result<(), String> {
    if meshbool::planar(body) {
        Ok(())
    } else {
        Err(format!(
            "{what} needs a body made of flat faces with straight edges."
        ))
    }
}

/// Uniform wall behind every face except the chosen open ones.
pub(super) fn shell_faces(body: &Solid, open: &[P], t: f64) -> Result<Solid, String> {
    flat_only(body, "A multi-face shell")?;
    if !t.is_finite() || t <= 1e-9 {
        return Err("Enter a positive wall thickness.".into());
    }
    let faces = flat_faces(body);
    let mut removed = vec![false; faces.len()];
    for p in open {
        removed[pick(&faces, *p)?] = true;
    }
    if removed.iter().all(|x| *x) {
        return Err("At least one face must keep its wall.".into());
    }
    let base = solid_mesh(body);
    let mut core = base.clone();
    let mut carve = |tool: Solid| -> Result<(), String> {
        core = meshbool::boolean(&core, &solid_mesh(&tool), Op::Subtract)?;
        if core.tris.is_empty() {
            return Err("The wall is thicker than the body.".into());
        }
        Ok(())
    };
    let key = |p: P| p.map(|x| (x / 1e-6).round() as i64);
    let mut owner = HashMap::new();
    for (i, f) in faces.iter().enumerate() {
        for l in &f.loops {
            for k in 0..l.len() {
                owner.insert((key(l[k]), key(l[(k + 1) % l.len()])), i);
            }
        }
    }
    for (i, f) in faces.iter().enumerate() {
        if removed[i] {
            continue;
        }
        carve(prism(&f.loops, [0.; 3], scale(f.normal, -t))?)?;
        for l in &f.loops {
            for k in 0..l.len() {
                let (p, q) = (l[k], l[(k + 1) % l.len()]);
                let Some(&j) = owner.get(&(key(q), key(p))) else {
                    continue;
                };
                let (ni, nj) = (f.normal, faces[j].normal);
                // An inside edge leaves a gap between the two walls: fill the mitre.
                if j > i && !removed[j] && dot(cross(ni, nj), sub(q, p)) < -1e-9 {
                    let m = scale(add(ni, nj), -t / (1. + dot(ni, nj)));
                    let quad = [p, sub(p, scale(ni, t)), add(p, m), sub(p, scale(nj, t))];
                    carve(prism(&[quad.to_vec()], [0.; 3], sub(q, p))?)?;
                }
            }
        }
    }
    meshbool::solid(&meshbool::boolean(&base, &core, Op::Subtract)?)
}

/// Tilt one flat face about the line where it meets the neutral plane (normal `pull`,
/// at `offset`), leaning inward along `pull` for a positive angle. Exact where the
/// neighbouring faces are square to the drafted face.
pub(super) fn draft_face(
    body: &Solid,
    at: P,
    pull: P,
    offset: f64,
    degrees: f64,
) -> Result<Solid, String> {
    flat_only(body, "Face draft")?;
    let th = degrees.to_radians();
    if !th.is_finite() || th.abs() < 1e-6 || th.abs() > 1.4 {
        return Err("The draft angle must be between 0 and 80 degrees.".into());
    }
    let faces = flat_faces(body);
    let f = &faces[pick(&faces, at)?];
    let n = f.normal;
    let along = dot(pull, n);
    if along.abs() > 0.999 {
        return Err("The face is parallel to the neutral plane; pick a side face.".into());
    }
    let g = sub(pull, scale(n, along));
    let q0 = add(
        f.point,
        scale(g, (offset - dot(pull, f.point)) / dot(pull, g)),
    );
    let g = unit(g);
    let tilted = add(scale(n, th.cos()), scale(g, th.sin()));
    let reach = f
        .loops
        .iter()
        .flatten()
        .map(|p| dot(sub(*p, q0), g).abs())
        .fold(0., f64::max);
    let d = reach * th.tan().abs();
    if d < 1e-9 {
        return Err("The face lies on the neutral plane.".into());
    }
    let base = solid_mesh(body);
    let (lo, hi) = base.bounds().ok_or("Empty body.")?;
    let big = (dot(sub(hi, lo), sub(hi, lo)).sqrt() + reach + d) * 4.;
    let hinge = cross(n, g);
    let e2 = cross(hinge, tilted);
    let corner = |s: f64, t: f64| add(q0, add(scale(hinge, s * big), scale(e2, t * big)));
    let quad = vec![
        corner(-1., -1.),
        corner(1., -1.),
        corner(1., 1.),
        corner(-1., 1.),
    ];
    let outside = solid_mesh(&prism(&[quad], [0.; 3], scale(tilted, big))?);
    let local = solid_mesh(&prism(&f.loops, scale(n, -d - 1.), scale(n, 2. * d + 2.))?);
    let cutter = meshbool::boolean(&local, &outside, Op::Intersect)?;
    let grown = meshbool::boolean(
        &base,
        &solid_mesh(&prism(&f.loops, [0.; 3], scale(n, d))?),
        Op::Union,
    )?;
    let out: TriMesh = if cutter.tris.is_empty() {
        grown
    } else {
        meshbool::boolean(&grown, &cutter, Op::Subtract)?
    };
    meshbool::solid(&out)
}

/// Rebuild a flat-faced body so coplanar faces merge and edges split only at real corners.
pub(super) fn heal(body: &Solid) -> Result<Solid, String> {
    flat_only(body, "Heal Edges")?;
    let m = solid_mesh(body);
    meshbool::solid(&meshbool::boolean(&m, &m, Op::Union)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn ell() -> Solid {
        let l = vec![
            [0., 0., 0.],
            [40., 0., 0.],
            [40., 20., 0.],
            [20., 20., 0.],
            [20., 40., 0.],
            [0., 40., 0.],
        ];
        prism(&[l], [0.; 3], [0., 0., 10.]).unwrap()
    }
    fn block() -> Solid {
        let l = vec![[0., 0., 0.], [60., 0., 0.], [60., 40., 0.], [0., 40., 0.]];
        prism(&[l], [0.; 3], [0., 0., 20.]).unwrap()
    }
    fn vol(s: &Solid) -> f64 {
        solid_mesh(s).volume()
    }
    fn curved(s: &Solid) -> usize {
        s.boundaries()[0]
            .face_iter()
            .filter(|f| matches!(f.surface(), Surface::NurbsSurface(_)))
            .count()
    }

    #[test]
    fn rounds_are_single_cylinder_faces_outside_and_inside() {
        let body = ell();
        let quarter = (1. - PI / 4.) * 16. * 10.;
        // Outside corner of a body that is not convex.
        let edge = [Point3::new(40., 0., 0.), Point3::new(40., 0., 10.)];
        let one = round_edge(&body, edge, 4.).unwrap().expect("outside edge");
        assert_eq!(curved(&one), 1);
        assert_eq!(one.boundaries()[0].len(), 9);
        assert!((12000. - vol(&one) - quarter).abs() < 0.3, "{}", vol(&one));
        // The inside (concave) corner is refused.
        let edge = [Point3::new(20., 20., 10.), Point3::new(20., 20., 0.)];
        assert!(round_edge(&one, edge, 4.).is_err());
        // A top edge away from the rounded corner, on the already rounded body.
        let edge = [Point3::new(0., 0., 10.), Point3::new(0., 40., 10.)];
        let three = round_edge(&one, edge, 3.).unwrap().expect("top edge");
        assert_eq!(curved(&three), 2);
        assert!((vol(&one) - vol(&three) - (1. - PI / 4.) * 9. * 40.).abs() < 0.3);
        assert!(
            super::super::step_text(&[("Main".to_string(), std::sync::Arc::new(three))].into())
                .contains("MANIFOLD_SOLID_BREP")
        );
        // Too large a radius is refused; an edge that meets a round falls back.
        let edge = [Point3::new(0., 0., 10.), Point3::new(0., 0., 0.)];
        assert!(round_edge(&body, edge, 45.).is_err());
        let edge = [Point3::new(0., 0., 10.), Point3::new(40., 0., 10.)];
        assert!(round_edge(&one, edge, 2.).unwrap().is_none());
    }

    #[test]
    fn move_face_shell_draft_thicken_and_heal() {
        let body = block();
        let side = [60., 20., 10.];
        assert!((vol(&move_face(&body, side, 5.).unwrap()) - 52000.).abs() < 1e-6);
        assert!((vol(&move_face(&body, side, -5.).unwrap()) - 44000.).abs() < 1e-6);
        assert!(move_face(&body, [30., 20., 10.], 5.).is_err());
        assert!((vol(&thicken(&body, side, 3., false, false).unwrap()) - 2400.).abs() < 1e-6);

        // Open top on an L-shaped body: mitred walls, including the inside corner.
        let l = ell();
        let top = [5., 5., 10.];
        let cup = shell_faces(&l, &[top], 2.).unwrap();
        assert!(
            (vol(&cup) - (12000. - 896. * 8.)).abs() < 1e-6,
            "{}",
            vol(&cup)
        );
        // Two open faces make a sleeve open at both ends.
        let sleeve = shell_faces(&l, &[top, [5., 5., 0.]], 2.).unwrap();
        assert!(
            (vol(&sleeve) - (12000. - 896. * 10.)).abs() < 1e-6,
            "{}",
            vol(&sleeve)
        );
        assert!(shell_faces(&l, &[top], 12.).is_err());

        // Draft from the bottom removes a wedge; from mid-height it adds what it removes.
        let up = [0., 0., 1.];
        let tan = 10f64.to_radians().tan();
        let d = draft_face(&body, side, up, 0., 10.).unwrap();
        assert!((48000. - vol(&d) - 8000. * tan).abs() < 1e-6, "{}", vol(&d));
        let d = draft_face(&body, side, up, 10., 10.).unwrap();
        assert!((vol(&d) - 48000.).abs() < 1e-6, "{}", vol(&d));
        let (_, hi) = solid_mesh(&d).bounds().unwrap();
        assert!((hi[0] - 60. - 10. * tan).abs() < 1e-9);
        assert!(draft_face(&body, [30., 20., 20.], up, 0., 10.).is_err());

        // Heal merges the faces a face-to-face union leaves split.
        let joined = move_face(&body, side, 5.).unwrap();
        let healed = heal(&joined).unwrap();
        assert_eq!(healed.boundaries()[0].len(), 6);
        assert_eq!(flat_faces(&healed).len(), 6);
    }
}
