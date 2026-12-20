//! Iterative BSP clipping and topology reconstruction for planar solids.
use super::{Curve, Shell, Solid, Surface, TriMesh, Wire, builder, cross, dot, solid_mesh, sub};
use std::collections::{BTreeMap, HashMap, HashSet};
type V = [f64; 3];
const EPS: f64 = 1e-7;

#[derive(Clone, Copy, PartialEq)]
pub enum Op {
    Union,
    Subtract,
    Intersect,
}

#[derive(Clone)]
struct Plane {
    n: V,
    w: f64,
}
#[derive(Clone)]
struct Poly {
    v: Vec<V>,
    plane: Plane,
}

impl Plane {
    fn from(a: V, b: V, c: V) -> Option<Plane> {
        let n = cross(sub(b, a), sub(c, a));
        let len = dot(n, n).sqrt();
        if len < 1e-12 {
            return None;
        }
        let n = [n[0] / len, n[1] / len, n[2] / len];
        Some(Plane { n, w: dot(n, a) })
    }
    fn flip(&mut self) {
        self.n = self.n.map(|x| -x);
        self.w = -self.w;
    }
}
impl Poly {
    fn flip(&mut self) {
        self.v.reverse();
        self.plane.flip();
    }
}

fn split(
    plane: &Plane,
    p: Poly,
    cf: &mut Vec<Poly>,
    cb: &mut Vec<Poly>,
    front: &mut Vec<Poly>,
    back: &mut Vec<Poly>,
) {
    // 0 coplanar, 1 front, 2 back
    let kinds: Vec<u8> =
        p.v.iter()
            .map(|&v| {
                let t = dot(plane.n, v) - plane.w;
                if t < -EPS {
                    2
                } else if t > EPS {
                    1
                } else {
                    0
                }
            })
            .collect();
    let all = kinds.iter().fold(0, |a, k| a | k);
    match all {
        0 => {
            if dot(plane.n, p.plane.n) > 0. {
                cf.push(p)
            } else {
                cb.push(p)
            }
        }
        1 => front.push(p),
        2 => back.push(p),
        _ => {
            let (mut f, mut b) = (vec![], vec![]);
            let n = p.v.len();
            for i in 0..n {
                let j = (i + 1) % n;
                let (ti, tj) = (kinds[i], kinds[j]);
                let (vi, vj) = (p.v[i], p.v[j]);
                if ti != 2 {
                    f.push(vi);
                }
                if ti != 1 {
                    b.push(vi);
                }
                if (ti | tj) == 3 {
                    let t = (plane.w - dot(plane.n, vi)) / dot(plane.n, sub(vj, vi));
                    let m = [
                        vi[0] + (vj[0] - vi[0]) * t,
                        vi[1] + (vj[1] - vi[1]) * t,
                        vi[2] + (vj[2] - vi[2]) * t,
                    ];
                    f.push(m);
                    b.push(m);
                }
            }
            if f.len() >= 3 {
                front.push(Poly {
                    v: f,
                    plane: p.plane.clone(),
                });
            }
            if b.len() >= 3 {
                back.push(Poly {
                    v: b,
                    plane: p.plane.clone(),
                });
            }
        }
    }
}

// A flat tree keeps stack use independent of the number of cutting planes.
#[derive(Default)]
struct Node {
    plane: Option<Plane>,
    children: [Option<usize>; 2],
    polys: Vec<Poly>,
}
struct Tree(Vec<Node>);
const LIMIT: &str = "Boolean subdivision exceeded the working limit.";
impl Tree {
    fn new(polys: Vec<Poly>, budget: &mut usize) -> Result<Self, String> {
        let mut tree = Self(vec![Node::default()]);
        tree.build(polys, budget)?;
        Ok(tree)
    }
    fn build(&mut self, polys: Vec<Poly>, budget: &mut usize) -> Result<(), String> {
        let mut stack = vec![(0, polys)];
        while let Some((i, mut list)) = stack.pop() {
            if list.is_empty() {
                continue;
            }
            let node = &mut self.0[i];
            if node.plane.is_none() {
                let pivot = list.swap_remove(list.len() / 2);
                node.plane = Some(pivot.plane.clone());
                node.polys.push(pivot);
            }
            let plane = node.plane.as_ref().unwrap();
            let (mut front, mut back, mut opposite) = (vec![], vec![], vec![]);
            for p in list {
                *budget = budget.checked_sub(p.v.len()).ok_or(LIMIT)?;
                split(
                    plane,
                    p,
                    &mut node.polys,
                    &mut opposite,
                    &mut front,
                    &mut back,
                );
            }
            node.polys.extend(opposite);
            for (side, part) in [front, back].into_iter().enumerate() {
                if part.is_empty() {
                    continue;
                }
                let child = match self.0[i].children[side] {
                    Some(j) => j,
                    None => {
                        let j = self.0.len();
                        self.0.push(Node::default());
                        self.0[i].children[side] = Some(j);
                        j
                    }
                };
                stack.push((child, part));
            }
        }
        Ok(())
    }
    fn invert(&mut self) {
        for node in &mut self.0 {
            if let Some(p) = &mut node.plane {
                p.flip()
            }
            node.children.swap(0, 1);
            node.polys.iter_mut().for_each(Poly::flip);
        }
    }
    fn clip_to(&mut self, other: &Self, budget: &mut usize) -> Result<(), String> {
        let (mut cf, mut cb) = (vec![], vec![]);
        for node in &mut self.0 {
            let mut stack = vec![(0, std::mem::take(&mut node.polys))];
            while let Some((i, list)) = stack.pop() {
                let cutter = &other.0[i];
                let (mut front, mut back) = (vec![], vec![]);
                for p in list {
                    *budget = budget.checked_sub(p.v.len()).ok_or(LIMIT)?;
                    split(
                        cutter.plane.as_ref().unwrap(),
                        p,
                        &mut cf,
                        &mut cb,
                        &mut front,
                        &mut back,
                    );
                }
                front.append(&mut cf);
                back.append(&mut cb);
                if !front.is_empty() {
                    if let Some(j) = cutter.children[0] {
                        stack.push((j, front))
                    } else {
                        node.polys.extend(front)
                    }
                }
                if !back.is_empty()
                    && let Some(j) = cutter.children[1]
                {
                    stack.push((j, back))
                }
            }
        }
        Ok(())
    }
    fn all(self) -> Vec<Poly> {
        self.0.into_iter().flat_map(|n| n.polys).collect()
    }
}

fn polygons(m: &TriMesh) -> Result<Vec<Poly>, String> {
    let mut out = vec![];
    for t in &m.tris {
        let v = t.map(|i| m.points[i]);
        if let Some(plane) = Plane::from(v[0], v[1], v[2]) {
            out.push(Poly {
                v: v.to_vec(),
                plane,
            });
        }
    }
    if out.is_empty() {
        return Err("Missing solid boundary.".into());
    }
    Ok(out)
}

pub(super) fn boolean(a: &TriMesh, b: &TriMesh, op: Op) -> Result<TriMesh, String> {
    let mut budget = 80_000_000;
    let mut a = Tree::new(polygons(a)?, &mut budget)?;
    let mut b = Tree::new(polygons(b)?, &mut budget)?;
    if op != Op::Union {
        a.invert()
    }
    if op == Op::Intersect {
        b.clip_to(&a, &mut budget)?;
        b.invert();
        a.clip_to(&b, &mut budget)?;
        b.clip_to(&a, &mut budget)?;
    } else {
        a.clip_to(&b, &mut budget)?;
        b.clip_to(&a, &mut budget)?;
        b.invert();
        b.clip_to(&a, &mut budget)?;
        b.invert();
    }
    a.build(b.all(), &mut budget)?;
    if op != Op::Union {
        a.invert()
    }
    heal(a.all(), &mut budget)
}

fn pairs(ring: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
    ring.iter()
        .copied()
        .zip(ring.iter().copied().cycle().skip(1))
}

// Weld across bin boundaries, then split unmatched edges at all incident vertices.
// Each fragment is convex. A centre fan keeps collinear boundary subdivisions.
fn heal(polys: Vec<Poly>, budget: &mut usize) -> Result<TriMesh, String> {
    let mut m = TriMesh::default();
    let mut bins = HashMap::<[i64; 3], Vec<usize>>::new();
    let mut rings = vec![];
    let mut edges = HashSet::new();
    for p in polys {
        let mut ring = vec![];
        for v in p.v {
            let key = v.map(|x| (x / EPS).floor() as i64);
            let mut found = None;
            'search: for x in -1..=1 {
                for y in -1..=1 {
                    for z in -1..=1 {
                        if let Some(ids) = bins.get(&[key[0] + x, key[1] + y, key[2] + z]) {
                            for &i in ids {
                                let d = sub(m.points[i], v);
                                if dot(d, d) <= EPS * EPS {
                                    found = Some(i);
                                    break 'search;
                                }
                            }
                        }
                    }
                }
            }
            let id = found.unwrap_or_else(|| {
                let i = m.points.len();
                m.points.push(v);
                bins.entry(key).or_default().push(i);
                i
            });
            if ring.last() != Some(&id) {
                ring.push(id)
            }
        }
        if ring.first() == ring.last() {
            ring.pop();
        }
        if ring.len() < 3 {
            continue;
        }
        for edge in pairs(&ring) {
            if !edges.insert(edge) {
                return Err("Duplicate oriented Boolean edge.".into());
            }
        }
        rings.push(ring);
    }
    let mut exposed = vec![false; m.points.len()];
    for &(a, b) in &edges {
        if !edges.contains(&(b, a)) {
            exposed[a] = true;
            exposed[b] = true;
        }
    }
    let sorted: [Vec<usize>; 3] = std::array::from_fn(|k| {
        let mut ids: Vec<_> = (0..m.points.len()).filter(|&i| exposed[i]).collect();
        ids.sort_unstable_by(|&a, &b| m.points[a][k].total_cmp(&m.points[b][k]));
        ids
    });
    for ring in rings {
        let mut healed = vec![];
        for (i, j) in pairs(&ring) {
            healed.push(i);
            if edges.contains(&(j, i)) {
                continue;
            }
            let (a, b) = (m.points[i], m.points[j]);
            let d = sub(b, a);
            let k = (0..3)
                .max_by(|&i, &j| d[i].abs().total_cmp(&d[j].abs()))
                .unwrap();
            let ids = &sorted[k];
            let lo = ids.partition_point(|&i| m.points[i][k] < a[k].min(b[k]) - EPS);
            let hi = ids.partition_point(|&i| m.points[i][k] <= a[k].max(b[k]) + EPS);
            *budget = budget.checked_sub(hi - lo).ok_or(LIMIT)?;
            let mut hits = vec![];
            for &h in &ids[lo..hi] {
                if h == i || h == j {
                    continue;
                }
                let r = sub(m.points[h], a);
                let t = dot(r, d) / dot(d, d);
                let e = sub(r, d.map(|x| x * t));
                if t > 0. && t < 1. && dot(e, e) <= EPS * EPS {
                    hits.push((t, h))
                }
            }
            hits.sort_by(|a, b| a.0.total_cmp(&b.0));
            healed.extend(hits.into_iter().map(|(_, h)| h));
        }
        if let &[a, b, c] = healed.as_slice() {
            m.tris.push([a, b, c]);
        } else {
            let centre = std::array::from_fn(|k| {
                ring.iter().map(|&i| m.points[i][k]).sum::<f64>() / ring.len() as f64
            });
            let id = m.points.len();
            m.points.push(centre);
            m.tris.extend(pairs(&healed).map(|(a, b)| [a, b, id]));
        }
    }
    let mut sides = HashSet::new();
    for tri in &m.tris {
        for edge in pairs(tri) {
            if !sides.insert(edge) {
                return Err("Non-manifold Boolean edge.".into());
            }
        }
    }
    if sides.iter().any(|&(a, b)| !sides.contains(&(b, a))) {
        return Err("Open Boolean boundary.".into());
    }
    Ok(m)
}

// Merge adjacent coplanar triangles. Interior edges disappear; outer loops
// and inner trimming loops retain opposite winding and share topological edges.
pub(super) fn solid(m: &TriMesh) -> Result<Solid, String> {
    if m.tris.is_empty() {
        return Err("Boolean leaves no solid.".into());
    }
    let mut owners = HashMap::new();
    let mut planes = vec![];
    for (i, t) in m.tris.iter().enumerate() {
        let [a, b, c] = t.map(|v| m.points[v]);
        planes.push(Plane::from(a, b, c).ok_or("Degenerate Boolean face.")?);
        for edge in pairs(t) {
            owners.insert(edge, i);
        }
    }
    // A straight boundary can change neighbours halfway along it. Remove
    // subdivisions only if both incident faces can remove the same vertex.
    let mut degree = vec![0usize; m.points.len()];
    for (&(a, b), &i) in &owners {
        let j = owners[&(b, a)];
        if dot(planes[i].n, planes[j].n) <= 1. - 1e-12 {
            degree[a] += 1;
        }
    }
    let verts: Vec<_> = m
        .points
        .iter()
        .map(|&p| builder::vertex(super::p3(p)))
        .collect();
    let mut lines = HashMap::new();
    let mut done = vec![false; m.tris.len()];
    let mut shell = Shell::new();
    for (root, plane) in planes.iter().enumerate() {
        if done[root] {
            continue;
        }
        done[root] = true;
        let mut todo = vec![root];
        let mut rim = BTreeMap::new();
        while let Some(i) = todo.pop() {
            for (a, b) in pairs(&m.tris[i]) {
                let j = owners[&(b, a)];
                if dot(plane.n, planes[j].n) > 1. - 1e-12
                    && m.tris[j]
                        .iter()
                        .all(|&v| (dot(plane.n, m.points[v]) - plane.w).abs() < EPS)
                {
                    if !done[j] {
                        done[j] = true;
                        todo.push(j);
                    }
                } else if rim.insert(a, b).is_some() {
                    return Err("Pinched face boundary.".into());
                }
            }
        }
        let mut wires = vec![];
        while let Some((&start, _)) = rim.first_key_value() {
            let mut ring = vec![];
            let mut a = start;
            loop {
                ring.push(a);
                a = rim.remove(&a).ok_or("Broken trimming loop.")?;
                if a == start {
                    break;
                }
            }
            let n = ring.len();
            let mut corners = vec![];
            for i in 0..n {
                let (p, q, r) = (
                    m.points[ring[(i + n - 1) % n]],
                    m.points[ring[i]],
                    m.points[ring[(i + 1) % n]],
                );
                let d = sub(r, p);
                let area = cross(sub(q, p), d);
                if degree[ring[i]] != 2 || dot(area, area) > EPS * EPS * dot(d, d) {
                    corners.push(ring[i])
                }
            }
            if corners.len() < 3 {
                return Err("Collapsed Boolean loop.".into());
            }
            let origin = m.points[corners[0]];
            let area: f64 = pairs(&corners)
                .map(|(a, b)| {
                    dot(
                        plane.n,
                        cross(sub(m.points[a], origin), sub(m.points[b], origin)),
                    )
                })
                .sum();
            let wire: Wire = pairs(&corners)
                .map(|(a, b)| {
                    let key = (a.min(b), a.max(b));
                    let edge = lines
                        .entry(key)
                        .or_insert_with(|| builder::line(&verts[key.0], &verts[key.1]));
                    if a < b { edge.clone() } else { edge.inverse() }
                })
                .collect();
            if area > 0. {
                wires.insert(0, wire)
            } else {
                wires.push(wire)
            }
        }
        shell.push(builder::try_attach_plane(&wires).map_err(|e| e.to_string())?);
    }
    let mut shells = shell.connected_components();
    // STEP requires the outside shell first. Additional shells must bound voids.
    let mut outer = None;
    for (i, sh) in shells.iter().enumerate() {
        let part = Solid::try_new(vec![sh.clone()]).map_err(|e| e.to_string())?;
        if solid_mesh(&part).volume() > 0. && outer.replace(i).is_some() {
            return Err("Result separates into multiple bodies. Use separate targets.".into());
        }
    }
    shells.swap(0, outer.ok_or("No exterior shell.")?);
    let result = Solid::try_new(shells).map_err(|e| e.to_string())?;
    if !result.is_geometric_consistent() {
        return Err("Reconstructed edges do not lie on their faces.".into());
    }
    let v = m.volume();
    let check = solid_mesh(&result).volume();
    if !(v > 0. && (check - v).abs() < 1e-7 * v.max(1.)) {
        return Err("Boolean reconstruction failed volume validation.".into());
    }
    Ok(result)
}

pub(super) fn planar(s: &Solid) -> bool {
    s.boundaries().iter().all(|sh| {
        sh.face_iter().all(|f| {
            matches!(f.surface(), Surface::Plane(_))
                && f.boundaries()
                    .iter()
                    .all(|w| w.edge_iter().all(|e| matches!(e.curve(), Curve::Line(_))))
        })
    })
}

// Parallel round extrusions admit analytic trims. Infer a cylinder only
// from two circular caps joined by axial generators, never from a mesh fit.
use super::{Point3, Rad, V3};
use truck_modeling::{BoundedCurve, InnerSpace, ParametricCurve};

struct Cylinder {
    base: Point3,
    axis: V3,
    r: f64,
    h: f64,
    u: V3,
}

fn circle(w: &Wire) -> Option<(Point3, f64, V3)> {
    let mut samples = vec![];
    for edge in w.edge_iter() {
        let c = edge.oriented_curve();
        if !matches!(c, Curve::NurbsCurve(_)) {
            return None;
        }
        let (a, b) = c.range_tuple();
        for i in 0..8 {
            samples.push(c.subs(a + (b - a) * i as f64 / 8.));
        }
    }
    let p = samples[0];
    let x = samples[samples.len() / 3] - p;
    let y = samples[2 * samples.len() / 3] - p;
    let n = x.cross(y);
    if n.magnitude() < EPS * EPS {
        return None;
    }
    let center =
        p + (y.cross(n) * x.magnitude2() + n.cross(x) * y.magnitude2()) / (2. * n.magnitude2());
    let r = (p - center).magnitude();
    if r <= EPS
        || samples
            .iter()
            .any(|&q| ((q - center).magnitude() - r).abs() > EPS)
    {
        return None;
    }
    Some((center, r, (p - center) / r))
}
fn cylinder(s: &Solid) -> Option<Cylinder> {
    let [shell] = s.boundaries().as_slice() else {
        return None;
    };
    let mut caps = vec![];
    for face in shell.face_iter() {
        match face.surface() {
            Surface::Plane(_) => {
                let loops = face.boundaries();
                if loops.len() != 1 {
                    return None;
                }
                caps.push(circle(&loops[0])?);
            }
            Surface::NurbsSurface(_) => {}
            _ => return None,
        }
    }
    let &[(base, r, u), (end, r2, _)] = caps.as_slice() else {
        return None;
    };
    let h = (end - base).magnitude();
    if h <= EPS || (r - r2).abs() > EPS {
        return None;
    }
    let axis = (end - base) / h;
    if axis.dot(u).abs() > 1e-9 {
        return None;
    }
    let mut generators = 0;
    for edge in s.edge_iter() {
        let p = edge.front().point();
        let q = edge.back().point();
        if matches!(edge.curve(), Curve::Line(_)) {
            if ((q - p).magnitude() - h).abs() > EPS || (q - p).cross(axis).magnitude() > EPS {
                return None;
            }
            generators += 1;
        } else {
            let z = (p - base).dot(axis);
            if z.abs().min((z - h).abs()) > EPS || (q - p).dot(axis).abs() > EPS {
                return None;
            }
        }
    }
    (generators >= 2).then_some(Cylinder {
        base,
        axis,
        r,
        h,
        u,
    })
}

// Use a shared ring for both caps and the side. Independent surface
// tessellations can leave nearly coincident chords at a flush cut.
impl Cylinder {
    fn facets(&self, tol: f64) -> Result<TriMesh, String> {
        let Self {
            base,
            axis,
            r,
            h,
            u,
        } = *self;
        let step = (1. - (tol / r).min(1.)).acos();
        let n = (std::f64::consts::PI / step).ceil().max(8.) as usize;
        if n > 4096 {
            return Err(LIMIT.into());
        }
        let v = axis.cross(u);
        let mut m = TriMesh::default();
        for i in 0..n {
            let (sin, cos) = (std::f64::consts::TAU * i as f64 / n as f64).sin_cos();
            let p = base + (u * cos + v * sin) * r;
            for q in [p, p + axis * h] {
                m.points.push([q.x, q.y, q.z])
            }
            let a = 2 * i;
            let b = (a + 2) % (2 * n);
            m.tris.extend([
                [a, b, b + 1],
                [a, b + 1, a + 1],
                [2 * n, b, a],
                [2 * n + 1, a + 1, b + 1],
            ]);
        }
        for q in [base, base + axis * h] {
            m.points.push([q.x, q.y, q.z])
        }
        Ok(m)
    }
}
fn round_pair(a: &Solid, b: &Solid, op: Op) -> Option<Result<Solid, String>> {
    let ca = cylinder(a)?;
    let cb = cylinder(b)?;
    let Cylinder {
        base,
        axis,
        r,
        h,
        u,
    } = ca;
    if axis.cross(cb.axis).magnitude() * cb.h > EPS {
        return None;
    }
    let z = (cb.base - base).dot(axis);
    let z1 = z + cb.axis.dot(axis) * cb.h;
    let (lo, hi) = (z.min(z1), z.max(z1));
    let shift = cb.base - base - axis * z;
    let d = shift.magnitude();
    let r2 = cb.r;
    let empty = || Err("Boolean leaves no solid.".to_string());
    let separate = || Err("Contact does not join the cylinders into one solid.".to_string());
    let make =
        |bottom: f64, top: f64| super::cylinder(base + axis * bottom, axis, u, r, top - bottom);
    if d <= EPS && (r - r2).abs() <= EPS && hi >= -EPS && lo <= h + EPS {
        return Some(match op {
            Op::Union => make(lo.min(0.), hi.max(h)),
            Op::Intersect if hi.min(h) - lo.max(0.) > EPS => make(lo.max(0.), hi.min(h)),
            Op::Intersect => empty(),
            Op::Subtract if hi <= EPS || lo >= h - EPS => Ok(a.clone()),
            Op::Subtract if lo <= EPS && hi >= h - EPS => empty(),
            Op::Subtract if lo <= EPS => make(hi, h),
            Op::Subtract if hi >= h - EPS => make(0., lo),
            Op::Subtract => separate(),
        });
    }
    if d >= r + r2 - EPS || hi <= EPS || lo >= h - EPS {
        if op == Op::Union && d < r + r2 - EPS && (hi.abs() < EPS || (lo - h).abs() < EPS) {
            return None;
        }
        return Some(match op {
            Op::Union => separate(),
            Op::Intersect => empty(),
            Op::Subtract => Ok(a.clone()),
        });
    }
    if op == Op::Union && (lo.abs() > EPS || (hi - h).abs() > EPS) {
        return None;
    }
    if op == Op::Subtract && (lo > EPS || hi < h - EPS) {
        return None;
    }
    let bottom = if op == Op::Intersect { lo.max(0.) } else { 0. };
    let top = if op == Op::Intersect { hi.min(h) } else { h };
    let origin = base + axis * bottom;
    let sweep = |wires: Vec<Wire>| {
        let face = builder::try_attach_plane(&wires).map_err(|e| e.to_string())?;
        super::outward(builder::tsweep(&face, axis * (top - bottom)))
    };
    if d <= (r - r2).abs() + EPS {
        let smaller = if r <= r2 { a } else { b };
        return Some(match op {
            Op::Union => Ok(if r <= r2 { b } else { a }.clone()),
            Op::Intersect if h == cb.h && lo.abs() < EPS => Ok(smaller.clone()),
            Op::Intersect => super::cylinder(
                if r <= r2 { origin } else { origin + shift },
                axis,
                u,
                r.min(r2),
                top - bottom,
            ),
            Op::Subtract if r <= r2 => empty(),
            Op::Subtract if d + r2 >= r - EPS => {
                Err("An internally tangent bore leaves a zero-thickness wall.".into())
            }
            Op::Subtract => {
                let ring = |c: Point3, r: f64| -> Wire {
                    builder::rsweep(&builder::vertex(c + u * r), c, axis, Rad(7.))
                };
                sweep(vec![ring(origin, r), ring(origin + shift, r2).inverse()])
            }
        });
    }
    // The common chord splits each circle into an inside and outside arc.
    let ex = shift / d;
    let ey = axis.cross(ex);
    let x = (r * r - r2 * r2 + d * d) / (2. * d);
    let y = (r * r - x * x).max(0.).sqrt();
    let p = builder::vertex(origin + ex * x - ey * y);
    let q = builder::vertex(origin + ex * x + ey * y);
    let left = op == Op::Union;
    let arcs = vec![
        builder::circle_arc(
            &p,
            &q,
            origin + ex * if op == Op::Intersect { r } else { -r },
        ),
        builder::circle_arc(&q, &p, origin + shift + ex * if left { r2 } else { -r2 }),
    ];
    Some(sweep(vec![arcs.into()]))
}
pub(super) fn combine(a: &Solid, b: &Solid, op: Op) -> Result<Solid, String> {
    if planar(a) && planar(b) {
        return faceted(a, b, op, 0.);
    }
    if let Some(result) = round_pair(a, b, op) {
        return result;
    }
    // Preserve analytic surfaces; do not silently replace cylinders or splines
    // with their display tessellation when an intersection fails.
    let trimmed = match op {
        Op::Union => truck_shapeops::or(a, b, super::TOL),
        Op::Subtract => {
            let mut cutter = b.clone();
            cutter.not();
            truck_shapeops::and(a, &cutter, super::TOL)
        }
        Op::Intersect => truck_shapeops::and(a, b, super::TOL),
    }
    .ok_or("Could not trim the curved surfaces.")?;
    if trimmed.boundaries().is_empty() {
        return Err("Boolean leaves no solid.".into());
    }
    let result = Solid::try_new(trimmed.boundaries().clone())
        .map_err(|e| format!("Invalid curved Boolean: {e}"))?;
    // truck_shapeops sometimes returns a closed but wrong solid (a cut that adds volume).
    // Reject anything outside the bounds the inputs allow, so the caller retries.
    // ponytail: three display tessellations per curved Boolean; cache them if rebuilds get slow.
    let (va, vb, v) = (
        solid_mesh(a).volume(),
        solid_mesh(b).volume(),
        solid_mesh(&result).volume(),
    );
    let slack = va.min(vb).abs() * 0.02 + 1e-6;
    let (min, max) = match op {
        Op::Union => (va.max(vb), va + vb),
        Op::Subtract => (va - vb, va),
        Op::Intersect => (0., va.min(vb)),
    };
    if !(v.is_finite() && v >= min - slack && v <= max + slack) {
        return Err("Curved Boolean violates input volume bounds.".into());
    }
    Ok(result)
}

// Translate before clipping so a distant model origin doesn't dominate
// plane evaluation or the weld grid. Keep tolerances in drawing units.
pub(super) fn faceted(a: &Solid, b: &Solid, op: Op, tol: f64) -> Result<Solid, String> {
    if tol != 0. && !(0.001..=1.).contains(&tol) {
        return Err("Facet tolerance must be 0.001 to 1 mm.".into());
    }
    let tessellate = |s| {
        if tol == 0. || planar(s) {
            Ok(solid_mesh(s))
        } else if let Some(c) = cylinder(s) {
            c.facets(tol)
        } else {
            Ok(super::tessellate(s, Some(tol)))
        }
    };
    let (mut ma, mut mb) = (tessellate(a)?, tessellate(b)?);
    let (lo, hi) = ma.bounds().ok_or("Empty Boolean input.")?;
    let origin = std::array::from_fn(|i| lo[i] + (hi[i] - lo[i]) / 2.);
    for m in [&mut ma, &mut mb] {
        for p in &mut m.points {
            *p = sub(*p, origin);
            if p.iter().any(|x| !x.is_finite() || x.abs() > 1e8) {
                return Err("Boolean exceeds working coordinate range.".into());
            }
        }
    }
    let out = boolean(&ma, &mb, op)?;
    let (va, vb, v) = (ma.volume(), mb.volume(), out.volume());
    let (min, max) = match op {
        Op::Union => (va.max(vb), va + vb),
        Op::Subtract => ((va - vb).max(0.), va),
        Op::Intersect => (0., va.min(vb)),
    };
    let epsilon = (va + vb).max(1.) * 1e-8;
    if !(va > 0. && vb > 0. && v >= min - epsilon && v <= max + epsilon) {
        return Err("Boolean violates input volume bounds.".into());
    }
    let result = solid(&out)?;
    Ok(builder::translated(&result, super::v3(origin)))
}
#[cfg(test)]
mod tests {
    use super::*;

    fn cuboid(lo: V, hi: V) -> TriMesh {
        let p = |i: usize| {
            [
                if i & 1 == 0 { lo[0] } else { hi[0] },
                if i & 2 == 0 { lo[1] } else { hi[1] },
                if i & 4 == 0 { lo[2] } else { hi[2] },
            ]
        };
        let mut m = TriMesh {
            points: (0..8).map(p).collect(),
            tris: vec![],
        };
        for q in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            m.tris.push([q[0], q[1], q[2]]);
            m.tris.push([q[0], q[2], q[3]]);
        }
        m
    }
    fn vol(m: &TriMesh) -> f64 {
        m.volume().abs()
    }

    #[test]
    fn overlap_union_cut_and_common() {
        let a = cuboid([0.; 3], [10.; 3]);
        let b = cuboid([5., 5., 5.], [15., 15., 15.]);
        assert!((vol(&boolean(&a, &b, Op::Union).unwrap()) - 1875.).abs() < 1e-6);
        assert!((vol(&boolean(&a, &b, Op::Subtract).unwrap()) - 875.).abs() < 1e-6);
        assert!((vol(&boolean(&a, &b, Op::Intersect).unwrap()) - 125.).abs() < 1e-6);
    }

    #[test]
    fn shared_face_joins_and_flush_cut_removes() {
        let a = cuboid([0.; 3], [10.; 3]);
        // Touching on the whole x = 10 face: the exact case the B-rep kernel refuses.
        let next = cuboid([10., 0., 0.], [20., 10., 10.]);
        assert!((vol(&boolean(&a, &next, Op::Union).unwrap()) - 2000.).abs() < 1e-6);
        // A pocket whose side walls lie on the body's own faces.
        let slab = cuboid([-1., 0., 0.], [5., 10., 10.]);
        assert!((vol(&boolean(&a, &slab, Op::Subtract).unwrap()) - 500.).abs() < 1e-6);
        // Identical solids.
        assert!((vol(&boolean(&a, &a.clone(), Op::Union).unwrap()) - 1000.).abs() < 1e-6);
        assert!(vol(&boolean(&a, &a.clone(), Op::Subtract).unwrap()) < 1e-6);
    }

    #[test]
    fn disjoint_and_nested() {
        let a = cuboid([0.; 3], [10.; 3]);
        let far = cuboid([50., 0., 0.], [60., 10., 10.]);
        assert!((vol(&boolean(&a, &far, Op::Union).unwrap()) - 2000.).abs() < 1e-6);
        assert!(vol(&boolean(&a, &far, Op::Intersect).unwrap()) < 1e-6);
        let inner = cuboid([2.; 3], [4.; 3]);
        assert!((vol(&boolean(&a, &inner, Op::Subtract).unwrap()) - 992.).abs() < 1e-6);
    }
    #[test]
    fn shared_faces_rebuild_as_trimmed_planes() {
        let a = cuboid([0.; 3], [10.; 3]);
        let b = cuboid([10., 0., 0.], [20., 10., 10.]);
        let joined = solid(&boolean(&a, &b, Op::Union).unwrap()).unwrap();
        assert_eq!(joined.boundaries()[0].len(), 6);
        assert_eq!(super::super::flat_edges(&joined).len(), 12);
        let through = cuboid([2., 2., 0.], [8., 8., 10.]);
        let cut = solid(&boolean(&a, &through, Op::Subtract).unwrap()).unwrap();
        assert_eq!(cut.boundaries()[0].len(), 10);
        assert!((solid_mesh(&cut).volume() - 640.).abs() < 1e-6);
        let cavity = cuboid([2.; 3], [8.; 3]);
        let hollow = solid(&boolean(&a, &cavity, Op::Subtract).unwrap()).unwrap();
        assert_eq!(hollow.boundaries().len(), 2);
        assert!((solid_mesh(&hollow).volume() - 784.).abs() < 1e-6);
    }
    #[test]
    fn large_partition_and_tangent_cylinder() {
        let mut tube = TriMesh::default();
        let n = 1024;
        for i in 0..n {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            for z in [0., 10.] {
                tube.points.push([t.cos(), t.sin(), z])
            }
            let a = 2 * i;
            let b = (a + 2) % (2 * n);
            tube.tris.extend([
                [a, b, b + 1],
                [a, b + 1, a + 1],
                [2 * n, b, a],
                [2 * n + 1, a + 1, b + 1],
            ]);
        }
        tube.points.extend([[0.; 3], [0., 0., 10.]]);
        let block = cuboid([1., -2., 0.], [3., 2., 10.]);
        assert!(
            boolean(&block, &tube, Op::Intersect)
                .unwrap()
                .tris
                .is_empty()
        );
        let cut = boolean(&block, &tube, Op::Subtract).unwrap();
        assert!((cut.volume() - 80.).abs() < 1e-6);
        let half = cuboid([0., -2., 0.], [3., 2., 10.]);
        let common = boolean(&half, &tube, Op::Intersect).unwrap();
        assert!((common.volume() - tube.volume() / 2.).abs() < 1e-6);
    }
    #[test]
    fn circular_trims_keep_curved_faces() {
        let bar = |x, z, r, h| {
            super::super::cylinder(Point3::new(x, 0., z), V3::unit_z(), V3::unit_x(), r, h).unwrap()
        };
        let a = bar(0., 0., 10., 10.);
        let tangent = bar(20., 0., 10., 10.);
        assert!(combine(&a, &tangent, Op::Union).is_err());
        assert!(combine(&a, &tangent, Op::Intersect).is_err());
        assert!(
            (solid_mesh(&combine(&a, &tangent, Op::Subtract).unwrap()).volume()
                - solid_mesh(&a).volume())
            .abs()
                < 1e-6
        );
        let b = bar(10., 0., 10., 10.);
        let pi = std::f64::consts::PI;
        let lens = 1000. * (2. * pi / 3. - 3f64.sqrt() / 2.);
        for (op, expected) in [
            (Op::Union, 2000. * pi - lens),
            (Op::Subtract, 1000. * pi - lens),
            (Op::Intersect, lens),
        ] {
            let result = round_pair(&a, &b, op).unwrap().unwrap();
            let v = solid_mesh(&result).volume();
            assert!(
                (v - expected).abs() < expected * 0.002,
                "{v} versus {expected}"
            );
            assert_eq!(result.boundaries()[0].len(), 4);
        }
        let bore = bar(2., -1., 4., 12.);
        let ring = combine(&a, &bore, Op::Subtract).unwrap();
        assert!((solid_mesh(&ring).volume() - 840. * pi).abs() < 3.);
        let top = bar(0., 10., 10., 6.);
        let joined = combine(&a, &top, Op::Union).unwrap();
        assert!((solid_mesh(&joined).volume() - 1600. * pi).abs() < 5.);
    }

    #[test]
    fn rotated_partial_contact_and_thin_gap() {
        let a = cuboid([0.; 3], [10.; 3]);
        let mut b = cuboid([-2., -2., 10.], [2., 2., 13.]);
        for p in &mut b.points {
            let [x, y, z] = *p;
            *p = [5. + 0.8 * x - 0.6 * y, 5. + 0.6 * x + 0.8 * y, z];
        }
        let joined = solid(&boolean(&a, &b, Op::Union).unwrap()).unwrap();
        assert!((solid_mesh(&joined).volume() - 1048.).abs() < 1e-6);
        for p in &mut b.points {
            p[2] += 0.0001;
        }
        assert!(solid(&boolean(&a, &b, Op::Union).unwrap()).is_err());
    }

    #[test]
    fn flush_bore_facets() {
        let body = solid(&cuboid([0.; 3], [10.; 3])).unwrap();
        let tool =
            super::super::cylinder(Point3::new(5., 5., 0.), V3::unit_z(), V3::unit_x(), 3., 10.)
                .unwrap();
        for tol in [0.01, 0.05, 0.001, 0.1] {
            let cut = faceted(&body, &tool, Op::Subtract, tol).unwrap();
            assert!(
                (solid_mesh(&cut).volume() - (1000. - 90. * std::f64::consts::PI)).abs()
                    < 300. * tol
            );
        }
    }
    #[test]
    fn coplanar_grid_matches_independent_box_formula() {
        let a = cuboid([0.; 3], [10.; 3]);
        for dx in [-10., -7., 0., 2., 9.999, 10.] {
            for dy in [0., -2., 4.] {
                for dz in [0., 3., -1.] {
                    let b = cuboid([dx, dy, dz], [dx + 10., dy + 10., dz + 10.]);
                    let common = (10. - dx.abs()) * (10. - dy.abs()) * (10. - dz.abs());
                    for (op, expected) in [
                        (Op::Union, 2000. - common),
                        (Op::Subtract, 1000. - common),
                        (Op::Intersect, common),
                    ] {
                        let result = boolean(&a, &b, op).unwrap();
                        assert!(
                            (result.volume() - expected).abs() < 1e-7,
                            "offset {dx},{dy},{dz}"
                        );
                        if expected > 0. {
                            let body = solid(&result).unwrap_or_else(|e| {
                                panic!("{dx} {dy} {dz} expected {expected}: {e}")
                            });
                            assert!((solid_mesh(&body).volume() - expected).abs() < 1e-6);
                        }
                    }
                }
            }
        }
    }
}
