//! Cylinder detection for concentric mates: the smallest normal-covariance
//! eigenvector is the axis, verified by a circular normal span and a constant
//! radius around it.
use super::{TriMesh, cross, dot, sub};

/// Axis direction and a point on the axis, in component coordinates.
pub fn cylinder_axis(tri: &TriMesh) -> Option<([f64; 3], [f64; 3])> {
    let mut normals: Vec<([f64; 3], f64)> = vec![];
    let mut m = [[0.; 3]; 3];
    let mut total = 0.;
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| tri.points[i]);
        let n = cross(sub(b, a), sub(c, a));
        let len = dot(n, n).sqrt();
        if len < 1e-12 {
            continue;
        }
        let area = len / 2.;
        let u = n.map(|x| x / len);
        // The curved wall outweighs the end caps, so the least-squares axis of
        // the area-weighted normals is the cylinder's own axis.
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += u[i] * u[j] * area;
            }
        }
        normals.push((u, area));
        total += area;
    }
    if normals.len() < 24 {
        return None;
    }
    let axis = smallest_eigenvector(m);
    // Most of the surface area has its normal perpendicular to the axis.
    let mut radial = 0.;
    for &(n, a) in &normals {
        if n.iter().zip(axis).map(|(x, y)| x * y).sum::<f64>().abs() < 0.2 {
            radial += a;
        }
    }
    if radial * 2. < total {
        return None;
    }
    // The radial normals must span a full circle, not one direction (a plane).
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(n, _) in normals.iter().filter(|(n, _)| dot(*n, axis).abs() < 0.2) {
        let p = sub(n, axis.map(|x| x * dot(n, axis)));
        let a = p[1].atan2(p[0]);
        lo = lo.min(a);
        hi = hi.max(a);
    }
    if hi - lo < 3. {
        return None;
    }
    // A point on the axis: the centroid projected onto it.
    let mut centre = [0.; 3];
    for p in &tri.points {
        centre = std::array::from_fn(|k| centre[k] + p[k]);
    }
    let n = tri.points.len() as f64;
    centre = centre.map(|x| x / n);
    let point = std::array::from_fn(|k| centre[k] - axis[k] * dot(centre, axis));
    // Radius consistency of the wall vertices.
    let mut radii = vec![];
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| tri.points[i]);
        let nn = cross(sub(b, a), sub(c, a));
        let len = dot(nn, nn).sqrt();
        if len < 1e-12 {
            continue;
        }
        let u = nn.map(|x| x / len);
        if u.iter().zip(axis).map(|(x, y)| x * y).sum::<f64>().abs() < 0.2 {
            let r = |p: [f64; 3]| {
                let d = sub(p, point);
                sub(d, axis.map(|x| x * dot(d, axis)))
            };
            radii.push(dot(r(a), r(a)).sqrt());
            radii.push(dot(r(b), r(b)).sqrt());
            radii.push(dot(r(c), r(c)).sqrt());
        }
    }
    if radii.is_empty() {
        return None;
    }
    let mean = radii.iter().sum::<f64>() / radii.len() as f64;
    if mean < 0.5 || radii.iter().any(|r| (r - mean).abs() > mean * 0.15 + 0.1) {
        return None;
    }
    Some((axis, point))
}

/// One cylindrical face group of a part: a hole wall or a round boss.
#[derive(Clone, Debug, PartialEq)]
pub struct Cylinder {
    /// Unit axis, sign-normalised so the first non-zero component is positive.
    pub axis: [f64; 3],
    /// A point on the axis, in component coordinates.
    pub point: [f64; 3],
    pub radius: f64,
}

/// Every cylinder of the part: each hole wall and round boss is found by itself, unlike
/// `cylinder_axis`, which describes a part that is one cylinder. Along each candidate axis the
/// curved faces are grouped by shared vertices and a circle is fitted to each group; a group is a
/// cylinder only if the circle fits closely and goes most of the way round. The list is sorted
/// (axis, radius, position), so an index names the same cylinder each time.
pub fn cylinders(tri: &TriMesh) -> Vec<Cylinder> {
    use std::collections::HashMap;
    let weld = |p: [f64; 3]| p.map(|x| (x * 1e5).round() as i64);
    let mut found: Vec<Cylinder> = vec![];
    let coordinate = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for axis in coordinate.into_iter().chain(angled_axes(tri)) {
        // Two directions square to the axis; for a part axis these are the other two.
        let k = (0..3)
            .max_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
            .unwrap();
        let mut u = [0.; 3];
        u[(k + 1) % 3] = 1.;
        let lean = dot(u, axis);
        let u = std::array::from_fn::<f64, 3, _>(|i| u[i] - axis[i] * lean);
        let u = u.map(|x| x / dot(u, u).sqrt());
        let v = cross(axis, u);
        let mut ids: HashMap<[i64; 3], usize> = HashMap::new();
        let mut verts: Vec<[f64; 3]> = vec![];
        let mut wall: Vec<[usize; 3]> = vec![];
        for t in &tri.tris {
            let [a, b, c] = t.map(|i| tri.points[i]);
            let n = cross(sub(b, a), sub(c, a));
            let len = dot(n, n).sqrt();
            if len < 1e-12 || (dot(n, axis) / len).abs() > 0.02 {
                continue;
            }
            wall.push(t.map(|i| {
                let p = tri.points[i];
                *ids.entry(weld(p)).or_insert_with(|| {
                    verts.push(p);
                    verts.len() - 1
                })
            }));
        }
        // Union-find over triangles that share a welded vertex.
        let mut parent: Vec<usize> = (0..verts.len()).collect();
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        for t in &wall {
            for w in [t[1], t[2]] {
                let (a, b) = (root(&mut parent, t[0]), root(&mut parent, w));
                parent[a] = b;
            }
        }
        let mut groups: HashMap<usize, (Vec<usize>, usize)> = HashMap::new();
        for t in &wall {
            let r = root(&mut parent, t[0]);
            let g = groups.entry(r).or_default();
            g.1 += 1;
            g.0.extend(t);
        }
        for (_, (mut vs, tris)) in groups {
            vs.sort_unstable();
            vs.dedup();
            if tris < 8 || vs.len() < 12 {
                continue;
            }
            // Algebraic circle fit in the plane across the axis.
            let pts: Vec<[f64; 2]> = vs
                .iter()
                .map(|&i| [dot(verts[i], u), dot(verts[i], v)])
                .collect();
            let n = pts.len() as f64;
            let (mx, my) = (
                pts.iter().map(|p| p[0]).sum::<f64>() / n,
                pts.iter().map(|p| p[1]).sum::<f64>() / n,
            );
            let (mut suu, mut suv, mut svv, mut suuu, mut svvv, mut suvv, mut svuu) =
                (0., 0., 0., 0., 0., 0., 0.);
            for p in &pts {
                let (a, b) = (p[0] - mx, p[1] - my);
                suu += a * a;
                suv += a * b;
                svv += b * b;
                suuu += a * a * a;
                svvv += b * b * b;
                suvv += a * b * b;
                svuu += b * a * a;
            }
            let det = suu * svv - suv * suv;
            if det.abs() < 1e-12 {
                continue;
            }
            let (r1, r2) = ((suuu + suvv) / 2., (svvv + svuu) / 2.);
            let (cu, cv) = ((r1 * svv - r2 * suv) / det, (r2 * suu - r1 * suv) / det);
            let radii: Vec<f64> = pts
                .iter()
                .map(|p| (p[0] - mx - cu).hypot(p[1] - my - cv))
                .collect();
            let radius = radii.iter().sum::<f64>() / n;
            if radius < 0.4
                || radii
                    .iter()
                    .any(|r| (r - radius).abs() > radius * 0.01 + 0.02)
            {
                continue;
            }
            // The wall must go all the way round with a vertex every few degrees: a rectangle's four
            // corners also sit on a circle, but with big gaps between them.
            let mut angles: Vec<f64> = pts
                .iter()
                .map(|p| (p[1] - my - cv).atan2(p[0] - mx - cu))
                .collect();
            angles.sort_by(f64::total_cmp);
            let widest = angles
                .windows(2)
                .map(|w| w[1] - w[0])
                .chain([angles[0] + std::f64::consts::TAU - angles[angles.len() - 1]])
                .fold(0., f64::max);
            if widest > 0.9 {
                continue;
            }
            // Every facet faces straight out from (or in toward) the axis.
            let radial = wall.iter().all(|t| {
                if !t.iter().all(|i| vs.binary_search(i).is_ok()) {
                    return true;
                }
                let [a, b, c] = t.map(|i| verts[i]);
                let n = cross(sub(b, a), sub(c, a));
                let (nu, nv) = (dot(n, u), dot(n, v));
                let (cx, cy) = (
                    (dot(a, u) + dot(b, u) + dot(c, u)) / 3. - mx - cu,
                    (dot(a, v) + dot(b, v) + dot(c, v)) / 3. - my - cv,
                );
                let (ln, lc) = (nu.hypot(nv), cx.hypot(cy));
                ln > 0. && lc > 0. && ((nu * cx + nv * cy) / (ln * lc)).abs() > 0.95
            });
            if !radial {
                continue;
            }
            let along = vs.iter().map(|&i| dot(verts[i], axis)).sum::<f64>() / vs.len() as f64;
            let point =
                std::array::from_fn(|i| axis[i] * along + u[i] * (mx + cu) + v[i] * (my + cv));
            found.push(Cylinder {
                axis,
                point,
                radius,
            });
        }
    }
    // The same cylinder can come in pieces (a seam, or a hole split by a cross cut): keep one.
    let key = |c: &Cylinder| {
        (
            c.axis.map(|x| (x * 1e4).round() as i64),
            (c.radius * 1e5).round() as i64,
            c.point.map(|x| (x * 1e4).round() as i64),
        )
    };
    found.sort_by_key(key);
    let mut out: Vec<Cylinder> = vec![];
    for c in found {
        let same = |d: &Cylinder| {
            // The same line, whatever height along it each piece was centred on.
            let off = sub(d.point, c.point);
            let across = cross(off, c.axis);
            dot(d.axis, c.axis) > 0.99999
                && (d.radius - c.radius).abs() < 1e-4
                && dot(across, across) < 1e-8
        };
        if !out.iter().any(same) {
            out.push(c);
        }
    }
    out
}

/// Axes that are not part axes: one for each smooth curved patch whose normals all lie square to
/// a single direction.
fn angled_axes(tri: &TriMesh) -> Vec<[f64; 3]> {
    use std::collections::HashMap;
    let weld = |p: [f64; 3]| p.map(|x| (x * 1e5).round() as i64);
    let normals: Vec<Option<[f64; 3]>> = tri
        .tris
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| tri.points[i]);
            let n = cross(sub(b, a), sub(c, a));
            let len = dot(n, n).sqrt();
            (len >= 1e-12).then(|| n.map(|x| x / len))
        })
        .collect();
    // Join triangles across edges that bend gently, so flat end faces stay separate.
    let mut parent: Vec<usize> = (0..tri.tris.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut edges = HashMap::new();
    for (i, t) in tri.tris.iter().enumerate() {
        let Some(n) = normals[i] else { continue };
        for e in 0..3 {
            let mut key = [weld(tri.points[t[e]]), weld(tri.points[t[(e + 1) % 3]])];
            key.sort_unstable();
            let j = *edges.entry(key).or_insert(i);
            if j != i && normals[j].is_some_and(|m| dot(m, n) > 0.85) {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                parent[a] = b;
            }
        }
    }
    let mut patches: HashMap<usize, Vec<usize>> = HashMap::new();
    for i in 0..tri.tris.len() {
        if normals[i].is_some() {
            patches.entry(root(&mut parent, i)).or_default().push(i);
        }
    }
    let mut patches: Vec<_> = patches.into_values().filter(|p| p.len() >= 8).collect();
    patches.sort_unstable();
    let mut axes: Vec<[f64; 3]> = vec![];
    for patch in patches {
        let first = normals[patch[0]].unwrap();
        // A flat patch has no axis of its own.
        if patch.iter().all(|&i| dot(normals[i].unwrap(), first) > 0.9) {
            continue;
        }
        // Fit, then refit without stray triangles. A cut wall's own triangles lean a few degrees,
        // so this is looser than the per-triangle test below.
        let area: Vec<f64> = patch
            .iter()
            .map(|&i| {
                let [a, b, c] = tri.tris[i].map(|i| tri.points[i]);
                let n = cross(sub(b, a), sub(c, a));
                dot(n, n).sqrt() / 2.
            })
            .collect();
        let total: f64 = area.iter().sum();
        let mut axis = [0.; 3];
        let mut square = 0.;
        for pass in 0..3 {
            let mut m = [[0.; 3]; 3];
            square = 0.;
            for (&i, &w) in patch.iter().zip(&area) {
                let n = normals[i].unwrap();
                if pass > 0 && dot(n, axis).abs() > 0.1 {
                    continue;
                }
                square += w;
                for r in 0..3 {
                    for s in 0..3 {
                        m[r][s] += n[r] * n[s] * w;
                    }
                }
            }
            axis = smallest_eigenvector(m);
        }
        if axis.iter().any(|x| x.abs() > 0.9999)
            || square < total * 0.9
            || axes.iter().any(|&a| dot(a, axis).abs() > 0.99999)
        {
            continue;
        }
        axes.push(axis);
    }
    axes
}

/// Smallest-magnitude eigenvector of a symmetric 3x3 matrix, by two-sided
/// Jacobi rotations.
fn smallest_eigenvector(mut m: [[f64; 3]; 3]) -> [f64; 3] {
    let mut v = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for _ in 0..24 {
        let (mut p, mut q, mut mx) = (0, 1, 0.);
        for i in 0..3 {
            for j in i + 1..3 {
                if m[i][j].abs() > mx {
                    (mx, p, q) = (m[i][j].abs(), i, j);
                }
            }
        }
        if mx < 1e-12 {
            break;
        }
        let theta = 0.5 * (2. * m[p][q] / (m[q][q] - m[p][p])).atan();
        let (s, c) = theta.sin_cos();
        for k in 0..3 {
            let (a, b) = (m[k][p], m[k][q]);
            m[k][p] = c * a - s * b;
            m[k][q] = s * a + c * b;
        }
        for k in 0..3 {
            let (a, b) = (m[p][k], m[q][k]);
            m[p][k] = c * a - s * b;
            m[q][k] = s * a + c * b;
        }
        for k in 0..3 {
            let (a, b) = (v[k][p], v[k][q]);
            v[k][p] = c * a - s * b;
            v[k][q] = s * a + c * b;
        }
    }
    let (k, _) = (0..3)
        .map(|i| (i, m[i][i].abs()))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    let mut axis = [v[0][k], v[1][k], v[2][k]];
    let len = dot(axis, axis).sqrt();
    if len > 1e-9 {
        axis = axis.map(|x| x / len);
    }
    // Sign-normalise for stable comparison, without rounding noise deciding the sign.
    axis = axis.map(|x| if x.abs() < 1e-9 { 0. } else { x });
    if axis[0] < 0.
        || (axis[0] == 0. && axis[1] < 0.)
        || (axis[0] == 0. && axis[1] == 0. && axis[2] < 0.)
    {
        axis = axis.map(|x| -x);
    }
    axis
}

#[cfg(test)]
mod tests {
    use super::*;
    fn round_bar() -> TriMesh {
        let mut tri = TriMesh::default();
        let sides = 32;
        let (r, h) = (6., 100.);
        for i in 0..sides {
            let t0 = std::f64::consts::TAU * i as f64 / sides as f64;
            let t1 = std::f64::consts::TAU * (i + 1) as f64 / sides as f64;
            let p = |t: f64, z: f64| [r * t.cos(), r * t.sin(), z];
            let (a, b, c, d) = (p(t0, 0.), p(t1, 0.), p(t1, h), p(t0, h));
            tri.points.extend([a, b, c, d]);
            let k = (i * 4) as usize;
            tri.tris.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
        }
        // cap discs so the ends are closed (not required for the test, but real).
        let mut cap = |z: f64| {
            let i0 = tri.points.len();
            for i in 0..sides {
                let t = std::f64::consts::TAU * i as f64 / sides as f64;
                tri.points.push([r * t.cos(), r * t.sin(), z]);
            }
            let c = tri.points.len();
            tri.points.push([0., 0., z]);
            for i in 0..sides {
                tri.tris.push([i0 + i, i0 + (i + 1) % sides, c]);
            }
        };
        cap(0.);
        cap(h);
        tri
    }
    #[test]
    fn finds_the_axis_of_a_tilted_bar() {
        let (s, c) = 0.7f64.sin_cos();
        let turn = |p: [f64; 3]| {
            let q = [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]];
            [c * q[0] + s * q[2], q[1], -s * q[0] + c * q[2]]
        };
        let mut tri = round_bar();
        for p in &mut tri.points {
            *p = turn(*p);
        }
        let (axis, _) = cylinder_axis(&tri).expect("cylinder");
        let along = dot(axis, turn([0., 0., 1.]));
        assert!(along.abs() > 0.99999, "{axis:?}");
    }
    #[test]
    fn finds_the_axis_of_a_round_bar() {
        let tri = round_bar();
        let (axis, _) = cylinder_axis(&tri).expect("cylinder");
        assert!(
            axis.iter()
                .zip([0., 0., 1.])
                .all(|(a, b)| (a - b).abs() < 1e-3),
            "{axis:?}"
        );
        // A box has no cylinder.
        let mut boxx = TriMesh::default();
        for x in [0., 40.] {
            for y in [0., 40.] {
                for z in [0., 40.] {
                    boxx.points.push([x, y, z]);
                }
            }
        }
        for q in [
            [0, 1, 3, 2],
            [4, 6, 7, 5],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
            [1, 5, 7, 3],
        ] {
            boxx.tris.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
        }
        assert!(cylinder_axis(&boxx).is_none());
    }
}
