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
        let theta = 0.5 * (2. * m[p][q] / (m[p][p] - m[q][q])).atan();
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
    // Sign-normalise for stable comparison.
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
