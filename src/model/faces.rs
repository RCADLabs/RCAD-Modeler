//! Mesh face detection for assembly mates: cluster triangles into planar faces
//! and report their outward normal and a point on the plane.
use super::{TriMesh, cross, dot, sub};

#[derive(Debug, Clone, PartialEq)]
pub struct PlaneFace {
    pub normal: [f64; 3],
    pub point: [f64; 3],
    pub area: f64,
}

fn rounded(v: [f64; 3], scale: f64) -> [i64; 3] {
    v.map(|x| (x * scale).round() as i64)
}

/// Planar faces from a triangle mesh. Normals are quantised to 0.5°, planes to
/// 0.05 mm, so facet noise from fillets and bends does not split a face.
pub fn plane_faces(tri: &TriMesh) -> Vec<PlaneFace> {
    type Plane = ([i64; 3], i64);
    let mut planes: std::collections::BTreeMap<Plane, (f64, [f64; 3], [f64; 3], f64)> =
        Default::default();
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| tri.points[i]);
        let n = cross(sub(b, a), sub(c, a));
        let len = dot(n, n).sqrt();
        if len < 1e-12 {
            continue;
        }
        let u = n.map(|x| x / len);
        let key = rounded(u, 2000.);
        let d = dot(u, a);
        let plane = (key, (d / 0.05).round() as i64);
        let area = len / 2.;
        let centroid = [
            (a[0] + b[0] + c[0]) / 3.,
            (a[1] + b[1] + c[1]) / 3.,
            (a[2] + b[2] + c[2]) / 3.,
        ];
        let entry = planes.entry(plane).or_insert((0., u, [0.; 3], 0.));
        entry.0 += area;
        entry.3 += area;
        for k in 0..3 {
            entry.2[k] += centroid[k] * area;
        }
    }
    let mut out: Vec<PlaneFace> = planes
        .into_values()
        .filter(|(area, _, _, _)| *area > 1e-6)
        .map(|(area, normal, acc, weight)| {
            let point = std::array::from_fn(|k| acc[k] / weight);
            PlaneFace {
                normal,
                point,
                area,
            }
        })
        .collect();
    out.sort_by(|a, b| b.area.total_cmp(&a.area));
    out
}
