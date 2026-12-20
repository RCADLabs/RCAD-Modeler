//! Sketch curves: arcs stored as a bulge per segment (tan of a quarter of the
//! included angle, positive counter-clockwise) and closed Catmull-Rom splines.
pub type P2 = [f64; 2];

/// A point on the arc from `a` to `b`, half way round.
pub fn arc_mid(a: P2, b: P2, bulge: f64) -> P2 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    [
        (a[0] + b[0]) / 2. + dy * bulge / 2.,
        (a[1] + b[1]) / 2. - dx * bulge / 2.,
    ]
}

/// `a` and the points along the arc, without `b`.
pub fn arc_samples(a: P2, b: P2, bulge: f64, out: &mut Vec<P2>) {
    out.push(a);
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let chord = dx.hypot(dy);
    if bulge.abs() < 1e-9 || chord < 1e-12 {
        return;
    }
    let theta = 4. * bulge.atan();
    let h = chord / 2. / (theta / 2.).tan();
    let centre = [
        (a[0] + b[0]) / 2. - dy / chord * h,
        (a[1] + b[1]) / 2. + dx / chord * h,
    ];
    let spoke = [a[0] - centre[0], a[1] - centre[1]];
    let steps = ((theta.abs() / 7.5f64.to_radians()).ceil() as usize).max(2);
    for j in 1..steps {
        let (s, c) = (theta * j as f64 / steps as f64).sin_cos();
        out.push([
            centre[0] + spoke[0] * c - spoke[1] * s,
            centre[1] + spoke[0] * s + spoke[1] * c,
        ]);
    }
}

/// Bulge of the arc that leaves the end of an open chain tangent to its last
/// segment and reaches `p`. A chain of one point starts with a semicircle.
pub fn next_bulge(pts: &[P2], bulges: &[f64], p: P2) -> f64 {
    let n = pts.len();
    if n < 2 {
        return 1.;
    }
    let (a, b) = (pts[n - 2], pts[n - 1]);
    let turn = 2. * bulges.get(n - 2).copied().unwrap_or(0.).atan();
    let chord = (b[1] - a[1]).atan2(b[0] - a[0]);
    let tangent = chord + turn;
    let to = (p[1] - b[1]).atan2(p[0] - b[0]);
    let alpha = (to - tangent).sin().atan2((to - tangent).cos());
    (alpha / 2.).tan().clamp(-20., 20.)
}

pub fn chain_outline(pts: &[P2], bulges: &[f64]) -> Vec<P2> {
    let mut out = vec![];
    for i in 0..pts.len().saturating_sub(1) {
        arc_samples(
            pts[i],
            pts[i + 1],
            bulges.get(i).copied().unwrap_or(0.),
            &mut out,
        );
    }
    out.extend(pts.last());
    out
}

pub fn arcs_outline(v: &[[f64; 3]]) -> Vec<P2> {
    let mut out = vec![];
    for i in 0..v.len() {
        let (a, b) = (v[i], v[(i + 1) % v.len()]);
        arc_samples([a[0], a[1]], [b[0], b[1]], a[2], &mut out);
    }
    out
}

fn signed_area(p: &[P2]) -> f64 {
    (0..p.len())
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum()
}

/// The same loop running counter-clockwise.
pub fn arcs_ccw(v: &[[f64; 3]]) -> Vec<[f64; 3]> {
    if signed_area(&arcs_outline(v)) >= 0. {
        return v.to_vec();
    }
    let n = v.len();
    (0..n)
        .map(|k| {
            let (here, before) = (v[n - 1 - k], v[(2 * n - 2 - k) % n]);
            [here[0], here[1], -before[2]]
        })
        .collect()
}

pub fn spline_ccw(p: &[P2]) -> Vec<P2> {
    let mut p = p.to_vec();
    if signed_area(&spline_outline(&p)) < 0. {
        p.reverse();
    }
    p
}

/// Bézier control points of the closed spline's segment from point `i` to the next.
pub fn spline_ctrl(p: &[P2], i: usize) -> (P2, P2) {
    let n = p.len();
    let (p0, p1, p2, p3) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n], p[(i + 2) % n]);
    (
        [p1[0] + (p2[0] - p0[0]) / 6., p1[1] + (p2[1] - p0[1]) / 6.],
        [p2[0] - (p3[0] - p1[0]) / 6., p2[1] - (p3[1] - p1[1]) / 6.],
    )
}

/// An open smooth curve through the points, with the end tangents taken along the end chords.
pub fn open_spline_outline(p: &[P2]) -> Vec<P2> {
    let n = p.len();
    if n < 3 {
        return p.to_vec();
    }
    let mut out = vec![];
    for i in 0..n - 1 {
        let (p0, p1, p2, p3) = (
            p[i.saturating_sub(1)],
            p[i],
            p[i + 1],
            p[(i + 2).min(n - 1)],
        );
        let c1: P2 = std::array::from_fn(|k| p1[k] + (p2[k] - p0[k]) / 6.);
        let c2: P2 = std::array::from_fn(|k| p2[k] - (p3[k] - p1[k]) / 6.);
        for j in 0..16 {
            let t = j as f64 / 16.;
            let w = [
                (1. - t).powi(3),
                3. * t * (1. - t).powi(2),
                3. * t * t * (1. - t),
                t.powi(3),
            ];
            out.push(std::array::from_fn(|k| {
                w[0] * p1[k] + w[1] * c1[k] + w[2] * c2[k] + w[3] * p2[k]
            }));
        }
    }
    out.push(p[n - 1]);
    out
}

pub fn spline_outline(p: &[P2]) -> Vec<P2> {
    let n = p.len();
    let mut out = vec![];
    if n < 3 {
        return p.to_vec();
    }
    for i in 0..n {
        let (a, b) = (p[i], p[(i + 1) % n]);
        let (c1, c2) = spline_ctrl(p, i);
        for j in 0..16 {
            let t = j as f64 / 16.;
            let w = [
                (1. - t).powi(3),
                3. * t * (1. - t).powi(2),
                3. * t * t * (1. - t),
                t.powi(3),
            ];
            out.push(std::array::from_fn(|k| {
                w[0] * a[k] + w[1] * c1[k] + w[2] * c2[k] + w[3] * b[k]
            }));
        }
    }
    out
}

/// A straight slot as two lines and two semicircles.
pub fn slot_arcs(x1: f64, y1: f64, x2: f64, y2: f64, r: f64) -> Option<Vec<[f64; 3]>> {
    let (dx, dy) = (x2 - x1, y2 - y1);
    let (l, r) = (dx.hypot(dy), r.abs());
    if l < 1e-9 || r < 1e-9 {
        return None;
    }
    let n = [-dy / l * r, dx / l * r];
    Some(vec![
        [x2 - n[0], y2 - n[1], 1.],
        [x2 + n[0], y2 + n[1], 0.],
        [x1 + n[0], y1 + n[1], 1.],
        [x1 - n[0], y1 - n[1], 0.],
    ])
}

/// A parallel copy of a closed outline, by miter offset. Positive `d` grows a
/// counter-clockwise outline; negative shrinks it. `None` when it collapses or
/// a corner would cross itself.
pub fn offset_polygon(outline: &[P2], d: f64) -> Option<Vec<P2>> {
    let n = outline.len();
    if n < 3 || d.abs() < 1e-9 {
        return None;
    }
    let dir = |i: usize| {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        [b[0] - a[0], b[1] - a[1]]
    };
    let mut out = vec![];
    for i in 0..n {
        let p = i; // corner i joins edge (i-1) into it and edge i out of it
        let _ = p;
        let prev = (i + n - 1) % n;
        let (e1, e2) = (dir(prev), dir(i));
        let (l1, l2) = (e1[0].hypot(e1[1]), e2[0].hypot(e2[1]));
        if l1 < 1e-9 || l2 < 1e-9 {
            return None;
        }
        // Right-hand normal of each edge: the interior of a CCW loop lies left.
        let n1 = [e1[1] / l1, -e1[0] / l1];
        let n2 = [e2[1] / l2, -e2[0] / l2];
        let q = [outline[i][0] + n1[0] * d, outline[i][1] + n1[1] * d];
        let q2 = [outline[i][0] + n2[0] * d, outline[i][1] + n2[1] * d];
        let det = e1[0] * e2[1] - e1[1] * e2[0];
        if det.abs() < 1e-12 {
            return None;
        }
        let t = ((q2[0] - q[0]) * e2[1] - (q2[1] - q[1]) * e2[0]) / det;
        out.push([q[0] + t * e1[0], q[1] + t * e1[1]]);
    }
    // A valid offset keeps every edge heading the same way as the original;
    // a corner that has been pushed past the middle reverses it.
    for i in 0..n {
        let (d0, d1) = (
            dir(i),
            [
                out[(i + 1) % n][0] - out[i][0],
                out[(i + 1) % n][1] - out[i][1],
            ],
        );
        if d0[0] * d1[0] + d0[1] * d1[1] < 0. {
            return None;
        }
    }
    Some(out)
}
/// Bulge of the arc that starts at a, ends at b and passes through c,
/// positive when it turns counter-clockwise. None when the points are collinear.
pub fn bulge_three(a: P2, b: P2, c: P2) -> Option<f64> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-12 {
        return None;
    }
    let q = |p: P2| p[0] * p[0] + p[1] * p[1];
    let ux = (q(a) * (b[1] - c[1]) + q(b) * (c[1] - a[1]) + q(c) * (a[1] - b[1])) / d;
    let uy = (q(a) * (c[0] - b[0]) + q(b) * (a[0] - c[0]) + q(c) * (b[0] - a[0])) / d;
    let ang = |p: P2| (p[1] - uy).atan2(p[0] - ux);
    let (aa, ab, ac) = (ang(a), ang(b), ang(c));
    let mut delta = (ab - aa).rem_euclid(std::f64::consts::TAU);
    let rel_c = (ac - aa).rem_euclid(std::f64::consts::TAU);
    if rel_c > delta {
        delta -= std::f64::consts::TAU;
    }
    Some((delta / 4.0).tan())
}

/// A centre-point arc as a closed circular segment: the arc from `a0` to `a1` degrees
/// (counter-clockwise) closed by a straight chord. Returns the two corner points with the
/// bulge of the arc segment, matching `Shape::Arcs`.
pub fn arc_segment(cx: f64, cy: f64, r: f64, a0: f64, a1: f64) -> Vec<[f64; 3]> {
    let (a0, a1) = (a0.to_radians(), a1.to_radians());
    let p = |t: f64| [cx + r * t.cos(), cy + r * t.sin()];
    let sweep = (a1 - a0).rem_euclid(std::f64::consts::TAU);
    let bulge = (sweep / 4.).tan();
    let (s, e) = (p(a0), p(a1));
    vec![[s[0], s[1], bulge], [e[0], e[1], 0.]]
}
#[cfg(test)]
mod tests {
    use super::*;
    fn signed_area_abs(p: &[P2]) -> f64 {
        (0..p.len())
            .map(|i| {
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                a[0] * b[1] - b[0] * a[1]
            })
            .sum::<f64>()
            / 2.
    }
    use crate::model::{self, Feature, Kind, Plane, Shape};
    use std::f64::consts::PI;
    fn volume(features: &[Feature]) -> f64 {
        let loaded = model::from_text(&model::to_text(features)).unwrap();
        assert_eq!(loaded, features);
        let (body, errors) = model::rebuild(&loaded, &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let part = body.unwrap();
        assert!(model::step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        model::mesh(&part).volume()
    }
    fn extrude(shape: Shape, depth: f64, cut: bool, n: usize) -> Feature {
        let mut f = Feature::new(Kind::Extrude, cut, n);
        f.plane = Plane::Top;
        f.amount = depth;
        f.shapes = vec![shape];
        f
    }
    #[test]
    fn arc_profiles_make_true_round_solids() {
        // Two semicircles are a circle; clockwise input is turned round.
        let disc = Shape::Arcs(vec![[5., 0., -1.], [-5., 0., -1.]]);
        assert!((model::area_of(&disc) - 25. * PI).abs() < 0.3);
        let v = volume(&[extrude(disc, 10., false, 1)]);
        assert!((v / (250. * PI) - 1.).abs() < 5e-3, "{v}");
        // 20 x 10 with R2 corners.
        let (w, h, r, b) = (20., 10., 2., (PI / 8.).tan());
        let pill = Shape::Arcs(vec![
            [r, 0., 0.],
            [w - r, 0., b],
            [w, r, 0.],
            [w, h - r, b],
            [w - r, h, 0.],
            [r, h, b],
            [0., h - r, 0.],
            [0., r, b],
        ]);
        let exact = (w * h - (4. - PI) * r * r) * 5.;
        let v = volume(&[extrude(pill, 5., false, 1)]);
        assert!((v / exact - 1.).abs() < 2e-3, "{v} {exact}");
        let slot = Shape::Slot {
            x1: 0.,
            y1: 0.,
            x2: 30.,
            y2: 0.,
            r: 4.,
        };
        let v = volume(&[extrude(slot, 3., false, 1)]);
        assert!((v / ((240. + 16. * PI) * 3.) - 1.).abs() < 3e-3, "{v}");
    }
    #[test]
    fn arcs_cut_through_a_block_and_splines_close() {
        let block = extrude(
            Shape::Rect {
                x: -20.,
                y: -20.,
                w: 40.,
                h: 40.,
            },
            10.,
            false,
            1,
        );
        let mut bore = extrude(Shape::Arcs(vec![[-5., 0., 1.], [5., 0., 1.]]), 10., true, 2);
        bore.offset = 10.;
        bore.reverse = true;
        let v = volume(&[block.clone(), bore]);
        assert!((v - (16000. - 250. * PI)).abs() < 12., "{v}");
        let blob = Shape::Spline(vec![[10., 0.], [0., 6.], [-10., 0.], [0., -6.]]);
        let area = model::area_of(&blob);
        assert!(area > 120. && area < 240., "{area}");
        let v = volume(&[extrude(blob.clone(), 4., false, 1)]);
        assert!((v / (area * 4.) - 1.).abs() < 5e-3, "{v} {area}");
        let mut pocket = extrude(blob, 4., true, 2);
        pocket.offset = 10.;
        pocket.reverse = true;
        let v = volume(&[block, pocket]);
        assert!((v - (16000. - area * 4.)).abs() < 12., "{v}");
        assert!(!Shape::Arcs(vec![[0., 0., 0.], [5., 0., 0.]]).valid());
        assert!(!Shape::Arcs(vec![[0., 0., 99.], [5., 0., 1.]]).valid());
    }
    #[test]
    fn offset_grows_and_shrinks_and_collapses() {
        let square = vec![[0., 0.], [10., 0.], [10., 10.], [0., 10.]];
        let grown = offset_polygon(&square, 2.).unwrap();
        assert!((signed_area_abs(&grown) - 196.).abs() < 1e-9);
        let shrunk = offset_polygon(&square, -2.).unwrap();
        assert!((signed_area_abs(&shrunk) - 36.).abs() < 1e-9);
        assert!(offset_polygon(&square, -6.).is_none());
        assert!(offset_polygon(&square, 0.).is_none());
    }
    #[test]
    fn centre_point_arc_closes_with_a_chord() {
        // A quarter circle from +x to +y about the origin closes with a chord.
        let seg = arc_segment(0., 0., 10., 0., 90.);
        assert_eq!(seg.len(), 2);
        assert!((seg[0][0] - 10.).abs() < 1e-9 && seg[0][1].abs() < 1e-9);
        assert!(seg[1][0].abs() < 1e-9 && (seg[1][1] - 10.).abs() < 1e-9);
        assert!((seg[0][2] - std::f64::consts::FRAC_PI_8.tan()).abs() < 1e-9);
        assert_eq!(seg[1][2], 0.);
        // Full circles and reversed sweeps stay within the bulge bound.
        let full = arc_segment(1., 2., 3., 0., 360.);
        assert!(full[0][2].abs() <= 20.);
    }
    #[test]
    fn bulge_through_three_points() {
        // A semicircle through the point left of the chord is a negative bulge;
        // through the right point it is positive.
        let b = bulge_three([0., 0.], [10., 10.], [0., 10.]).unwrap();
        assert!((b + 1.).abs() < 1e-9, "{b}");
        let b = bulge_three([0., 0.], [10., 10.], [10., 0.]).unwrap();
        assert!((b - 1.).abs() < 1e-9, "{b}");
        assert!(bulge_three([0., 0.], [10., 0.], [5., 0.]).is_none());
    }
    #[test]
    fn tangent_arc_continues_a_line() {
        // Leaving +X at (10,0) for (20,10) is a quarter turn to the left.
        let b = next_bulge(&[[0., 0.], [10., 0.]], &[0.], [20., 10.]);
        assert!((b - (PI / 8.).tan()).abs() < 1e-12);
        let mid = arc_mid([10., 0.], [20., 10.], b);
        assert!(((mid[0] - 10.).hypot(mid[1] - 10.) - 10.).abs() < 1e-9);
        // And the arc's own end tangent (+Y) carries into the next one.
        let c = next_bulge(&[[10., 0.], [20., 10.]], &[b], [10., 20.]);
        assert!((c - (PI / 8.).tan()).abs() < 1e-12);
    }
}
