//! Sheet-metal base flange: an open profile thickened to one side with
//! cylindrical bends, and its developed (flat) pattern by bend allowance.
use super::{Feature, Kind};
type P2 = [f64; 2];

#[derive(Debug, Clone, PartialEq)]
pub struct Bend {
    /// Degrees. Positive turns left along the profile.
    pub angle: f64,
    /// Bend centre line, measured along the developed length.
    pub position: f64,
    pub allowance: f64,
}
#[derive(Debug, Clone, PartialEq)]
pub struct Flat {
    pub length: f64,
    pub width: f64,
    pub thickness: f64,
    pub radius: f64,
    pub k: f64,
    pub bends: Vec<Bend>,
    /// Closed cross-section in sketch coordinates: bent, or the blank when flattened.
    pub outline: Vec<P2>,
}

fn add(a: P2, b: P2, s: f64) -> P2 {
    [a[0] + b[0] * s, a[1] + b[1] * s]
}
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn left(d: P2) -> P2 {
    [-d[1], d[0]]
}
fn crossing(a: P2, b: P2, c: P2, d: P2) -> bool {
    let side = |p: P2, q: P2, r: P2| cross(add(q, p, -1.), add(r, p, -1.));
    side(a, b, c) * side(a, b, d) < -1e-12 && side(c, d, a) * side(c, d, b) < -1e-12
}

impl Feature {
    /// Add one edge flange leg to this base flange's profile. A positive angle
    /// bends to the left of the profile at either end, so two flanges make a hat.
    fn extend_edge(&mut self, f: &Feature) -> Result<(), String> {
        let (height, angle, at_start) = (f.amount, f.p[1], f.p[2] != 0.);
        if !(height.is_finite() && height > 0.)
            || !(angle.is_finite() && (1.0..=175.).contains(&angle.abs()))
        {
            return Err(
                "Edge flange needs a positive height and an angle from 1 to 175 degrees.".into(),
            );
        }
        let n = self.locations.len();
        if !(2..64).contains(&n) {
            return Err("The flange profile cannot take another leg (2–64 points).".into());
        }
        let (tip, prev) = if at_start {
            (self.locations[0], self.locations[1])
        } else {
            (self.locations[n - 1], self.locations[n - 2])
        };
        let d = [tip[0] - prev[0], tip[1] - prev[1]];
        let l = d[0].hypot(d[1]);
        if l < 1e-6 {
            return Err("The base flange profile ends in a repeated point.".into());
        }
        let (sin, cos) = (if at_start { -angle } else { angle })
            .to_radians()
            .sin_cos();
        let dir = [(d[0] * cos - d[1] * sin) / l, (d[0] * sin + d[1] * cos) / l];
        let leg = [tip[0] + dir[0] * height, tip[1] + dir[1] * height, 0.];
        if at_start {
            self.locations.insert(0, leg)
        } else {
            self.locations.push(leg)
        }
        Ok(())
    }
    pub fn flat(&self) -> Result<Flat, String> {
        if self.kind != Kind::SheetMetal {
            return Err("Expected a sheet-metal feature.".into());
        }
        let [t, r, k, flattened, flip, _] = self.p;
        let pts: Vec<P2> = self.locations.iter().map(|p| [p[0], p[1]]).collect();
        if !(2..=64).contains(&pts.len()) {
            return Err("A base flange profile needs 2–64 points.".into());
        }
        let fine = |x: f64| x.is_finite() && x.abs() <= 1e6;
        if !pts.iter().flatten().all(|x| fine(*x))
            || !(fine(self.amount) && self.amount > 0.)
            || !(fine(t) && t > 0.)
            || !(fine(r) && r >= 0.05)
            || !(k > 0. && k <= 1.)
        {
            return Err(
                "Sheet metal needs positive width and thickness, inside radius of at least 0.05 mm and K-factor in (0, 1]."
                    .into(),
            );
        }
        let s = if flip != 0. { -1. } else { 1. };
        let n = pts.len() - 1;
        let mut dirs = vec![];
        let mut lens = vec![];
        for w in pts.windows(2) {
            let d = add(w[1], w[0], -1.);
            let l = d[0].hypot(d[1]);
            if l < 1e-6 {
                return Err("Remove repeated profile points.".into());
            }
            dirs.push([d[0] / l, d[1] / l]);
            lens.push(l);
        }
        // Per interior vertex: signed angle, radius on the reference face, setback.
        let mut turn = vec![(0., 0., 0.); n + 1];
        for i in 1..n {
            let (a, b) = (dirs[i - 1], dirs[i]);
            let theta = cross(a, b).atan2(a[0] * b[0] + a[1] * b[1]);
            if theta.abs() < 1e-6 {
                return Err(format!("Remove collinear profile point {}.", i + 1));
            }
            if theta.abs() > 175f64.to_radians() {
                return Err("Bends are limited to 175 degrees. Use a hem with two bends.".into());
            }
            let rr = if theta.signum() == s { r + t } else { r };
            turn[i] = (theta, rr, rr * (theta.abs() / 2.).tan());
        }
        let push = |list: &mut Vec<P2>, p: P2| {
            if list
                .last()
                .is_none_or(|q| (q[0] - p[0]).hypot(q[1] - p[1]) > 1e-9)
            {
                list.push(p)
            }
        };
        let (mut face, mut back) = (vec![pts[0]], vec![add(pts[0], left(dirs[0]), s * t)]);
        let (mut length, mut bends) = (0., vec![]);
        for i in 0..n {
            let straight = lens[i] - turn[i].2 - turn[i + 1].2;
            if straight < -1e-9 {
                return Err(format!(
                    "Profile leg {} is too short for its bend radius.",
                    i + 1
                ));
            }
            length += straight;
            if i + 1 == n {
                break;
            }
            let (theta, rr, setback) = turn[i + 1];
            let allowance = theta.abs() * (r + k * t);
            bends.push(Bend {
                angle: theta.to_degrees(),
                position: length + allowance / 2.,
                allowance,
            });
            length += allowance;
            let start = add(pts[i + 1], dirs[i], -setback);
            let centre = add(start, left(dirs[i]), theta.signum() * rr);
            let spoke = add(start, centre, -1.);
            let steps = ((theta.abs() / 7.5f64.to_radians()).ceil() as usize).max(2);
            for j in 0..=steps {
                let (sin, cos) = (theta * j as f64 / steps as f64).sin_cos();
                let v = [
                    spoke[0] * cos - spoke[1] * sin,
                    spoke[0] * sin + spoke[1] * cos,
                ];
                push(&mut face, add(centre, v, 1.));
                push(&mut back, add(centre, v, (2. * r + t - rr) / rr));
            }
        }
        push(&mut face, pts[n]);
        push(&mut back, add(pts[n], left(dirs[n - 1]), s * t));
        let mut outline = if flattened != 0. {
            let end = add(pts[0], dirs[0], length);
            let up = left(dirs[0]);
            vec![pts[0], end, add(end, up, s * t), add(pts[0], up, s * t)]
        } else {
            face.extend(back.into_iter().rev());
            face
        };
        let m = outline.len();
        // ponytail: O(n²) self-intersection scan; fine for 64 points × 24 arc steps.
        for i in 0..m {
            for j in i + 2..m {
                if (i, j) != (0, m - 1)
                    && crossing(
                        outline[i],
                        outline[(i + 1) % m],
                        outline[j],
                        outline[(j + 1) % m],
                    )
                {
                    return Err("The bent profile runs into itself.".into());
                }
            }
        }
        if (0..m)
            .map(|i| cross(outline[i], outline[(i + 1) % m]))
            .sum::<f64>()
            < 0.
        {
            outline.reverse();
        }
        Ok(Flat {
            length,
            width: self.amount,
            thickness: t,
            radius: r,
            k,
            bends,
            outline,
        })
    }
}

/// `base` with the edge flanges that name it applied in history order, up to and
/// including `last`, or all unsuppressed ones when `last` is None.
pub(super) fn chain(
    base: &Feature,
    all: &[Feature],
    last: Option<&str>,
) -> Result<Feature, String> {
    if base.kind != Kind::SheetMetal {
        return Err("An edge flange needs a sheet-metal base flange.".into());
    }
    let mut g = base.clone();
    for f in all.iter().skip_while(|f| f.name != base.name).skip(1) {
        let is_last = last == Some(f.name.as_str());
        if f.kind == Kind::EdgeFlange && f.source == base.name && (is_last || !f.suppressed) {
            g.extend_edge(f)?;
        }
        if is_last {
            break;
        }
    }
    Ok(g)
}

/// Flat pattern of the sheet-metal feature at `i`: a base flange with all of its
/// edge flanges, or an edge flange with the legs added up to it.
pub fn developed(all: &[Feature], i: usize) -> Result<Flat, String> {
    let f = all.get(i).ok_or("No such feature.")?;
    match f.kind {
        Kind::SheetMetal => chain(f, all, None)?.flat(),
        Kind::EdgeFlange => {
            let base = all[..i]
                .iter()
                .find(|g| g.name == f.source && g.kind == Kind::SheetMetal)
                .ok_or("Choose an earlier sheet-metal base flange.")?;
            chain(base, all, Some(&f.name))?.flat()
        }
        _ => Err("Expected a sheet-metal feature.".into()),
    }
}

/// Blank outline with bend centre lines. X runs along the developed length.
pub fn flat_dxf(flat: &Flat, name: &str) -> String {
    let mut out = String::from("0\nSECTION\n2\nENTITIES\n");
    let mut line = |layer: &str, color: u8, a: P2, b: P2| {
        out += &format!(
            "0\nLINE\n8\n{layer}\n62\n{color}\n10\n{:.4}\n20\n{:.4}\n30\n0\n11\n{:.4}\n21\n{:.4}\n31\n0\n",
            a[0], a[1], b[0], b[1]
        );
    };
    let (l, w) = (flat.length, flat.width);
    let corners = [[0., 0.], [l, 0.], [l, w], [0., w]];
    for i in 0..4 {
        line("OUTLINE", 7, corners[i], corners[(i + 1) % 4]);
    }
    for b in &flat.bends {
        let layer = if b.angle > 0. { "BEND_UP" } else { "BEND_DOWN" };
        line(
            layer,
            if b.angle > 0. { 1 } else { 5 },
            [b.position, 0.],
            [b.position, w],
        );
    }
    let h = (w.min(l) * 0.04).max(1.);
    let mut text = |at: P2, s: String| {
        out += &format!(
            "0\nTEXT\n8\nNOTES\n62\n4\n10\n{:.4}\n20\n{:.4}\n30\n0\n40\n{h:.4}\n1\n{s}\n",
            at[0], at[1]
        );
    };
    for b in &flat.bends {
        text(
            [b.position + h * 0.4, w + h * 0.6],
            format!(
                "{} {:.2} R{:.2}",
                if b.angle > 0. { "UP" } else { "DOWN" },
                b.angle.abs(),
                flat.radius
            ),
        );
    }
    text(
        [0., -2.2 * h],
        format!(
            "FLAT PATTERN: {name}  {:.3} x {:.3}  T={:.3}  K={:.3}  BENDS={}",
            l,
            w,
            flat.thickness,
            flat.k,
            flat.bends.len()
        ),
    );
    out + "0\nENDSEC\n0\nEOF\n"
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{self, Plane};
    use std::f64::consts::FRAC_PI_2;
    fn flange(points: &[[f64; 2]]) -> Feature {
        let mut f = Feature::new(Kind::SheetMetal, false, 1);
        f.plane = Plane::Front;
        f.amount = 20.;
        f.p = [2., 3., 0.44, 0., 0., 0.];
        f.locations = points.iter().map(|p| [p[0], p[1], 0.]).collect();
        f
    }
    fn volume(f: &Feature) -> f64 {
        let history = vec![f.clone()];
        let loaded = model::from_text(&model::to_text(&history)).unwrap();
        assert_eq!(loaded, history);
        let (body, errors) = model::rebuild(&loaded, &mut vec![]);
        assert!(errors[0].is_none(), "{errors:?}");
        let part = body.unwrap();
        assert!(model::step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        model::mesh(&part).volume()
    }
    #[test]
    fn bent_volume_matches_mid_surface_and_flat_blank_uses_k_factor() {
        let mut f = flange(&[[0., 0.], [30., 0.], [30., 20.], [60., 20.]]);
        let flat = f.flat().unwrap();
        // Left bend has the reference face outside (R5), right bend inside (R3).
        let allowance = FRAC_PI_2 * (3. + 0.44 * 2.);
        assert!((flat.length - (25. + 12. + 27. + 2. * allowance)).abs() < 1e-9);
        assert_eq!(flat.bends.len(), 2);
        assert!(
            (flat.bends[0].angle - 90.).abs() < 1e-9 && (flat.bends[1].angle + 90.).abs() < 1e-9
        );
        assert!((flat.bends[0].position - (25. + allowance / 2.)).abs() < 1e-9);
        let exact = 20. * 2. * (64. + 2. * FRAC_PI_2 * 4.);
        let bent = volume(&f);
        assert!((bent / exact - 1.).abs() < 5e-4, "{bent} {exact}");
        f.p[4] = 1.;
        let flipped = f.flat().unwrap();
        assert!((flipped.length - (27. + 12. + 25. + 2. * allowance)).abs() < 1e-9);
        f.p[3] = 1.;
        f.mid = true;
        assert!((volume(&f) - flipped.length * 20. * 2.).abs() < 1e-6);
        let sheet = flat_dxf(&flat, "z");
        assert_eq!(sheet.matches("\nBEND_UP\n").count(), 1);
        assert_eq!(sheet.matches("\nBEND_DOWN\n").count(), 1);
        assert_eq!(sheet.matches("\nOUTLINE\n").count(), 4);
    }
    #[test]
    fn edge_flange_extends_profile_and_flat_length() {
        let mut base = Feature::new(Kind::SheetMetal, false, 1);
        base.plane = Plane::Front;
        base.amount = 20.;
        base.p = [2., 2., 0.44, 0., 0., 0.];
        base.locations = vec![[0., 0., 0.], [40., 0., 0.], [40., 20., 0.]];
        base.mid = true;
        let mut hole = Feature::new(Kind::Hole, true, 1);
        hole.plane = Plane::Top;
        hole.offset = 2.;
        hole.amount = 2.;
        hole.p = [20., 0., 6., 0., 11., 4.];
        let mut edge = Feature::new(Kind::EdgeFlange, false, 1);
        edge.source = base.name.clone();
        edge.amount = 15.;
        let mut lip = edge.clone();
        lip.name = "Lip".into();
        lip.amount = 12.;
        lip.p[2] = 1.;
        let history = vec![base, hole, edge, lip];
        let grown = chain(&history[0], &history, None).unwrap();
        assert!(
            (grown.locations[0][0].abs() < 1e-9) && (grown.locations[0][1] - 12.).abs() < 1e-9,
            "{:?}",
            grown.locations[0]
        );
        assert!(
            (grown.locations[4][0] - 25.).abs() < 1e-9
                && (grown.locations[4][1] - 20.).abs() < 1e-9,
            "{:?}",
            grown.locations[4]
        );
        let loaded = model::from_text(&model::to_text(&history)).unwrap();
        assert_eq!(loaded, history);
        let (body, errors) = model::rebuild(&loaded, &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let part = body.unwrap();
        assert!(model::step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        // Straights 8, 32, 12, 11 and three bends with a 3 mm mid-surface radius.
        let straight = (12. - 4.) + (40. - 8.) + (20. - 8.) + (15. - 4.);
        let exact = 20. * 2. * (straight + 3. * FRAC_PI_2 * 3.) - std::f64::consts::PI * 9. * 2.;
        let vol = model::mesh(&part).volume();
        assert!((vol / exact - 1.).abs() < 2e-3, "{vol} {exact}");
        let flat = developed(&history, 0).unwrap();
        assert_eq!(flat.bends.len(), 3);
        assert!((flat.length - (straight + 3. * FRAC_PI_2 * 2.88)).abs() < 1e-9);
        assert_eq!(developed(&history, 2).unwrap().bends.len(), 2);
        let mut bad = history.clone();
        bad[2].amount = 3.;
        assert!(model::rebuild(&bad, &mut vec![]).1[2].is_some());
    }
    #[test]
    fn rejects_short_legs_collinear_points_and_folds() {
        assert!(flange(&[[0., 0.], [4., 0.], [4., 30.]]).flat().is_err());
        assert!(flange(&[[0., 0.], [10., 0.], [20., 0.]]).flat().is_err());
        assert!(
            flange(&[[0., 0.], [40., 0.]])
                .flat()
                .unwrap()
                .bends
                .is_empty()
        );
        // A closed-up U whose legs pass through each other.
        let pinched = flange(&[[0., 0.], [40., 0.], [40., 12.], [20., 12.], [20., -20.]]);
        assert!(pinched.flat().is_err());
        let mut thin = flange(&[[0., 0.], [40., 0.], [40., 30.]]);
        thin.p[2] = 0.;
        assert!(thin.flat().is_err());
    }
}
