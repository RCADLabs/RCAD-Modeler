//! Weldment structural members: a profile run along a 3D polyline, one mitred
//! body per segment, and the cut list those bodies make.
use super::{
    Feature, Kind, Point3, Shell, Solid, V3, Wire, builder, close_sections, outward, polygon,
};
use truck_meshalgo::prelude::*;

pub const PROFILES: [&str; 4] = ["rect_tube", "round_tube", "rect_bar", "round_bar"];
const SIDES: usize = 32;

#[derive(Debug, Clone, PartialEq)]
pub struct CutRow {
    pub profile: String,
    pub qty: usize,
    pub length: f64,
    /// Cross-section area in mm².
    pub area: f64,
}

/// One segment: start and end rings of the outer profile, and of the bore.
pub struct Segment {
    pub length: f64,
    outer: [Vec<Point3>; 2],
    inner: Option<[Vec<Point3>; 2]>,
}

fn area(ring: &[[f64; 2]]) -> f64 {
    (0..ring.len())
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            (a[0] * b[1] - a[1] * b[0]) / 2.
        })
        .sum::<f64>()
        .abs()
}

fn tube(outer: [Vec<Point3>; 2], inner: [Vec<Point3>; 2]) -> Result<Solid, String> {
    let bad = |e: &dyn std::fmt::Display| format!("Could not build the hollow member: {e}");
    let [o0, o1] = outer.map(|r| polygon(&r));
    let [i0, i1] = inner.map(|r| polygon(&r));
    let (mut outside, mut inside) = (Shell::new(), Shell::new());
    outside.extend(builder::try_wire_homotopy(&o0, &o1).map_err(|e| bad(&e))?);
    inside.extend(builder::try_wire_homotopy(&i0, &i1).map_err(|e| bad(&e))?);
    let cap = |o: &Wire, i: &Wire| {
        builder::try_attach_plane(&[o.clone(), i.inverse()]).map_err(|e| bad(&e))
    };
    let (a, b) = (cap(&o0, &i0)?, cap(&o1, &i1)?);
    // Which faces need flipping depends on the winding; a closed shell is unique up to sign.
    for mask in 0..8u8 {
        let mut shell = outside.clone();
        for f in inside.face_iter() {
            shell.push(if mask & 1 != 0 {
                f.inverse()
            } else {
                f.clone()
            });
        }
        shell.push(if mask & 2 != 0 {
            a.inverse()
        } else {
            a.clone()
        });
        shell.push(if mask & 4 != 0 {
            b.inverse()
        } else {
            b.clone()
        });
        if let Ok(solid) = Solid::try_new(vec![shell]) {
            return outward(solid);
        }
    }
    Err("The hollow member does not close into a solid.".into())
}

impl Feature {
    /// Outer outline and bore in profile coordinates, counter-clockwise.
    fn member_profile(&self) -> Result<(Vec<[f64; 2]>, Option<Vec<[f64; 2]>>), String> {
        let [kind, w, h, wall, ..] = self.p;
        let round = kind == 1. || kind == 3.;
        let hollow = kind < 2.;
        let fine = |x: f64| x.is_finite() && x > 0. && x <= 1e5;
        if !(0.0..=3.).contains(&kind) || kind.fract() != 0. {
            return Err("Unknown member profile.".into());
        }
        if !fine(w) || (!round && !fine(h)) {
            return Err("Member size must be positive.".into());
        }
        let least = if round { w } else { w.min(h) };
        if hollow && !(fine(wall) && 2. * wall < least - 1e-6) {
            return Err("Wall must be positive and less than half the profile size.".into());
        }
        let shape = |w: f64, h: f64| -> Vec<[f64; 2]> {
            if round {
                (0..SIDES)
                    .map(|i| {
                        let t = std::f64::consts::TAU * i as f64 / SIDES as f64;
                        [w / 2. * t.cos(), w / 2. * t.sin()]
                    })
                    .collect()
            } else {
                vec![
                    [-w / 2., -h / 2.],
                    [w / 2., -h / 2.],
                    [w / 2., h / 2.],
                    [-w / 2., h / 2.],
                ]
            }
        };
        Ok((
            shape(w, h),
            hollow.then(|| shape(w - 2. * wall, h - 2. * wall)),
        ))
    }
    pub fn member_label(&self) -> String {
        let [kind, w, h, wall, ..] = self.p;
        match kind as usize {
            0 => format!("RHS {w} x {h} x {wall}"),
            1 => format!("CHS {w} x {wall}"),
            2 => format!("FLAT {w} x {h}"),
            _ => format!("BAR dia {w}"),
        }
    }
    /// Section area in mm².
    pub fn member_area(&self) -> Result<f64, String> {
        let (outer, inner) = self.member_profile()?;
        Ok(area(&outer) - inner.map_or(0., |i| area(&i)))
    }
    /// Mitre planes bisect each joint; free ends are cut square.
    pub fn member_plan(&self) -> Result<Vec<Segment>, String> {
        if self.kind != Kind::Member {
            return Err("Expected a structural member.".into());
        }
        let (outer, inner) = self.member_profile()?;
        let closed = self.p[4] != 0.;
        let nodes: Vec<Point3> = self
            .locations
            .iter()
            .map(|p| Point3::new(p[0], p[1], p[2]))
            .collect();
        if !(2..=64).contains(&nodes.len()) || (closed && nodes.len() < 3) {
            return Err("A member path needs 2–64 nodes, and 3 or more for a closed loop.".into());
        }
        if !self
            .locations
            .iter()
            .flatten()
            .all(|x| x.is_finite() && x.abs() <= 1e6)
            || !self.p[5].is_finite()
        {
            return Err("Member nodes and roll must be finite.".into());
        }
        let n = nodes.len();
        let count = if closed { n } else { n - 1 };
        let mut dirs = vec![];
        for s in 0..count {
            let d = nodes[(s + 1) % n] - nodes[s];
            if d.magnitude() < 1e-6 {
                return Err(format!("Member segment {} has no length.", s + 1));
            }
            dirs.push(d.normalize());
        }
        let (sin, cos) = self.p[5].to_radians().sin_cos();
        let mut plan = vec![];
        for s in 0..count {
            let (a, b, d) = (nodes[s], nodes[(s + 1) % n], dirs[s]);
            let before = if s > 0 {
                Some(dirs[s - 1])
            } else {
                closed.then(|| dirs[count - 1])
            };
            let after = if s + 1 < count {
                Some(dirs[s + 1])
            } else {
                closed.then(|| dirs[0])
            };
            let mitre = |other: Option<V3>| -> Result<V3, String> {
                let m = other.map_or(d, |o| o + d);
                if m.magnitude() < 0.4 {
                    return Err(format!(
                        "The path turns back too sharply at segment {}.",
                        s + 1
                    ));
                }
                Ok(m.normalize())
            };
            let (m0, m1) = (mitre(before)?, mitre(after)?);
            // Profile height follows world Z, or Y for a vertical member.
            let up = if d.z.abs() > 0.99 {
                V3::new(0., 1., 0.)
            } else {
                V3::new(0., 0., 1.)
            };
            let y0 = (up - d * up.dot(d)).normalize();
            let x0 = y0.cross(d);
            let (x, y) = (x0 * cos + y0 * sin, y0 * cos - x0 * sin);
            let mut short = false;
            let mut rings = |profile: &[[f64; 2]]| -> [Vec<Point3>; 2] {
                let mut out = [vec![], vec![]];
                for q in profile {
                    let q = a + x * q[0] + y * q[1];
                    let t0 = (a - q).dot(m0) / d.dot(m0);
                    let t1 = (b - q).dot(m1) / d.dot(m1);
                    short |= t1 - t0 < 1e-3;
                    out[0].push(q + d * t0);
                    out[1].push(q + d * t1);
                }
                out
            };
            let outer = rings(&outer);
            let inner = inner.as_deref().map(&mut rings);
            if short {
                return Err(format!(
                    "Member segment {} is too short for its mitres.",
                    s + 1
                ));
            }
            plan.push(Segment {
                length: (b - a).magnitude(),
                outer,
                inner,
            });
        }
        Ok(plan)
    }
    pub fn member_solids(&self) -> Result<Vec<Solid>, String> {
        self.member_plan()?
            .into_iter()
            .map(|s| match s.inner {
                Some(inner) => tube(s.outer, inner),
                None => close_sections(&s.outer.map(|r| polygon(&r))),
            })
            .collect()
    }
}

/// Identical profile and length count as one row. Lengths are node to node,
/// the long side of a mitred piece.
pub fn member_cut_list(all: &[Feature]) -> Vec<CutRow> {
    let mut rows: Vec<CutRow> = vec![];
    for f in all
        .iter()
        .filter(|f| f.kind == Kind::Member && !f.suppressed)
    {
        let (Ok(plan), Ok(area)) = (f.member_plan(), f.member_area()) else {
            continue;
        };
        let profile = f.member_label();
        for s in plan {
            match rows
                .iter_mut()
                .find(|r| r.profile == profile && (r.length - s.length).abs() < 0.005)
            {
                Some(r) => r.qty += 1,
                None => rows.push(CutRow {
                    profile: profile.clone(),
                    qty: 1,
                    length: s.length,
                    area,
                }),
            }
        }
    }
    rows.sort_by(|a, b| {
        a.profile
            .cmp(&b.profile)
            .then(b.length.total_cmp(&a.length))
    });
    rows
}

pub fn member_cut_csv(all: &[Feature], density: f64) -> String {
    let mut out =
        String::from("Item,Profile,Qty,Length each (mm),Total length (mm),Mass each (g)\n");
    for (i, r) in member_cut_list(all).iter().enumerate() {
        out += &format!(
            "{},\"{}\",{},{:.3},{:.3},{:.3}\n",
            i + 1,
            r.profile,
            r.qty,
            r.length,
            r.length * r.qty as f64,
            r.area * r.length / 1000. * density
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model;
    fn member(kind: f64, nodes: &[[f64; 3]], closed: bool) -> Feature {
        let mut f = Feature::new(Kind::Member, false, 1);
        f.target = "Frame".into();
        f.p = [kind, 10., 10., 2., f64::from(u8::from(closed)), 0.];
        f.locations = nodes.to_vec();
        f
    }
    fn build(f: &Feature) -> model::Part {
        let history = vec![f.clone()];
        let loaded = model::from_text(&model::to_text(&history)).unwrap();
        assert_eq!(loaded, history);
        let (body, errors) = model::rebuild(&loaded, &mut vec![]);
        assert!(errors[0].is_none(), "{errors:?}");
        let part = body.unwrap();
        assert!(model::step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        part
    }
    #[test]
    fn mitred_tube_frame_has_four_bodies_and_centreline_volume() {
        let frame = member(
            0.,
            &[[0., 0., 0.], [100., 0., 0.], [100., 60., 0.], [0., 60., 0.]],
            true,
        );
        let part = build(&frame);
        assert_eq!(
            part.keys().cloned().collect::<Vec<_>>(),
            ["Frame-1", "Frame-2", "Frame-3", "Frame-4"]
        );
        // A mitre through the centreline node keeps volume = area x centreline length.
        let volume = model::mesh(&part).volume();
        assert!((volume - 64. * 320.).abs() < 1e-6, "{volume}");
        let one = model::mesh(
            &[("a".to_string(), part["Frame-2"].clone())]
                .into_iter()
                .collect(),
        )
        .volume();
        assert!((one - 64. * 60.).abs() < 1e-6, "{one}");
        let rows = member_cut_list(&[frame.clone()]);
        assert_eq!(
            rows.iter().map(|r| (r.qty, r.length)).collect::<Vec<_>>(),
            [(2, 100.), (2, 60.)]
        );
        assert!(
            member_cut_csv(&[frame], 7.85).contains("\"RHS 10 x 10 x 2\",2,100.000,200.000,50.240")
        );
    }
    #[test]
    fn open_bar_runs_in_3d_and_bad_paths_are_rejected() {
        let mut bar = member(3., &[[0., 0., 0.], [100., 0., 0.], [100., 0., 50.]], false);
        let part = build(&bar);
        assert_eq!(part.len(), 2);
        let section = 16. * 25. * (std::f64::consts::PI / 16.).sin();
        let volume = model::mesh(&part).volume();
        assert!((volume - section * 150.).abs() < 1e-6, "{volume}");
        let (lo, hi) = model::mesh(&part).bounds().unwrap();
        assert!(
            (hi[2] - 50.).abs() < 1e-9 && lo[0].abs() < 1e-9,
            "{lo:?} {hi:?}"
        );
        bar.locations[2] = [0., 0., 1.];
        assert!(bar.member_plan().is_err());
        bar.locations[2] = [100., 0., 3.];
        assert!(bar.member_plan().is_err());
        let mut thin = member(0., &[[0., 0., 0.], [50., 0., 0.]], false);
        thin.p[3] = 5.;
        assert!(thin.member_plan().is_err());
        thin.p[3] = 2.;
        thin.p[4] = 1.;
        assert!(thin.member_plan().is_err());
    }
}
