//! Sections for multi-profile lofts and moving-frame path sweeps.
//! Preview and B-rep generation use the same stations.
use super::{Feature, Kind, Point3, Shape, Solid, V3, Wire, close_sections, p3, polygon, v3, wire};
use truck_meshalgo::prelude::*;

type Ring = Vec<[f64; 3]>;
fn xyz(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn fractions(points: &[[f64; 2]]) -> Result<Vec<f64>, String> {
    let mut lengths = vec![0.];
    for (a, b) in points.iter().zip(points.iter().cycle().skip(1)) {
        let d = (a[0] - b[0]).hypot(a[1] - b[1]);
        if !d.is_finite() || d < 1e-8 {
            return Err("Loft section contains a collapsed edge.".into());
        }
        lengths.push(lengths.last().unwrap() + d);
    }
    let total = *lengths.last().unwrap();
    for d in &mut lengths {
        *d /= total;
    }
    Ok(lengths)
}

impl Feature {
    pub fn has_sections(&self) -> bool {
        (self.kind == Kind::Loft && self.shapes.len() > 1)
            || (self.kind == Kind::Sweep && !self.locations.is_empty())
    }
    pub fn sections(&self) -> Result<Vec<Ring>, String> {
        if self.shapes.is_empty() || self.shapes.iter().any(|s| !s.valid()) {
            return Err("Each section must be a closed profile.".into());
        }
        match self.kind {
            Kind::Loft => self.loft_sections(),
            Kind::Sweep => self.sweep_sections(),
            _ => Err("Expected a loft or sweep.".into()),
        }
    }
    fn loft_sections(&self) -> Result<Vec<Ring>, String> {
        if !(2..=64).contains(&self.shapes.len()) || self.amount <= 0. {
            return Err("Provide 2–64 profiles and a positive loft height.".into());
        }
        let profiles: Vec<_> = self.shapes.iter().map(Shape::outline).collect();
        let same = profiles.iter().all(|p| p.len() == profiles[0].len());
        let lengths = profiles
            .iter()
            .map(|p| fractions(p))
            .collect::<Result<Vec<_>, _>>()?;
        // Keep every corner when edge counts differ. Split longer segments
        // at the union of normalized perimeter coordinates, never round them.
        let mut stations = vec![];
        if !same {
            for t in &lengths {
                stations.extend_from_slice(&t[..t.len() - 1]);
            }
            stations.sort_by(f64::total_cmp);
            stations.dedup_by(|a, b| (*a - *b).abs() < 1e-8);
        }
        let n = if same {
            profiles[0].len()
        } else {
            stations.len()
        };
        if n > 512 || n * profiles.len() > 4096 {
            return Err("Simplify the loft profiles (512 vertices per ring, 4096 total).".into());
        }
        let mut result = vec![];
        for (i, p) in profiles.iter().enumerate() {
            let h = self.amount * i as f64 / (profiles.len() - 1) as f64;
            let z = self.offset + if self.reverse { -h } else { h };
            if same {
                result.push(p.iter().map(|&q| self.point(z, q)).collect::<Ring>());
            } else {
                let mut edge = 0;
                let lengths = &lengths[i];
                let mut ring = Vec::with_capacity(n);
                for &t in &stations {
                    while edge + 1 < p.len() && t >= lengths[edge + 1] {
                        edge += 1
                    }
                    let a = p[edge];
                    let b = p[(edge + 1) % p.len()];
                    let s = (t - lengths[edge]) / (lengths[edge + 1] - lengths[edge]);
                    ring.push(self.point(z, [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]));
                }
                result.push(ring);
            }
        }
        Ok(result)
    }

    fn sweep_sections(&self) -> Result<Vec<Ring>, String> {
        if self.shapes.len() != 1 || self.locations.is_empty() || self.locations.len() > 64 {
            return Err("A path sweep needs one closed profile and 1–64 path vertices.".into());
        }
        let profile = self.shapes[0].outline();
        fractions(&profile)?;
        let center = profile.iter().fold([0., 0.], |a, p| {
            [
                a[0] + p[0] / profile.len() as f64,
                a[1] + p[1] / profile.len() as f64,
            ]
        });
        let origin = p3(self.point(self.offset, center));
        let (u, w, n) = self.plane.axes();
        let mut x = v3(u);
        let mut y = v3(w);
        let mut normal = v3(n);
        let mut path = vec![origin];
        for &delta in &self.locations {
            let next = origin + v3(delta);
            let length = (next - *path.last().unwrap()).magnitude();
            if !length.is_finite() || length < 1e-6 {
                return Err("Remove zero-length or invalid path segments.".into());
            }
            path.push(next);
        }
        if (path[1] - origin).normalize().dot(normal) < 0. {
            normal = -normal;
        }
        if (path[1] - origin).normalize().dot(normal) < 1. - 1e-8 {
            return Err("The first path segment must be normal to the sketch plane.".into());
        }
        let steps = self.p[3] as usize;
        if steps > 16 || self.p[3] != steps as f64 {
            return Err("Use 0–16 path subdivisions.".into());
        }
        if steps > 1 && path.len() > 2 {
            // Cubic Hermite interpolation with one-sided endpoint tangents.
            let mut curve = vec![origin];
            for i in 0..path.len() - 1 {
                let a = path[i];
                let b = path[i + 1];
                let m = if i == 0 {
                    b - a
                } else {
                    (b - path[i - 1]) * 0.5
                };
                let k = if i + 2 == path.len() {
                    b - a
                } else {
                    (path[i + 2] - a) * 0.5
                };
                for j in 1..=steps {
                    let t = j as f64 / steps as f64;
                    curve.push(
                        a + (b - a) * (t * t * (3. - 2. * t)) + m * (t * (1. - t) * (1. - t))
                            - k * (t * t * (1. - t)),
                    );
                }
            }
            path = curve;
        }
        if profile.len() * path.len() > 4096 {
            return Err("Reduce sweep subdivisions or profile vertices (4096 total).".into());
        }
        let mut rings: Vec<Ring> = vec![];
        let mut distance = 0.;
        let total: f64 = path.windows(2).map(|w| (w[1] - w[0]).magnitude()).sum();
        for (i, &c) in path.iter().enumerate() {
            if i > 0 {
                let segment = c - path[i - 1];
                if segment.magnitude() < 1e-8 {
                    return Err("Path folds back on itself.".into());
                }
                distance += segment.magnitude();
                let mut tangent = segment.normalize();
                if i + 1 < path.len() {
                    let next = path[i + 1] - c;
                    if next.magnitude() < 1e-8 {
                        return Err("Path contains a cusp.".into());
                    }
                    tangent += next.normalize();
                    if tangent.magnitude() < 1e-6 {
                        return Err("A sweep cannot reverse at a vertex.".into());
                    }
                    tangent = tangent.normalize();
                }
                // Minimal rotation between normals, preserving roll on a 3D bend.
                let axis = normal.cross(tangent);
                let denom = 1. + normal.dot(tangent);
                if denom < 1e-8 {
                    return Err("Path turns too sharply.".into());
                }
                let transport = |v: V3| v + axis.cross(v) + axis.cross(axis.cross(v)) / denom;
                x = transport(x).normalize();
                y = transport(y).normalize();
                normal = tangent;
            }
            let (s, cos) = (self.p[4] * distance / total).to_radians().sin_cos();
            let ring: Ring = profile
                .iter()
                .map(|p| {
                    let a = p[0] - center[0];
                    let b = p[1] - center[1];
                    xyz(c + x * (a * cos - b * s) + y * (b * cos + a * s))
                })
                .collect();
            if let Some(last) = rings.last() {
                let direction = (c - path[i - 1]).normalize();
                if ring
                    .iter()
                    .zip(last)
                    .any(|(&a, &b)| (p3(a) - p3(b)).dot(direction) <= 1e-8)
                {
                    return Err("The sweep folds at a bend. Increase bend radius or reduce profile size or twist.".into());
                }
            }
            rings.push(ring);
        }
        Ok(rings)
    }

    pub fn section_solid(&self) -> Result<Solid, String> {
        let rings = self.sections()?;
        let wires: Vec<Wire> = if self.kind == Kind::Loft
            && self
                .shapes
                .iter()
                .all(|s| matches!(s, Shape::Circle { .. }))
        {
            self.shapes
                .iter()
                .enumerate()
                .map(|(i, shape)| {
                    let z = self.amount * i as f64 / (self.shapes.len() - 1) as f64;
                    wire(
                        self,
                        self.offset + if self.reverse { -z } else { z },
                        shape,
                        &|p| p,
                    )
                })
                .collect()
        } else {
            rings
                .iter()
                .map(|ring| polygon(&ring.iter().copied().map(p3).collect::<Vec<_>>()))
                .collect()
        };
        close_sections(&wires)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{self, Plane};
    fn part(f: Feature) -> model::TriMesh {
        let history = vec![f];
        let loaded = model::from_text(&model::to_text(&history)).unwrap();
        assert_eq!(loaded, history);
        let (body, errors) = model::rebuild(&loaded, &mut vec![]);
        assert!(errors[0].is_none(), "{errors:?}");
        let part = body.unwrap();
        assert!(model::step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        model::mesh(&part)
    }
    fn square(side: f64) -> Shape {
        Shape::Rect {
            x: -side / 2.,
            y: -side / 2.,
            w: side,
            h: side,
        }
    }
    #[test]
    fn multiple_loft_sections_conserve_frustum_volume() {
        let mut f = Feature::new(Kind::Loft, false, 1);
        f.amount = 40.;
        f.plane = Plane::Top;
        f.shapes = vec![square(20.), square(10.), square(20.)];
        let mesh = part(f.clone());
        let expected = 40. * (400. + 200. + 100.) / 3.;
        assert!((mesh.volume() - expected).abs() < 0.01, "{}", mesh.volume());
        f.reverse = true;
        f.shapes = vec![
            Shape::Circle {
                x: 0.,
                y: 0.,
                r: 8.,
            },
            Shape::Circle {
                x: 2.,
                y: 0.,
                r: 4.,
            },
            Shape::Circle {
                x: 0.,
                y: 0.,
                r: 8.,
            },
        ];
        let mesh = part(f.clone());
        let expected = 40. * std::f64::consts::PI * (64. + 32. + 16.) / 3.;
        assert!((mesh.volume() / expected - 1.).abs() < 0.04);
        assert!((mesh.bounds().unwrap().0[2] + 40.).abs() < 1e-6);
        f.shapes = vec![
            square(20.),
            Shape::Ngon {
                x: 0.,
                y: 0.,
                r: 5.,
                n: 6,
                rot: 225.,
            },
        ];
        let mesh = part(f);
        assert!(mesh.volume() > 2000. && mesh.volume() < 16000.);
    }
    #[test]
    fn transported_path_sweep_rebuilds_and_rejects_cusps() {
        let mut f = Feature::new(Kind::Sweep, false, 1);
        f.plane = Plane::Top;
        f.shapes = vec![square(2.)];
        f.locations = vec![[0., 0., 20.], [20., 0., 40.], [40., 10., 40.]];
        f.p[3] = 6.;
        f.p[4] = 30.;
        let mesh = part(f.clone());
        let (lo, hi) = mesh.bounds().unwrap();
        assert!(lo[2].abs() < 1e-6 && hi[0] > 39. && hi[1] > 9. && hi[2] > 39.);
        assert!((270.0..310.0).contains(&mesh.volume()), "{}", mesh.volume());
        f.locations = vec![[0., 0., 20.], [0., 0., 40.]];
        f.p[4] = 0.;
        assert!((part(f.clone()).volume() - 160.).abs() < 0.01);
        f.locations = vec![[0., 0., 5.], [0., 0., 0.]];
        f.p[3] = 0.;
        assert!(f.sections().is_err());
    }
}
