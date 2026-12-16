use super::{Feature, Kind};

impl Feature {
    pub fn translations(&self) -> Result<Vec<[f64; 3]>, String> {
        let mut offsets = Vec::new();
        match self.kind {
            Kind::LinearPattern => {
                for i in 1..self.count.clamp(2, 200) {
                    offsets.push(std::array::from_fn(|k| self.p[k] * i as f64));
                }
            }
            Kind::TablePattern | Kind::VariablePattern => offsets.clone_from(&self.locations),
            Kind::FillPattern => {
                let [w, h, dx, dy, ..] = self.p;
                if ![w, h, dx, dy].iter().all(|x| x.is_finite() && *x > 0.) {
                    return Err("Fill width, height and pitches must be positive.".into());
                }
                let nx = (w / dx + 1e-10).floor() as usize;
                let ny = (h / dy + 1e-10).floor() as usize;
                if nx >= 200 || ny >= 200 || (nx + 1) * (ny + 1) > 200 {
                    return Err("Fill exceeds 200 instances.".into());
                }
                let (u, v, _) = self.plane.axes();
                for j in 0..=ny {
                    for i in 0..=nx {
                        if i + j != 0 {
                            offsets.push(std::array::from_fn(|k| {
                                u[k] * dx * i as f64 + v[k] * dy * j as f64
                            }));
                        }
                    }
                }
            }
            Kind::CurvePattern => {
                let mut path = vec![[0.; 3]];
                path.extend_from_slice(&self.locations);
                let lengths: Vec<f64> = path
                    .windows(2)
                    .map(|p| {
                        (0..3)
                            .map(|k| (p[1][k] - p[0][k]).powi(2))
                            .sum::<f64>()
                            .sqrt()
                    })
                    .collect();
                if lengths.iter().any(|d| !d.is_finite() || *d < 1e-8) {
                    return Err("Path has a zero or invalid segment.".into());
                }
                let total = lengths.iter().sum::<f64>();
                let count = self.count.clamp(2, 200);
                for i in 1..count {
                    let mut d = total * i as f64 / (count - 1) as f64;
                    for (j, &len) in lengths.iter().enumerate() {
                        if d <= len || j + 1 == lengths.len() {
                            offsets.push(std::array::from_fn(|k| {
                                path[j][k] + (path[j + 1][k] - path[j][k]) * (d / len).min(1.)
                            }));
                            break;
                        }
                        d -= len;
                    }
                }
            }
            _ => return Err("Not a translation pattern.".into()),
        }
        if !(1..200).contains(&offsets.len()) {
            return Err("A pattern needs 1–199 copies.".into());
        }
        for (i, p) in offsets.iter().enumerate() {
            if !p.iter().all(|v| v.is_finite())
                || offsets[..i]
                    .iter()
                    .chain(std::iter::once(&[0.; 3]))
                    .any(|q| (0..3).all(|k| (p[k] - q[k]).abs() < 1e-8))
            {
                return Err(
                    "Pattern locations must be finite, distinct and away from the seed.".into(),
                );
            }
        }
        Ok(offsets)
    }
}
