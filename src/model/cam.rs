//! 3-axis milling from the top: a height map of the part, a flat end mill dropped onto
//! it, and zigzag raster passes level by level, written as G-code.
// ponytail: stock is the bounding box and every level rasters the whole footprint that
// still has material; add contour-parallel roughing and rest machining when cycle time matters.

use super::TriMesh;

#[derive(Clone, Debug, PartialEq)]
pub struct Job {
    /// Flat end mill diameter, mm.
    pub tool: f64,
    pub stepover: f64,
    pub stepdown: f64,
    /// Feed rates, mm/min.
    pub feed: f64,
    pub plunge: f64,
    /// Rapid height above the top of the part.
    pub clearance: f64,
}

impl Default for Job {
    fn default() -> Self {
        Job {
            tool: 6.,
            stepover: 3.,
            stepdown: 2.,
            feed: 600.,
            plunge: 200.,
            clearance: 5.,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Program {
    pub gcode: String,
    pub cut_mm: f64,
    pub rapid_mm: f64,
    pub levels: usize,
    pub rows: usize,
    pub minutes: f64,
    pub top: f64,
    pub lowest: f64,
}

pub fn mill(tri: &TriMesh, job: &Job) -> Result<Program, String> {
    let ok = |x: f64, lo: f64, hi: f64| x.is_finite() && x >= lo && x <= hi;
    if !ok(job.tool, 0.1, 100.)
        || !ok(job.stepover, 0.01, job.tool)
        || !ok(job.stepdown, 0.01, 1000.)
        || !ok(job.feed, 1., 100000.)
        || !ok(job.plunge, 1., 100000.)
        || !ok(job.clearance, 0.1, 1000.)
    {
        return Err("Check the tool: diameter 0.1 to 100 mm, stepover up to the diameter, positive stepdown, feeds and clearance.".into());
    }
    let (lo, hi) = tri.bounds().ok_or("There is no body to machine.")?;
    let r = job.tool / 2.;
    let (x0, y0) = (lo[0] - r, lo[1] - r);
    let (w, d) = (hi[0] - lo[0] + job.tool, hi[1] - lo[1] + job.tool);
    let mut res = (job.stepover / 2.).min(job.tool / 4.);
    if (w / res + 1.) * (d / res + 1.) > 4e6 {
        res = (w * d / 4e6).sqrt();
    }
    let (nx, ny) = ((w / res).ceil() as usize + 1, (d / res).ceil() as usize + 1);
    let top = hi[2];
    // A cell with no part above it is marked empty, so the cutter never gouges at the edge.
    let mut height = vec![f64::NEG_INFINITY; nx * ny];
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| tri.points[i]);
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-12 {
            continue;
        }
        let span = |k: usize, origin: f64, n: usize| {
            let (min, max) = (a[k].min(b[k]).min(c[k]), a[k].max(b[k]).max(c[k]));
            let first = ((min - origin) / res).floor().max(0.) as usize;
            let last = (((max - origin) / res).ceil().max(0.) as usize).min(n - 1);
            first..=last
        };
        for j in span(1, y0, ny) {
            for i in span(0, x0, nx) {
                let (x, y) = (x0 + i as f64 * res, y0 + j as f64 * res);
                let w0 = ((b[0] - x) * (c[1] - y) - (b[1] - y) * (c[0] - x)) / area;
                let w1 = ((c[0] - x) * (a[1] - y) - (c[1] - y) * (a[0] - x)) / area;
                let w2 = 1. - w0 - w1;
                if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
                    let z = w0 * a[2] + w1 * b[2] + w2 * c[2];
                    let cell = &mut height[i + nx * j];
                    *cell = cell.max(z);
                }
            }
        }
    }
    // The machining floor is the lowest upward-facing surface: the tool rests on the
    // part and never plunges into it. Empty stock cells sit at this same floor.
    let floor = height
        .iter()
        .copied()
        .filter(|z| z.is_finite())
        .fold(f64::INFINITY, f64::min);
    if !floor.is_finite() {
        return Err("The body has no upward-facing surface.".into());
    }
    // Drop the cutter: its flat bottom rests on the highest point under it. The reach is
    // widened by one sample diagonal so walls between samples are never gouged.
    let reach = r + res * std::f64::consts::SQRT_2 / 2.;
    let rc = (reach / res).ceil() as isize;
    let disc: Vec<(isize, isize)> = (-rc..=rc)
        .flat_map(|j| (-rc..=rc).map(move |i| (i, j)))
        .filter(|(i, j)| ((i * i + j * j) as f64).sqrt() * res <= reach)
        .collect();
    let step = ((job.stepover / res).round() as usize).max(1);
    let rows: Vec<usize> = (0..ny).step_by(step).collect();
    let mut tool_z = vec![floor; nx * rows.len()];
    for (row, &j) in rows.iter().enumerate() {
        for i in 0..nx {
            let mut z = floor;
            for (di, dj) in &disc {
                let (a, b) = (i as isize + di, j as isize + dj);
                if a >= 0 && b >= 0 && (a as usize) < nx && (b as usize) < ny {
                    z = z.max(height[a as usize + nx * b as usize]);
                }
            }
            tool_z[i + nx * row] = z;
        }
    }
    let mut levels = vec![];
    let mut z = top - job.stepdown;
    while z > floor + 1e-9 {
        levels.push(z);
        z -= job.stepdown;
    }
    levels.push(floor);
    let safe = top + job.clearance;
    let n = |x: f64| {
        let s = format!("{x:.3}");
        if s == "-0.000" {
            "0.000".to_string()
        } else {
            s
        }
    };
    let mut g = format!(
        "(RCAD Modeler 3-axis raster, {} mm flat end mill)\nG21\nG90\nG17\nG0 Z{}\n",
        n(job.tool),
        n(safe)
    );
    let (mut cut, mut rapid, mut plunged, mut passes) = (0., 0., 0., 0);
    let mut lowest = f64::MAX;
    let mut at: Option<[f64; 2]> = None;
    let mut forward = true;
    let mut above = f64::MAX;
    for &level in &levels {
        for (row, &j) in rows.iter().enumerate() {
            let line = &tool_z[nx * row..nx * (row + 1)];
            // Nothing new to remove on this row if the last level already reached the part.
            if line.iter().all(|&z| z >= above) {
                continue;
            }
            let y = y0 + j as f64 * res;
            let order: Vec<usize> = if forward {
                (0..nx).collect()
            } else {
                (0..nx).rev().collect()
            };
            forward = !forward;
            let point = |i: usize| (x0 + i as f64 * res, line[i].max(level));
            let (sx, sz) = point(order[0]);
            if let Some(p) = at {
                rapid += (sx - p[0]).hypot(y - p[1]);
            }
            g += &format!(
                "G0 X{} Y{}\nG1 Z{} F{}\n",
                n(sx),
                n(y),
                n(sz),
                n(job.plunge)
            );
            plunged += safe - sz;
            let mut last = (sx, sz);
            lowest = lowest.min(sz);
            for k in 1..nx {
                let (x, z) = point(order[k]);
                // Keep only the points where the slope changes.
                let keep = k == nx - 1 || {
                    let (nx2, nz2) = point(order[k + 1]);
                    ((z - last.1) * (nx2 - x) - (nz2 - z) * (x - last.0)).abs() > 1e-9
                };
                if keep {
                    g += &format!("G1 X{} Z{} F{}\n", n(x), n(z), n(job.feed));
                    cut += (x - last.0).hypot(z - last.1);
                    last = (x, z);
                }
                lowest = lowest.min(z);
            }
            g += &format!("G0 Z{}\n", n(safe));
            rapid += 2. * (safe - last.1).abs();
            at = Some([last.0, y]);
            passes += 1;
        }
        above = level;
    }
    g += "M30\n";
    Ok(Program {
        gcode: g,
        cut_mm: cut,
        rapid_mm: rapid,
        levels: levels.len(),
        rows: passes,
        minutes: cut / job.feed + plunged / job.plunge,
        top,
        lowest,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cuboid(lo: [f64; 3], hi: [f64; 3]) -> TriMesh {
        let p = |i: usize| std::array::from_fn(|a| if (i >> a) & 1 == 0 { lo[a] } else { hi[a] });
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

    #[test]
    fn raster_never_gouges_and_reaches_the_floor_of_the_part() {
        // A 40 x 40 x 5 plate with a 10 x 10 boss standing 5 mm above it.
        let mut part = cuboid([0.; 3], [40., 40., 5.]);
        part.append(cuboid([15., 15., 5.], [25., 25., 10.]));
        let job = Job {
            tool: 4.,
            stepover: 2.,
            stepdown: 3.,
            ..Job::default()
        };
        let p = mill(&part, &job).unwrap();
        assert!(
            p.gcode.starts_with("(RCAD")
                && p.gcode.contains("\nG21\nG90\n")
                && p.gcode.ends_with("M30\n")
        );
        // Boss 10 -> plate 5 with 3 mm stepdown: two passes (7, then the 5 floor).
        assert_eq!(p.levels, 2);
        assert!((p.lowest - 5.).abs() < 1e-9 && p.cut_mm > 0. && p.minutes > 0.);
        let (mut x, mut y, mut z) = (0., 0., 0.);
        let (mut cuts, mut on_plate, mut on_boss) = (0, false, false);
        for line in p.gcode.lines() {
            for word in line.split_whitespace() {
                let value = || word[1..].parse::<f64>().unwrap();
                match word.as_bytes()[0] {
                    b'X' => x = value(),
                    b'Y' => y = value(),
                    b'Z' => z = value(),
                    _ => {}
                }
            }
            if !line.starts_with("G1 ") {
                continue;
            }
            cuts += 1;
            assert!(z >= 5. - 1e-9, "{line}");
            // Distance from the tool centre to the boss footprint.
            let (dx, dy) = ((x - 20f64).abs() - 5., (y - 20f64).abs() - 5.);
            let gap = dx.max(0.).hypot(dy.max(0.));
            // The tool rests on the boss top (z = 10) from its edge out to the cutter
            // radius; the flat crossing collapses to those two endpoints at gap = 2.
            if gap < 3. {
                assert!(z >= 10. - 1e-9, "gouge at {line}");
                on_boss |= (z - 10.).abs() < 1e-9;
            }
            on_plate |= (z - 5.).abs() < 1e-9 && gap > 4.;
        }
        assert!(cuts > 50 && on_plate && on_boss);
        assert!(
            mill(
                &part,
                &Job {
                    stepover: 9.,
                    ..job
                }
            )
            .is_err()
        );
    }
}
