//! Derived geometry and engineering utilities: inserting saved parts and meshes as
//! bodies, mesh decimation, the ISO metric hole table, a cost and footprint estimate,
//! tolerance stack-up and the exact common volume of two meshes.
use super::meshbool::{self, Op};
use super::{Design, Feature, Solid, TriMesh, builder, rebuild, v3};
use std::cell::Cell;

thread_local! {
    static DEPTH: Cell<usize> = const { Cell::new(0) };
}

/// Bodies of the part or mesh file named in `source`, moved by `p[0..3]`.
// ponytail: the file is read when the feature rebuilds, so an edit to the source shows
// after this part is reopened or the feature is touched; add file watching if needed.
pub(super) fn insert(f: &Feature) -> Result<Vec<Solid>, String> {
    let path = std::path::Path::new(&f.source);
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let solids: Vec<Solid> = match ext.as_str() {
        "rcadm" => {
            let depth = DEPTH.get();
            if depth >= 4 {
                return Err("Inserted parts are nested too deeply, or insert themselves.".into());
            }
            let text = std::fs::read_to_string(path)
                .map_err(|e| format!("Cannot read {}: {e}", f.source))?;
            let (features, _) = Design::load(&text)?;
            DEPTH.set(depth + 1);
            let (part, errors) = rebuild(&features, &mut vec![]);
            DEPTH.set(depth);
            if let Some(e) = errors.into_iter().flatten().next() {
                return Err(format!("The inserted part has a failed feature: {e}"));
            }
            part.ok_or("The inserted part is empty.")?
                .values()
                .map(|s| (**s).clone())
                .collect()
        }
        "stl" => {
            let bytes =
                std::fs::read(path).map_err(|e| format!("Cannot read {}: {e}", f.source))?;
            vec![mesh_solid(&read_stl(&bytes)?)?]
        }
        _ => return Err("Insert an .rcadm part or an .stl mesh.".into()),
    };
    let shift = v3([f.p[0], f.p[1], f.p[2]]);
    Ok(solids
        .iter()
        .map(|s| builder::translated(s, shift))
        .collect())
}

/// A closed triangle mesh as a solid whose coplanar triangles are merged into flat faces.
pub fn mesh_solid(m: &TriMesh) -> Result<Solid, String> {
    if m.tris.len() > 50_000 {
        return Err("The mesh has more than 50000 triangles; decimate it first.".into());
    }
    let mut m = m.clone();
    if m.volume() < 0. {
        for t in &mut m.tris {
            t.swap(1, 2);
        }
    }
    meshbool::solid(&meshbool::boolean(&m, &m, Op::Union)?)
        .map_err(|e| format!("The mesh is not one closed body: {e}"))
}

pub fn read_stl(bytes: &[u8]) -> Result<TriMesh, String> {
    let mut m = TriMesh::default();
    let mut push = |p: [f64; 3]| -> Result<(), String> {
        if !p.iter().all(|x| x.is_finite() && x.abs() < 1e7) {
            return Err("The STL has coordinates out of range.".into());
        }
        m.points.push(p);
        if m.points.len() % 3 == 0 {
            let n = m.points.len();
            m.tris.push([n - 3, n - 2, n - 1]);
        }
        Ok(())
    };
    let binary = bytes.len() >= 84 && {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        bytes.len() == 84 + 50 * count
    };
    if binary {
        for facet in bytes[84..].chunks_exact(50) {
            for v in 0..3 {
                let at = 12 + 12 * v;
                push(std::array::from_fn(|k| {
                    let b = &facet[at + 4 * k..at + 4 * k + 4];
                    f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64
                }))?;
            }
        }
    } else {
        let text = std::str::from_utf8(bytes).map_err(|_| "This is not an STL file.")?;
        for line in text.lines() {
            let mut words = line.split_whitespace();
            if words.next() == Some("vertex") {
                let v: Vec<f64> = words.filter_map(|w| w.parse().ok()).collect();
                let [x, y, z] = v[..] else {
                    return Err("An STL vertex needs three numbers.".into());
                };
                push([x, y, z])?;
            }
        }
    }
    if m.tris.is_empty() || m.points.len() % 3 != 0 {
        return Err("The STL holds no complete triangles.".into());
    }
    Ok(m)
}

/// Fewer triangles by snapping vertices to a grid of `cell` mm and dropping what collapses.
// ponytail: vertex clustering, not error-driven; upgrade to quadric edge collapse for
// feature-preserving decimation.
pub fn decimated(m: &TriMesh, cell: f64) -> TriMesh {
    let mut out = TriMesh::default();
    let mut seen = std::collections::HashMap::new();
    let mut sums: Vec<([f64; 3], f64)> = vec![];
    let map: Vec<usize> = m
        .points
        .iter()
        .map(|p| {
            let key = p.map(|x| (x / cell).round() as i64);
            let i = *seen.entry(key).or_insert_with(|| {
                sums.push(([0.; 3], 0.));
                sums.len() - 1
            });
            for k in 0..3 {
                sums[i].0[k] += p[k];
            }
            sums[i].1 += 1.;
            i
        })
        .collect();
    out.points = sums.iter().map(|(s, n)| s.map(|x| x / n)).collect();
    let mut used = std::collections::HashSet::new();
    for t in &m.tris {
        let t = t.map(|i| map[i]);
        let mut key = t;
        key.sort_unstable();
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] && used.insert(key) {
            out.tris.push(t);
        }
    }
    out
}

/// Volume two closed meshes share, when the Boolean can form it.
pub fn common_volume(a: &TriMesh, b: &TriMesh) -> Option<f64> {
    meshbool::boolean(a, b, Op::Intersect)
        .ok()
        .map(|m| m.volume().abs())
}

/// ISO metric sizes: name, diameter, coarse pitch, clearance hole (close, normal, loose
/// per ISO 273) and counterbore diameter for a socket head cap screw.
pub const METRIC: [(&str, f64, f64, [f64; 3], f64); 10] = [
    ("M3", 3., 0.5, [3.2, 3.4, 3.6], 6.5),
    ("M4", 4., 0.7, [4.3, 4.5, 4.8], 8.),
    ("M5", 5., 0.8, [5.3, 5.5, 5.8], 10.),
    ("M6", 6., 1., [6.4, 6.6, 7.], 11.),
    ("M8", 8., 1.25, [8.4, 9., 10.], 15.),
    ("M10", 10., 1.5, [10.5, 11., 12.], 18.),
    ("M12", 12., 1.75, [13., 13.5, 14.5], 20.),
    ("M16", 16., 2., [17., 17.5, 18.5], 26.),
    ("M20", 20., 2.5, [21., 22., 24.], 33.),
    ("M24", 24., 3., [25., 26., 28.], 40.),
];

/// Unified inch sizes (UNC): name, diameter and threads per inch, clearance hole (close,
/// normal, loose; minimum diameters per ASME B18.2.8) and the usual counterbore diameter
/// for a socket head cap screw. All lengths in inches.
pub const INCH: [(&str, f64, f64, [f64; 3], f64); 10] = [
    ("#4", 0.112, 40., [0.120, 0.128, 0.144], 7. / 32.),
    ("#6", 0.138, 32., [0.154, 0.170, 0.185], 9. / 32.),
    ("#8", 0.164, 32., [0.180, 0.196, 0.213], 5. / 16.),
    ("#10", 0.190, 24., [0.206, 0.221, 0.238], 3. / 8.),
    ("1/4", 0.25, 20., [0.266, 0.281, 0.297], 7. / 16.),
    ("5/16", 0.3125, 18., [0.328, 0.344, 0.359], 17. / 32.),
    ("3/8", 0.375, 16., [0.391, 0.406, 0.422], 5. / 8.),
    ("1/2", 0.5, 13., [0.531, 0.562, 0.609], 13. / 16.),
    ("5/8", 0.625, 11., [0.656, 0.688, 0.734], 1.),
    ("3/4", 0.75, 10., [0.781, 0.812, 0.906], 1.1875),
];

/// Every screw size the hole wizard knows, metric first.
pub fn screw_sizes() -> Vec<&'static str> {
    METRIC
        .iter()
        .map(|r| r.0)
        .chain(INCH.iter().map(|r| r.0))
        .collect()
}

/// A table row in millimetres: diameter, pitch, clearance holes, counterbore, threads per inch.
fn screw(size: &str) -> Option<(f64, f64, [f64; 3], f64, Option<f64>)> {
    if let Some(r) = METRIC.iter().find(|r| r.0.eq_ignore_ascii_case(size)) {
        return Some((r.1, r.2, r.3, r.4, None));
    }
    let r = INCH.iter().find(|r| r.0 == size)?;
    Some((
        r.1 * 25.4,
        25.4 / r.2,
        r.3.map(|c| c * 25.4),
        r.4 * 25.4,
        Some(r.2),
    ))
}

/// Size a hole's parameters (`p[2]` diameter, `p[3]` type, `p[4]` head, `p[5]` depth of
/// the counterbore) for a metric or inch screw. A tapped hole gets the tap drill, and keeps the
/// nominal size and pitch in `p[4]`, `p[5]`.
pub fn hole_standard(p: &mut [f64; 6], size: &str, fit: usize) -> Result<(), String> {
    let (d, pitch, clear, bore, _) =
        screw(size).ok_or_else(|| format!("Unknown size {size}; use M3 to M24 or #4 to 3/4."))?;
    match p[3].round() as usize {
        3 => {
            p[2] = d - pitch;
            p[4] = d;
            p[5] = pitch;
        }
        kind => {
            p[2] = clear[fit.min(2)];
            if matches!(kind, 1 | 4) {
                p[4] = bore;
                p[5] = d;
            }
            if kind == 2 {
                p[4] = 2. * d;
            }
        }
    }
    Ok(())
}

/// Thread callout of a tapped hole.
pub fn thread_note(p: &[f64; 6]) -> Option<String> {
    if p[3].round() as usize != 3 {
        return None;
    }
    let standard = METRIC
        .iter()
        .find(|r| r.1 == p[4] && r.2 == p[5] && (r.1 - r.2 - p[2]).abs() < 1e-9);
    let inch = INCH.iter().find(|r| {
        let (d, pitch) = (r.1 * 25.4, 25.4 / r.2);
        d == p[4] && pitch == p[5] && (d - pitch - p[2]).abs() < 1e-9
    });
    Some(match standard {
        Some(r) => format!("{}x{}", r.0, r.2),
        None if inch.is_some() => format!("{}-{} UNC", inch.unwrap().0, inch.unwrap().2),
        None => format!("M{}", p[2]),
    })
}

/// Rough price (USD/kg), embodied carbon (kg CO2e/kg) and energy (MJ/kg) per material.
/// Order-of-magnitude defaults for comparison, not quotations.
pub const ECONOMY: [(&str, f64, f64, f64); 10] = [
    ("Steel", 0.9, 1.9, 25.),
    ("Stainless Steel", 3.5, 6.2, 57.),
    ("Cast Iron", 0.7, 1.5, 20.),
    ("Aluminum 6061", 2.8, 8.6, 155.),
    ("Titanium", 25., 35., 500.),
    ("Copper", 9., 3.8, 60.),
    ("Brass", 7., 4.5, 60.),
    ("Zinc", 3., 3.1, 50.),
    ("ABS", 2.5, 3.5, 95.),
    ("Nylon", 4., 8., 120.),
];

#[derive(Clone, Debug, PartialEq)]
pub struct Cost {
    pub mass_kg: f64,
    pub stock_kg: f64,
    pub minutes: f64,
    pub material: f64,
    pub machining: f64,
    pub setup: f64,
    pub unit: f64,
    pub total: f64,
    pub co2_kg: f64,
    pub energy_mj: f64,
}

/// Machined-from-block estimate: stock is the bounding box, machine time comes from the
/// default raster toolpath unless given, and the setup is shared over the quantity.
#[allow(clippy::too_many_arguments)]
pub fn estimate(
    tri: &TriMesh,
    material: &str,
    density: f64,
    price_per_kg: Option<f64>,
    rate_per_hour: f64,
    minutes: Option<f64>,
    setup_minutes: f64,
    quantity: usize,
) -> Result<Cost, String> {
    let (lo, hi) = tri.bounds().ok_or("There is no body to cost.")?;
    let ok = |x: f64| x.is_finite() && x >= 0.;
    if quantity == 0
        || quantity > 10_000_000
        || !ok(rate_per_hour)
        || !ok(setup_minutes)
        || !price_per_kg.is_none_or(ok)
        || !minutes.is_none_or(ok)
    {
        return Err("Costs, times and the quantity must be positive.".into());
    }
    let row = ECONOMY
        .iter()
        .find(|r| r.0 == material)
        .unwrap_or(&ECONOMY[0]);
    let kg = |mm3: f64| mm3 / 1000. * density / 1000.;
    let stock_kg = kg((0..3).map(|k| hi[k] - lo[k]).product());
    let minutes = match minutes {
        Some(m) => m,
        None => super::mill(tri, &super::CamJob::default())?.minutes,
    };
    let material_cost = stock_kg * price_per_kg.unwrap_or(row.1);
    let machining = minutes / 60. * rate_per_hour;
    let setup = setup_minutes / 60. * rate_per_hour / quantity as f64;
    let unit = material_cost + machining + setup;
    Ok(Cost {
        mass_kg: kg(tri.volume().abs()),
        stock_kg,
        minutes,
        material: material_cost,
        machining,
        setup,
        unit,
        total: unit * quantity as f64,
        co2_kg: stock_kg * row.2,
        energy_mj: stock_kg * row.3,
    })
}

/// One-dimensional tolerance stack of (signed nominal, plus, minus) contributors:
/// nominal, worst-case minimum and maximum, and the statistical (root-sum-square) band.
pub fn stack(dims: &[(f64, f64, f64)]) -> [f64; 5] {
    let nominal: f64 = dims.iter().map(|d| d.0).sum();
    let max: f64 = dims.iter().map(|d| d.0 + d.1).sum();
    let min: f64 = dims.iter().map(|d| d.0 - d.2).sum();
    let mean: f64 = dims.iter().map(|d| d.0 + (d.1 - d.2) / 2.).sum();
    let rss = dims
        .iter()
        .map(|d| ((d.1 + d.2) / 2.).powi(2))
        .sum::<f64>()
        .sqrt();
    [nominal, min, max, mean - rss, mean + rss]
}

#[cfg(test)]
mod tests {
    use super::super::{Kind, Plane, Shape, mesh, solid_mesh};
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
    fn stl(m: &TriMesh) -> Vec<u8> {
        let mut out = vec![0u8; 80];
        out.extend((m.tris.len() as u32).to_le_bytes());
        for t in &m.tris {
            out.extend([0u8; 12]);
            for i in t {
                for x in m.points[*i] {
                    out.extend((x as f32).to_le_bytes());
                }
            }
            out.extend([0u8; 2]);
        }
        out
    }

    #[test]
    fn inserts_a_saved_part_and_a_mesh_as_bodies() {
        let dir = tempfile::tempdir().unwrap();
        let mut block = Feature::new(Kind::Extrude, false, 1);
        block.plane = Plane::Top;
        block.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 20.,
            h: 10.,
        }];
        block.amount = 5.;
        let file = dir.path().join("block.rcadm");
        std::fs::write(&file, Design::default().save(&[block.clone()])).unwrap();
        let mut derived = Feature::new(Kind::InsertPart, false, 1);
        derived.source = file.to_string_lossy().into_owned();
        derived.p[0] = 100.;
        let (part, errors) = rebuild(&[derived.clone()], &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let m = mesh(&part.unwrap());
        assert!((m.volume() - 1000.).abs() < 1e-6);
        assert!((m.bounds().unwrap().0[0] - 100.).abs() < 1e-9);
        // A later feature edits the derived body like any other.
        let mut boss = block.clone();
        boss.name = "Boss".into();
        boss.offset = 5.;
        boss.shapes = vec![Shape::Rect {
            x: 100.,
            y: 0.,
            w: 5.,
            h: 5.,
        }];
        let (part, errors) = rebuild(&[derived.clone(), boss], &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        assert!((mesh(&part.unwrap()).volume() - 1125.).abs() < 1e-6);
        // A mesh comes in as flat faces, whichever way its triangles wind.
        let mut inside_out = cuboid([0.; 3], [4., 5., 6.]);
        for t in &mut inside_out.tris {
            t.swap(1, 2);
        }
        let file = dir.path().join("box.stl");
        std::fs::write(&file, stl(&inside_out)).unwrap();
        derived.source = file.to_string_lossy().into_owned();
        let (part, errors) = rebuild(&[derived.clone()], &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let part = part.unwrap();
        assert_eq!(part["Main"].boundaries()[0].len(), 6);
        assert!((solid_mesh(&part["Main"]).volume() - 120.).abs() < 1e-6);
        // Missing files and open meshes are reported.
        derived.source = dir.path().join("none.rcadm").to_string_lossy().into_owned();
        assert!(rebuild(&[derived.clone()], &mut vec![]).1[0].is_some());
        let mut open = cuboid([0.; 3], [1.; 3]);
        open.tris.pop();
        assert!(mesh_solid(&open).is_err());
        assert!(read_stl(b"solid x\nfacet\nvertex 0 0\nendsolid").is_err());
    }

    #[test]
    fn decimation_hole_table_cost_stack_and_common_volume() {
        // Clustering welds the separate corners an STL carries and keeps the shape.
        let raw = read_stl(&stl(&cuboid([0.; 3], [10., 4., 4.]))).unwrap();
        assert_eq!(raw.points.len(), 36);
        let welded = decimated(&raw, 1e-3);
        assert_eq!((welded.points.len(), welded.tris.len()), (8, 12));
        assert!((welded.volume() - 160.).abs() < 1e-6);
        assert!(decimated(&raw, 50.).tris.is_empty());

        let mut p = [0., 0., 0., 1., 0., 0.];
        hole_standard(&mut p, "m6", 1).unwrap();
        assert_eq!((p[2], p[4], p[5]), (6.6, 11., 6.));
        p[3] = 3.;
        hole_standard(&mut p, "M8", 0).unwrap();
        assert_eq!(p[2], 6.75);
        assert_eq!(thread_note(&p).as_deref(), Some("M8x1.25"));
        assert_eq!(
            thread_note(&[0., 0., 6., 3., 11., 4.]).as_deref(),
            Some("M6")
        );
        assert!(hole_standard(&mut p, "M7", 0).is_err());
        hole_standard(&mut p, "1/4", 0).unwrap();
        assert!((p[2] - (0.25 - 0.05) * 25.4).abs() < 1e-9);
        assert_eq!(thread_note(&p).as_deref(), Some("1/4-20 UNC"));
        p[3] = 1.;
        hole_standard(&mut p, "#10", 2).unwrap();
        assert!((p[2] - 0.238 * 25.4).abs() < 1e-9 && (p[4] - 9.525).abs() < 1e-9);
        assert!((p[5] - 4.826).abs() < 1e-9);
        assert_eq!(screw_sizes().len(), 20);

        let block = cuboid([0.; 3], [100., 50., 20.]);
        let c = estimate(&block, "Aluminum 6061", 2.7, None, 60., Some(10.), 30., 10).unwrap();
        assert!((c.stock_kg - 0.27).abs() < 1e-12 && (c.mass_kg - 0.27).abs() < 1e-12);
        assert!((c.material - 0.756).abs() < 1e-9 && (c.machining - 10.).abs() < 1e-9);
        assert!((c.setup - 3.).abs() < 1e-9 && (c.total - 137.56).abs() < 1e-9);
        assert!((c.co2_kg - 2.322).abs() < 1e-9);
        assert!(
            estimate(&block, "Steel", 7.85, None, 60., None, 0., 1)
                .unwrap()
                .minutes
                > 0.
        );
        assert!(estimate(&block, "Steel", 7.85, None, 60., None, 0., 0).is_err());

        let s = stack(&[(10., 0.1, 0.1), (20., 0.2, 0.), (-5., 0.05, 0.05)]);
        assert!((s[0] - 25.).abs() < 1e-12 && (s[1] - 24.85).abs() < 1e-12);
        assert!((s[2] - 25.35).abs() < 1e-12);
        let rss = (0.01f64 + 0.01 + 0.0025).sqrt();
        assert!((s[3] - (25.1 - rss)).abs() < 1e-12 && (s[4] - (25.1 + rss)).abs() < 1e-12);

        let a = cuboid([0.; 3], [10.; 3]);
        assert!((common_volume(&a, &cuboid([5.; 3], [15.; 3])).unwrap() - 125.).abs() < 1e-9);
        assert!(common_volume(&a, &cuboid([10., 0., 0.], [20., 10., 10.])).unwrap() < 1e-9);
    }
}
