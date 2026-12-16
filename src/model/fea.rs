//! Linear static stress study. The body is sampled onto a grid of 8-node bricks that
//! fills its bounding box exactly, one face of the box is held and one is loaded, and
//! the displacements are solved with a matrix-free preconditioned conjugate gradient.
// ponytail: voxel bricks stair-step curved and sloped walls and stiffen thin bending
// members (full integration); upgrade to a conforming tetrahedral mesh for those.

use super::TriMesh;

pub const FACES: [&str; 6] = ["-x", "+x", "-y", "+y", "-z", "+z"];

#[derive(Clone, Debug, PartialEq)]
pub struct Study {
    /// Target brick size in mm.
    pub cell: f64,
    /// Young's modulus in MPa and Poisson's ratio.
    pub youngs: f64,
    pub poisson: f64,
    /// Bounding-box faces, as indexes into `FACES`.
    pub fixed: usize,
    pub loaded: usize,
    /// Total force on the loaded face, newtons.
    pub force: [f64; 3],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    pub elements: usize,
    pub nodes: usize,
    pub cell: [f64; 3],
    pub loaded_area: f64,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    pub residual: f64,
}

/// Young's modulus (MPa) and Poisson's ratio for the library materials.
pub fn elastic(material: &str) -> (f64, f64) {
    match material {
        "Stainless Steel" => (193000., 0.29),
        "Cast Iron" => (110000., 0.26),
        "Aluminum 6061" => (68900., 0.33),
        "Titanium" => (113800., 0.34),
        "Copper" => (117000., 0.34),
        "Brass" => (100000., 0.34),
        "Zinc" => (96500., 0.25),
        "ABS" => (2300., 0.35),
        "Nylon" => (2700., 0.39),
        _ => (210000., 0.3),
    }
}

fn gradients(xi: [f64; 3], h: [f64; 3]) -> [[f64; 3]; 8] {
    std::array::from_fn(|c| {
        let s: [f64; 3] = std::array::from_fn(|a| if (c >> a) & 1 == 1 { 1. } else { -1. });
        std::array::from_fn(|a| {
            let (b, d) = ((a + 1) % 3, (a + 2) % 3);
            s[a] * (1. + s[b] * xi[b]) * (1. + s[d] * xi[d]) / 8. * 2. / h[a]
        })
    })
}

fn strain_matrix(g: &[[f64; 3]; 8]) -> [[f64; 24]; 6] {
    let mut b = [[0.; 24]; 6];
    for (c, d) in g.iter().enumerate() {
        let k = 3 * c;
        b[0][k] = d[0];
        b[1][k + 1] = d[1];
        b[2][k + 2] = d[2];
        b[3][k] = d[1];
        b[3][k + 1] = d[0];
        b[4][k + 1] = d[2];
        b[4][k + 2] = d[1];
        b[5][k] = d[2];
        b[5][k + 2] = d[0];
    }
    b
}

fn material(e: f64, nu: f64) -> [[f64; 6]; 6] {
    let (lam, mu) = (e * nu / ((1. + nu) * (1. - 2. * nu)), e / (2. * (1. + nu)));
    let mut d = [[0.; 6]; 6];
    for i in 0..3 {
        for j in 0..3 {
            d[i][j] = lam;
        }
        d[i][i] += 2. * mu;
        d[i + 3][i + 3] = mu;
    }
    d
}

fn stiffness(h: [f64; 3], d: &[[f64; 6]; 6]) -> Vec<[f64; 24]> {
    let mut k = vec![[0.; 24]; 24];
    let q = 1. / 3f64.sqrt();
    let weight = h[0] * h[1] * h[2] / 8.;
    for gp in 0..8 {
        let xi = std::array::from_fn(|a| if (gp >> a) & 1 == 1 { q } else { -q });
        let b = strain_matrix(&gradients(xi, h));
        let mut db = [[0.; 24]; 6];
        for i in 0..6 {
            for j in 0..6 {
                if d[i][j] != 0. {
                    for c in 0..24 {
                        db[i][c] += d[i][j] * b[j][c];
                    }
                }
            }
        }
        for r in 0..24 {
            for c in 0..24 {
                let mut s = 0.;
                for i in 0..6 {
                    s += b[i][r] * db[i][c];
                }
                k[r][c] += s * weight;
            }
        }
    }
    k
}

/// Which bricks have their centre inside the closed mesh, by casting a ray up each column.
fn occupancy(tri: &TriMesh, lo: [f64; 3], n: [usize; 3], h: [f64; 3]) -> Vec<bool> {
    let mut hits: Vec<Vec<f64>> = vec![vec![]; n[0] * n[1]];
    // A tiny skew keeps column centres off triangle edges and diagonals.
    let centre = |i: usize, a: usize| lo[a] + (i as f64 + 0.5 + [3.7e-7, 7.1e-7][a]) * h[a];
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| tri.points[i]);
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-14 {
            continue;
        }
        let span = |k: usize| {
            let (min, max) = (a[k].min(b[k]).min(c[k]), a[k].max(b[k]).max(c[k]));
            let first = (((min - lo[k]) / h[k] - 0.5).floor().max(0.)) as usize;
            let last = (((max - lo[k]) / h[k] - 0.5).ceil().max(0.) as usize).min(n[k] - 1);
            first..=last
        };
        for j in span(1) {
            for i in span(0) {
                let (x, y) = (centre(i, 0), centre(j, 1));
                let w0 = ((b[0] - x) * (c[1] - y) - (b[1] - y) * (c[0] - x)) / area;
                let w1 = ((c[0] - x) * (a[1] - y) - (c[1] - y) * (a[0] - x)) / area;
                let w2 = 1. - w0 - w1;
                if w0 >= 0. && w1 >= 0. && w2 >= 0. {
                    hits[i + n[0] * j].push(w0 * a[2] + w1 * b[2] + w2 * c[2]);
                }
            }
        }
    }
    let mut solid = vec![false; n[0] * n[1] * n[2]];
    for (col, zs) in hits.iter().enumerate() {
        for k in 0..n[2] {
            let z = lo[2] + (k as f64 + 0.5) * h[2];
            solid[col + n[0] * n[1] * k] = zs.iter().filter(|&&hit| hit < z).count() % 2 == 1;
        }
    }
    solid
}

pub fn solve(tri: &TriMesh, s: &Study) -> Result<Outcome, String> {
    if !(s.youngs > 0. && s.poisson >= 0. && s.poisson < 0.495 && s.cell > 0.) {
        return Err("Check the modulus, Poisson's ratio (0 to 0.49) and cell size.".into());
    }
    if s.fixed > 5 || s.loaded > 5 || s.fixed == s.loaded {
        return Err("Choose two different faces to hold and to load.".into());
    }
    if !s.force.iter().all(|x| x.is_finite()) || s.force.iter().all(|x| *x == 0.) {
        return Err("Enter a force.".into());
    }
    let (lo, hi) = tri.bounds().ok_or("There is no body to study.")?;
    let n: [usize; 3] =
        std::array::from_fn(|a| (((hi[a] - lo[a]) / s.cell).round() as usize).max(1));
    if n[0] * n[1] * n[2] > 150_000 {
        return Err(format!(
            "A {} mm cell needs {} bricks; the limit is 150000. Use a larger cell.",
            s.cell,
            n[0] * n[1] * n[2]
        ));
    }
    let h: [f64; 3] = std::array::from_fn(|a| (hi[a] - lo[a]) / n[a] as f64);
    if h.iter().any(|x| *x < 1e-9) {
        return Err("The body has no thickness.".into());
    }
    let solid = occupancy(tri, lo, n, h);
    let elems: Vec<[usize; 3]> = (0..solid.len())
        .filter(|&e| solid[e])
        .map(|e| [e % n[0], e / n[0] % n[1], e / (n[0] * n[1])])
        .collect();
    if elems.is_empty() {
        return Err("The body is thinner than one cell. Use a smaller cell.".into());
    }
    let m = [n[0] + 1, n[1] + 1, n[2] + 1];
    let node = |e: &[usize; 3], c: usize| {
        (e[0] + (c & 1)) + m[0] * ((e[1] + ((c >> 1) & 1)) + m[1] * (e[2] + ((c >> 2) & 1)))
    };
    let dofs = 3 * m[0] * m[1] * m[2];
    let d = material(s.youngs, s.poisson);
    let ke = stiffness(h, &d);
    let mut free = vec![false; dofs];
    let mut diag = vec![0.; dofs];
    let mut load = vec![0.; dofs];
    let on = |e: &[usize; 3], face: usize| {
        let a = face / 2;
        if face % 2 == 0 {
            e[a] == 0
        } else {
            e[a] == n[a] - 1
        }
    };
    let corners = |face: usize| (0..8).filter(move |c| (c >> (face / 2)) & 1 == face % 2);
    let loaded = elems.iter().filter(|e| on(e, s.loaded)).count();
    if loaded == 0 || !elems.iter().any(|e| on(e, s.fixed)) {
        return Err("The held or loaded side of the bounding box touches no material.".into());
    }
    for e in &elems {
        for c in 0..8 {
            for a in 0..3 {
                let i = 3 * node(e, c) + a;
                free[i] = true;
                diag[i] += ke[3 * c + a][3 * c + a];
            }
        }
        if on(e, s.loaded) {
            for c in corners(s.loaded) {
                for a in 0..3 {
                    load[3 * node(e, c) + a] += s.force[a] / loaded as f64 / 4.;
                }
            }
        }
    }
    for e in elems.iter().filter(|e| on(e, s.fixed)) {
        for c in corners(s.fixed) {
            for a in 0..3 {
                free[3 * node(e, c) + a] = false;
            }
        }
    }
    for i in 0..dofs {
        if !free[i] {
            load[i] = 0.;
        }
    }
    let gather = |x: &[f64], e: &[usize; 3]| -> [f64; 24] {
        let mut u = [0.; 24];
        for c in 0..8 {
            let base = 3 * node(e, c);
            u[3 * c..3 * c + 3].copy_from_slice(&x[base..base + 3]);
        }
        u
    };
    let apply = |x: &[f64], y: &mut [f64]| {
        y.fill(0.);
        for e in &elems {
            let u = gather(x, e);
            for c in 0..8 {
                let base = 3 * node(e, c);
                for a in 0..3 {
                    let row = &ke[3 * c + a];
                    y[base + a] += row.iter().zip(&u).map(|(k, v)| k * v).sum::<f64>();
                }
            }
        }
        for i in 0..dofs {
            if !free[i] {
                y[i] = 0.;
            }
        }
    };
    let dotp = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let precondition = |r: &[f64], z: &mut [f64]| {
        for i in 0..dofs {
            z[i] = if free[i] { r[i] / diag[i] } else { 0. };
        }
    };
    let norm = dotp(&load, &load).sqrt();
    if norm == 0. {
        return Err("The load falls entirely on held nodes.".into());
    }
    let (mut x, mut r) = (vec![0.; dofs], load.clone());
    let (mut z, mut ap) = (vec![0.; dofs], vec![0.; dofs]);
    precondition(&r, &mut z);
    let mut p = z.clone();
    let mut rz = dotp(&r, &z);
    let (mut iterations, mut residual) = (0, 1.);
    while iterations < 20_000 && residual > 1e-10 {
        apply(&p, &mut ap);
        let pap = dotp(&p, &ap);
        if !(pap > 0.) {
            break;
        }
        let alpha = rz / pap;
        for i in 0..dofs {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        residual = dotp(&r, &r).sqrt() / norm;
        precondition(&r, &mut z);
        let next = dotp(&r, &z);
        let beta = next / rz;
        rz = next;
        for i in 0..dofs {
            p[i] = z[i] + beta * p[i];
        }
        iterations += 1;
    }
    if !(residual < 1e-6) {
        return Err(
            "The study did not converge. The loaded material must connect to the held face.".into(),
        );
    }
    let b0 = strain_matrix(&gradients([0.; 3], h));
    let mut worst: f64 = 0.;
    for e in &elems {
        let u = gather(&x, e);
        let strain: [f64; 6] =
            std::array::from_fn(|i| b0[i].iter().zip(&u).map(|(b, v)| b * v).sum());
        let t: [f64; 6] = std::array::from_fn(|i| (0..6).map(|j| d[i][j] * strain[j]).sum());
        let vm = (0.5 * ((t[0] - t[1]).powi(2) + (t[1] - t[2]).powi(2) + (t[2] - t[0]).powi(2))
            + 3. * (t[3] * t[3] + t[4] * t[4] + t[5] * t[5]))
            .sqrt();
        worst = worst.max(vm);
    }
    let max_displacement = x
        .chunks(3)
        .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
        .fold(0., f64::max);
    let a = s.loaded / 2;
    Ok(Outcome {
        elements: elems.len(),
        nodes: diag.iter().filter(|d| **d > 0.).count(),
        cell: h,
        loaded_area: loaded as f64 * h[(a + 1) % 3] * h[(a + 2) % 3],
        max_displacement,
        max_von_mises: worst,
        iterations,
        residual,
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
    fn axial_bar_matches_hand_calculation() {
        let bar = cuboid([0.; 3], [10., 10., 100.]);
        let study = Study {
            cell: 5.,
            youngs: 210000.,
            poisson: 0.,
            fixed: 4,
            loaded: 5,
            force: [0., 0., 1000.],
        };
        let out = solve(&bar, &study).unwrap();
        assert_eq!(out.elements, 80);
        assert!((out.loaded_area - 100.).abs() < 1e-9);
        // Stretch PL/EA and stress P/A.
        assert!(
            (out.max_displacement - 1000. * 100. / (210000. * 100.)).abs() < 1e-9,
            "{out:?}"
        );
        assert!((out.max_von_mises - 10.).abs() < 1e-6, "{out:?}");
    }

    #[test]
    fn cantilever_tip_deflection_is_close_to_beam_theory() {
        let beam = cuboid([0.; 3], [10., 10., 100.]);
        let study = Study {
            cell: 2.5,
            youngs: 210000.,
            poisson: 0.3,
            fixed: 4,
            loaded: 5,
            force: [0., 100., 0.],
        };
        let out = solve(&beam, &study).unwrap();
        let exact = 100. * 100f64.powi(3) / (3. * 210000. * 10f64.powi(4) / 12.);
        assert!(
            out.max_displacement > 0.85 * exact && out.max_displacement < 1.03 * exact,
            "{out:?} {exact}"
        );
        // Bending stress at the root is 6PL/bh^2 = 60 MPa at the skin; brick centres read lower.
        assert!(
            out.max_von_mises > 35. && out.max_von_mises < 62.,
            "{out:?}"
        );
    }

    #[test]
    fn rejects_bad_setups_and_follows_the_shape() {
        let bar = cuboid([0.; 3], [10., 10., 100.]);
        let mut study = Study {
            cell: 5.,
            youngs: 210000.,
            poisson: 0.3,
            fixed: 4,
            loaded: 4,
            force: [0., 0., 1.],
        };
        assert!(solve(&bar, &study).is_err());
        study.loaded = 5;
        study.cell = 0.1;
        assert!(solve(&bar, &study).is_err());
        // Two separate blocks: the loaded one is not connected to the held one.
        let mut pair = cuboid([0.; 3], [10., 10., 10.]);
        pair.append(cuboid([0., 0., 20.], [10., 10., 30.]));
        study.cell = 5.;
        assert_eq!(
            occupancy(&pair, [0.; 3], [2, 2, 6], [5.; 3])
                .iter()
                .filter(|x| **x)
                .count(),
            16
        );
        assert!(solve(&pair, &study).is_err());
    }
}
