//! Planar sketch relations. Eliminate fixed and relative coordinates exactly,
//! then solve the remaining small nonlinear system by damped least squares.
use super::{Feature, Shape};
use std::collections::BTreeMap;
type Point = [f64; 2];
const EPS: f64 = 1e-7;
const FREE: usize = usize::MAX;

#[derive(Debug, PartialEq)]
pub struct ConstraintStatus {
    pub free: usize,
    pub redundant: usize,
    pub residual: f64,
}

#[derive(Clone, Copy)]
enum Rule {
    Length(usize, usize, f64),
    Angle(usize, usize, usize, usize, f64),
    Parallel(usize, usize, usize, usize),
    Perpendicular(usize, usize, usize, usize),
    Equal(usize, usize, usize, usize),
    Line(usize, usize, usize, f64),
    Mid(usize, usize, usize, usize),
    Symmetric(usize, usize, usize, usize),
}
fn vector(a: Point, b: Point) -> Point {
    [b[0] - a[0], b[1] - a[1]]
}
fn length(a: Point) -> f64 {
    a[0].hypot(a[1])
}
fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn unit(a: Point) -> Result<Point, String> {
    let n = length(a);
    if n < 1e-10 {
        return Err("A constrained edge has zero length.".into());
    }
    Ok([a[0] / n, a[1] / n])
}

impl Rule {
    fn residual(self, p: &[Point]) -> Result<f64, String> {
        use Rule::*;
        let v = |i, j| vector(p[i], p[j]);
        let r = match self {
            Length(a, b, d) => length(v(a, b)) - d,
            Equal(a, b, c, d) => length(v(a, b)) - length(v(c, d)),
            Line(i, a, b, offset) => cross(unit(v(a, b))?, v(a, i)) - offset,
            Mid(i, a, b, k) => p[i][k] - (p[a][k] + p[b][k]) * 0.5,
            Symmetric(a, b, c, d) => cross(
                unit(v(c, d))?,
                [
                    (p[a][0] + p[b][0]) * 0.5 - p[c][0],
                    (p[a][1] + p[b][1]) * 0.5 - p[c][1],
                ],
            ),
            Parallel(a, b, c, d) => cross(unit(v(a, b))?, unit(v(c, d))?),
            Perpendicular(a, b, c, d) => dot(unit(v(a, b))?, unit(v(c, d))?),
            Angle(a, b, c, d, t) => {
                let (x, y) = (unit(v(a, b))?, unit(v(c, d))?);
                let delta = cross(x, y).atan2(dot(x, y)) - t.to_radians();
                delta.sin().atan2(delta.cos())
            }
        };
        if !r.is_finite() {
            return Err("Invalid sketch residual.".into());
        }
        Ok(r)
    }
}

struct Sketch {
    points: Vec<Point>,
    radii: Vec<Option<f64>>,
    names: BTreeMap<String, usize>,
    edges: Vec<Vec<(usize, f64)>>,
    equations: usize,
    rules: Vec<Rule>,
}
impl Sketch {
    fn new(shapes: &[Shape]) -> Self {
        let mut s = Self {
            points: vec![],
            radii: vec![],
            names: BTreeMap::new(),
            edges: vec![],
            equations: 0,
            rules: vec![],
        };
        for (i, shape) in shapes.iter().enumerate() {
            let mut add = |j: usize, p: Point, r: Option<f64>| {
                let index = s.points.len();
                s.names.insert(format!("{i}:{j}"), index);
                if i == 0 {
                    s.names.insert(j.to_string(), index);
                }
                s.points.push(p);
                s.radii.push(r);
            };
            match shape {
                Shape::Poly(vertices)
                | Shape::Spline(vertices)
                | Shape::Open(vertices)
                | Shape::OpenSpline(vertices) => {
                    for (j, &p) in vertices.iter().enumerate() {
                        add(j, p, None)
                    }
                }
                Shape::Construction(a, b) => {
                    add(0, *a, None);
                    add(1, *b, None);
                }
                Shape::Arcs(vertices) => {
                    for (j, q) in vertices.iter().enumerate() {
                        add(j, [q[0], q[1]], None)
                    }
                }
                Shape::Rect { x, y, .. }
                | Shape::Ngon { x, y, .. }
                | Shape::Ellipse { x, y, .. }
                | Shape::Conic { x, y, .. } => add(0, [*x, *y], None),
                Shape::Circle { x, y, r } => add(0, [*x, *y], Some(r.abs())),
                Shape::Slot { x1, y1, x2, y2, .. } => {
                    add(0, [*x1, *y1], None);
                    add(1, [*x2, *y2], None);
                }
            }
        }
        s.edges = vec![vec![]; s.points.len() * 2 + 1];
        s
    }
    fn write(&self, shapes: &mut [Shape]) {
        let mut pts = self.points.iter().copied();
        for shape in shapes {
            match shape {
                Shape::Poly(vertices)
                | Shape::Spline(vertices)
                | Shape::Open(vertices)
                | Shape::OpenSpline(vertices) => {
                    for p in vertices {
                        *p = pts.next().unwrap()
                    }
                }
                Shape::Construction(a, b) => {
                    *a = pts.next().unwrap();
                    *b = pts.next().unwrap();
                }
                Shape::Arcs(vertices) => {
                    for q in vertices {
                        [q[0], q[1]] = pts.next().unwrap()
                    }
                }
                Shape::Rect { x, y, .. }
                | Shape::Ngon { x, y, .. }
                | Shape::Ellipse { x, y, .. }
                | Shape::Conic { x, y, .. }
                | Shape::Circle { x, y, .. } => [*x, *y] = pts.next().unwrap(),
                Shape::Slot { x1, y1, x2, y2, .. } => {
                    [*x1, *y1] = pts.next().unwrap();
                    [*x2, *y2] = pts.next().unwrap();
                }
            }
        }
    }
    fn link(&mut self, a: usize, b: usize, d: f64) {
        self.edges[a].push((b, d));
        self.edges[b].push((a, -d));
        self.equations += 1;
    }
    fn parse(&mut self, text: &str) -> Result<(), String> {
        let origin = self.points.len() * 2;
        for (idx, line) in text.split(';').map(str::trim).enumerate() {
            if line.is_empty() {
                continue;
            }
            let err = || format!("Invalid relation {}: {line}", idx + 1);
            let pt = |s: &str| self.names.get(s).copied().ok_or_else(err);
            let num = |s: &str| {
                s.parse::<f64>()
                    .ok()
                    .filter(|x| x.is_finite() && x.abs() <= 1e9)
                    .ok_or_else(err)
            };
            let radius = |i: usize| self.radii[i].filter(|r| *r > 0.).ok_or_else(err);
            let args = line.split_whitespace().collect::<Vec<_>>();
            use Rule::*;
            match args.as_slice() {
                [axis @ ("x" | "y"), p, d] => {
                    self.link(origin, pt(p)? * 2 + usize::from(*axis == "y"), num(d)?)
                }
                ["fix", p, x, y] => {
                    let i = pt(p)? * 2;
                    self.link(origin, i, num(x)?);
                    self.link(origin, i + 1, num(y)?);
                }
                [kind @ ("h" | "v"), a, b] => {
                    let k = usize::from(*kind == "h");
                    self.link(2 * pt(a)? + k, 2 * pt(b)? + k, 0.);
                }
                [axis @ ("dx" | "dy"), a, b, d] => {
                    let k = usize::from(*axis == "dy");
                    self.link(2 * pt(a)? + k, 2 * pt(b)? + k, num(d)?);
                }
                ["coincident" | "concentric", a, b] => {
                    let (i, j) = (pt(a)? * 2, pt(b)? * 2);
                    for k in 0..2 {
                        self.link(i + k, j + k, 0.);
                    }
                }
                ["distance", a, b, d] if num(d)? > 0. => {
                    self.rules.push(Length(pt(a)?, pt(b)?, num(d)?))
                }
                ["touch" | "internal", a, b] => {
                    let (i, j) = (pt(a)?, pt(b)?);
                    let (x, y) = (radius(i)?, radius(j)?);
                    let d = if args[0] == "touch" {
                        x + y
                    } else {
                        (x - y).abs()
                    };
                    if d < EPS {
                        return Err(err());
                    }
                    self.rules.push(Length(i, j, d))
                }
                ["on", p, a, b] => self.rules.push(Line(pt(p)?, pt(a)?, pt(b)?, 0.)),
                ["tangent", p, a, b] => {
                    let (i, j, k) = (pt(p)?, pt(a)?, pt(b)?);
                    let side = cross(
                        vector(self.points[j], self.points[k]),
                        vector(self.points[j], self.points[i]),
                    );
                    self.rules.push(Line(
                        i,
                        j,
                        k,
                        if side < 0. { -radius(i)? } else { radius(i)? },
                    ));
                }
                ["midpoint", p, a, b] => {
                    for k in 0..2 {
                        self.rules.push(Mid(pt(p)?, pt(a)?, pt(b)?, k))
                    }
                }
                ["angle", a, b, c, d, t] => {
                    self.rules
                        .push(Angle(pt(a)?, pt(b)?, pt(c)?, pt(d)?, num(t)?))
                }
                [op, a, b, c, d] => {
                    let (a, b, c, d) = (pt(a)?, pt(b)?, pt(c)?, pt(d)?);
                    let rule = match *op {
                        "parallel" => Parallel(a, b, c, d),
                        "perpendicular" => Perpendicular(a, b, c, d),
                        "equal" => Equal(a, b, c, d),
                        "symmetric" => {
                            self.rules.push(Symmetric(a, b, c, d));
                            Perpendicular(a, b, c, d)
                        }
                        _ => return Err(err()),
                    };
                    self.rules.push(rule);
                }
                _ => return Err(err()),
            }
            if self.rules.len() > 256 || self.equations > 20000 {
                return Err("Sketch relation limit exceeded.".into());
            }
        }
        Ok(())
    }

    fn solve(&mut self) -> Result<ConstraintStatus, String> {
        let origin = self.points.len() * 2;
        let mut coord = vec![None; origin + 1];
        let mut group = vec![FREE; origin + 1];
        let mut count = 0;
        for start in std::iter::once(origin).chain(0..origin) {
            if coord[start].is_some() {
                continue;
            }
            let mut root = FREE;
            let base = if start == origin {
                0.
            } else {
                root = count;
                count += 1;
                self.points[start / 2][start % 2]
            };
            let mut stack = vec![(start, base)];
            while let Some((i, x)) = stack.pop() {
                if !x.is_finite() {
                    return Err("Non-finite sketch coordinate.".into());
                }
                if let Some(old) = coord[i] {
                    if f64::abs(old - x) > EPS {
                        return Err("Conflicting sketch dimensions or relations.".into());
                    }
                    continue;
                }
                coord[i] = Some(x);
                group[i] = root;
                if i < origin {
                    self.points[i / 2][i % 2] = x;
                }
                for &(j, d) in &self.edges[i] {
                    stack.push((j, x + d));
                }
            }
        }
        let mut status = ConstraintStatus {
            free: count,
            redundant: self.equations - (origin - count),
            residual: 0.,
        };
        if self.rules.is_empty() {
            return Ok(status);
        }
        if count > 128 || origin > 4096 {
            return Err("Nonlinear solve supports 128 free coordinates and 2048 points. Fix more dimensions or split the sketch.".into());
        }
        let residual = |p: &[Point]| {
            self.rules
                .iter()
                .map(|rule| rule.residual(p))
                .collect::<Result<Vec<_>, _>>()
        };
        let mut lambda = 1e-5;
        for _ in 0..80 {
            let r = residual(&self.points)?;
            let mut jac = vec![vec![0.; count]; r.len()];
            let offset = |points: &mut [Point], d: &[f64]| {
                for (i, x) in points.iter_mut().flatten().enumerate() {
                    if group[i] != FREE {
                        *x += d[group[i]];
                    }
                }
            };
            for j in 0..count {
                let mut d = vec![0.; count];
                d[j] = 1e-6;
                let mut plus = self.points.clone();
                offset(&mut plus, &d);
                let mut minus = self.points.clone();
                d[j] *= -1.;
                offset(&mut minus, &d);
                let (a, b) = (residual(&plus)?, residual(&minus)?);
                for i in 0..r.len() {
                    let mut diff = a[i] - b[i];
                    if matches!(self.rules[i], Rule::Angle(..)) {
                        diff = diff.sin().atan2(diff.cos());
                    }
                    jac[i][j] = diff / 2e-6;
                }
            }
            status.residual = r.iter().map(|x| x.abs()).fold(0., f64::max);
            if status.residual <= EPS {
                let independent = rank(jac);
                status.free -= independent;
                status.redundant += self.rules.len() - independent;
                return Ok(status);
            }
            if count == 0 {
                break;
            }
            let mut system = vec![vec![0.; count + 1]; count];
            for j in 0..count {
                for (row, &error) in jac.iter().zip(&r) {
                    if row[j] == 0. {
                        continue;
                    }
                    for k in 0..count {
                        system[j][k] += row[j] * row[k];
                    }
                    system[j][count] -= row[j] * error;
                }
                system[j][j] += lambda;
            }
            let d = solve_system(system)?;
            let mut trial = self.points.clone();
            offset(&mut trial, &d);
            let norm = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>();
            if residual(&trial).is_ok_and(|next| norm(&next) < norm(&r)) {
                self.points = trial;
                lambda = (lambda * 0.25_f64).max(1e-12);
            } else {
                lambda *= 10.;
                if lambda > 1e10 {
                    break;
                }
            }
        }
        Err(format!(
            "Sketch did not converge; check conflicting dimensions or the initial shape (residual {:.6}).",
            status.residual
        ))
    }
}

fn rank(mut rows: Vec<Vec<f64>>) -> usize {
    let mut pivot = 0;
    for j in 0..rows[0].len() {
        let Some(i) =
            (pivot..rows.len()).max_by(|&a, &b| rows[a][j].abs().total_cmp(&rows[b][j].abs()))
        else {
            break;
        };
        if rows[i][j].abs() < 1e-8 {
            continue;
        }
        rows.swap(pivot, i);
        for k in pivot + 1..rows.len() {
            let scale = rows[k][j] / rows[pivot][j];
            for col in j..rows[k].len() {
                rows[k][col] -= scale * rows[pivot][col];
            }
        }
        pivot += 1;
    }
    pivot
}

fn solve_system(mut m: Vec<Vec<f64>>) -> Result<Vec<f64>, String> {
    let n = m.len();
    for j in 0..n {
        let p = (j..n)
            .max_by(|&a, &b| m[a][j].abs().total_cmp(&m[b][j].abs()))
            .unwrap();
        m.swap(j, p);
        let pivot = m[j][j];
        if !pivot.is_finite() || pivot.abs() < 1e-18 {
            return Err("Singular sketch system.".into());
        }
        for i in j + 1..n {
            let scale = m[i][j] / pivot;
            for k in j..=n {
                m[i][k] -= scale * m[j][k];
            }
        }
    }
    let mut result = vec![0.; n];
    for i in (0..n).rev() {
        let known = (i + 1..n).map(|k| m[i][k] * result[k]).sum::<f64>();
        result[i] = (m[i][n] - known) / m[i][i];
    }
    Ok(result)
}

impl Feature {
    pub fn solve_sketch(&mut self) -> Result<(), String> {
        if self.relations.trim().is_empty() {
            return Ok(());
        }
        self.solve_relations().map(|_| ())
    }
    pub fn solve_relations(&mut self) -> Result<ConstraintStatus, String> {
        let mut sketch = Sketch::new(&self.shapes);
        sketch.parse(&self.relations)?;
        let status = sketch.solve()?;
        let mut shapes = self.shapes.clone();
        sketch.write(&mut shapes);
        if shapes.iter().any(|s| !s.valid()) {
            return Err("Relations collapsed a sketch profile.".into());
        }
        self.shapes = shapes;
        Ok(status)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn solves_driven_triangle_and_reports_degrees_of_freedom() {
        let mut sketch = Sketch::new(&[Shape::Poly(vec![[2., 1.], [4., 1.], [4., 3.]])]);
        sketch
            .parse("fix 0 0 0; h 0 1; distance 0 1 3; angle 0 1 1 2 90; distance 0 2 5; h 0 1")
            .unwrap();
        let solved = sketch.solve().unwrap();
        assert_eq!((solved.free, solved.redundant), (0, 1));
        assert!(length(vector(sketch.points[2], [3., 4.])) < 1e-6);
        let mut open = Sketch::new(&[Shape::Circle {
            x: 0.,
            y: 2.,
            r: 1.,
        }]);
        open.parse("x 0 2").unwrap();
        assert_eq!(open.solve().unwrap().free, 1);
    }
    #[test]
    fn mixed_profiles_resolve_tangency_and_symmetry() {
        let mut sketch = Sketch::new(&[
            Shape::Poly(vec![[0., 0.], [10., 0.], [10., 10.], [0., 10.]]),
            Shape::Circle {
                x: 2.,
                y: 3.,
                r: 2.,
            },
            Shape::Circle {
                x: 8.,
                y: 3.,
                r: 2.,
            },
        ]);
        sketch.parse("fix 0 0 0; fix 1 10 0; fix 2 10 10; fix 3 0 10; x 1:0 2; tangent 1:0 0 1; touch 1:0 2:0; h 1:0 2:0").unwrap();
        assert_eq!(sketch.solve().unwrap().free, 0);
        assert!(length(vector(sketch.points[5], [6., 2.])) < 1e-6);
        let mut sym = Sketch::new(&[Shape::Poly(vec![[0., 0.], [10., 0.], [3., 2.], [4., -1.]])]);
        sym.parse("fix 0 0 0; fix 1 10 0; fix 2 3 2; symmetric 2 3 0 1")
            .unwrap();
        assert_eq!(sym.solve().unwrap().free, 0);
        assert!(length(vector(sym.points[3], [3., -2.])) < 1e-6);
    }
    #[test]
    fn sketch_relations_detect_conflicts_and_redundant_geometry() {
        let shapes = [Shape::Poly(vec![[0., 0.], [8., 0.], [9., 8.], [0., 7.]])];
        let mut s = Sketch::new(&shapes);
        s.parse("fix 0 0 0; fix 1 8 0; perpendicular 0 1 1 2; parallel 0 1 2 3; equal 0 1 1 2; v 0 3; equal 1 2 2 3").unwrap();
        let solved = s.solve().unwrap();
        assert_eq!((solved.free, solved.redundant), (0, 1));
        assert!(length(vector(s.points[2], [8., 8.])) < 1e-6);
        let mut bad = Sketch::new(&shapes);
        bad.parse("fix 0 0 0; fix 1 8 0; distance 0 1 10").unwrap();
        assert!(bad.solve().is_err());
        assert!(bad.parse("coincident 0 8:1").is_err());
    }
}
