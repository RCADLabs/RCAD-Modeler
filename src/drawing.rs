//! Drawing sheet: front, top, right and isometric views with overall dimensions and a title
//! block, written as plain DXF lines and text that RCAD Viewer (or any DXF program) opens.

use crate::model::TriMesh;

use serde_json::{Value, json};
use std::path::{Path, PathBuf};

#[derive(Default, Clone, Copy, Debug, PartialEq)]
pub struct Options {
    pub hidden: bool,
    pub section: Option<(usize, f64)>,
    pub detail: bool,
}
impl Options {
    pub fn json(self) -> Value {
        json!({"show_hidden":self.hidden,"section":self.section.map(|(k,t)|json!({"axis":(["x","y","z"][k]),"fraction":t})),"detail":self.detail})
    }
    pub fn update(mut self, args: &Value) -> Result<Self, String> {
        if let Some(h) = args.get("show_hidden") {
            self.hidden = h.as_bool().ok_or("show_hidden must be boolean")?
        }
        if let Some(v) = args.get("detail") {
            self.detail = v.as_bool().ok_or("detail must be boolean")?;
        }
        if let Some(v) = args.get("section") {
            self.section = if v.is_null() {
                None
            } else {
                let k = ["x", "y", "z"]
                    .iter()
                    .position(|s| v["axis"].as_str() == Some(*s))
                    .ok_or("Section axis must be x, y or z.")?;
                let t = v["fraction"]
                    .as_f64()
                    .filter(|&x| x > 0. && x < 1.)
                    .ok_or("Section fraction must be strictly between 0 and 1.")?;
                Some((k, t))
            }
        }
        Ok(self)
    }
    pub fn link(self, path: &Path, source: &Path, density: f64) -> Result<String, String> {
        if !matches!(crate::import::ext(source).as_str(), "rcadm" | "rcada")
            || crate::import::ext(path) != "rcadd"
        {
            return Err("A .rcadd drawing needs a saved RCAD part or assembly.".into());
        }
        let folder = |p: &Path| {
            p.parent()
                .unwrap_or(Path::new("."))
                .join(".")
                .canonicalize()
                .map_err(|e| e.to_string())
        };
        if folder(path)? != folder(source)? {
            return Err("Save the drawing beside its source model.".into());
        }
        let name = source
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or("Invalid model filename.")?;
        Ok(format!(
            "RCADDRAWING 1\n{}\n",
            json!({"source":name,"density":density,"options":self.json()})
        ))
    }
    pub fn read(path: &Path) -> Result<(PathBuf, Self, f64), String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let (header, body) = text.split_once('\n').ok_or("Missing drawing settings.")?;
        if header.trim_end() != "RCADDRAWING 1" {
            return Err("Unsupported drawing version.".into());
        }
        let v: Value = serde_json::from_str(body).map_err(|e| e.to_string())?;
        let name = v["source"].as_str().ok_or("Missing drawing source.")?;
        if name.contains(['/', '\\', ':'])
            || !matches!(
                crate::import::ext(Path::new(name)).as_str(),
                "rcadm" | "rcada"
            )
        {
            return Err("Expected a sibling RCAD model filename.".into());
        }
        let density = v["density"]
            .as_f64()
            .filter(|&x| x > 0. && x <= 30.)
            .ok_or("Invalid drawing density.")?;
        Ok((
            path.with_file_name(name),
            Self::default().update(&v["options"])?,
            density,
        ))
    }
}

// Half-open intersections include a shared vertex only once. Pairing sorted
// scanline crossings leaves holes unhatched without relying on loop order.
fn section_lines(tri: &TriMesh, k: usize, z: f64) -> Vec<[[f64; 2]; 2]> {
    let (u, v) = [(1, 2), (0, 2), (0, 1)][k];
    let mut lines = Vec::new();
    for face in &tri.tris {
        let mut hits = [[0.; 2]; 2];
        let mut n = 0;
        for j in 0..3 {
            let (a, b) = (tri.points[face[j]], tri.points[face[(j + 1) % 3]]);
            if (a[k] > z) == (b[k] > z) {
                continue;
            }
            let t = (z - a[k]) / (b[k] - a[k]);
            hits[n] = [u, v].map(|i| a[i] + t * (b[i] - a[i]));
            n += 1;
        }
        if n == 2 && hits[0] != hits[1] {
            lines.push(hits)
        }
    }
    lines
}
fn hatch(lines: &[[[f64; 2]; 2]], step: f64, mut emit: impl FnMut([f64; 2], [f64; 2])) {
    let mut hits = std::collections::BTreeMap::<i64, Vec<f64>>::new();
    for &[a, b] in lines {
        let (p, q) = (a[1] - a[0], b[1] - b[0]);
        let first = (p.min(q) / step).ceil() as i64;
        let last = (p.max(q) / step).ceil() as i64;
        for i in first..last {
            let t = (i as f64 * step - p) / (q - p);
            hits.entry(i).or_default().push(a[0] + t * (b[0] - a[0]));
        }
    }
    for (i, mut xs) in hits {
        xs.sort_by(f64::total_cmp);
        if xs.len() % 2 != 0 {
            continue;
        }
        let y = i as f64 * step;
        for pair in xs.chunks_exact(2) {
            if pair[1] - pair[0] > 1e-6 {
                emit([pair[0], pair[0] + y], [pair[1], pair[1] + y]);
            }
        }
    }
}
struct Sheet(String);

impl Sheet {
    fn line(&mut self, layer: &str, color: u8, a: [f64; 2], b: [f64; 2]) {
        self.0 += &format!(
            "0\nLINE\n8\n{layer}\n62\n{color}\n10\n{:.4}\n20\n{:.4}\n30\n0\n11\n{:.4}\n21\n{:.4}\n31\n0\n",
            a[0], a[1], b[0], b[1]
        );
    }
    fn text(&mut self, layer: &str, color: u8, at: [f64; 2], height: f64, text: &str) {
        self.0 += &format!(
            "0\nTEXT\n8\n{layer}\n62\n{color}\n10\n{:.4}\n20\n{:.4}\n30\n0\n40\n{height:.4}\n1\n{text}\n",
            at[0], at[1]
        );
    }
    fn rect(&mut self, layer: &str, color: u8, lo: [f64; 2], hi: [f64; 2]) {
        let c = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
        for i in 0..4 {
            self.line(layer, color, c[i], c[(i + 1) % 4]);
        }
    }
    fn circle(&mut self, layer: &str, color: u8, centre: [f64; 2], radius: f64) {
        let n = 24;
        let mut prev = [centre[0] + radius, centre[1]];
        for i in 1..=n {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            let next = [centre[0] + radius * t.cos(), centre[1] + radius * t.sin()];
            self.line(layer, color, prev, next);
            prev = next;
        }
    }
}

fn trim(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

// Projected triangle tree. For each candidate edge, intersect its parameter
// interval with three barycentric half-planes and one depth inequality.
type P = [f64; 3];
struct Occluders {
    lo: P,
    hi: P,
    children: Option<Box<[Occluders; 2]>>,
    faces: Vec<[usize; 3]>,
}
impl Occluders {
    fn build(pts: &[P], faces: &mut [[usize; 3]]) -> Self {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for &i in faces.iter().flatten() {
            for k in 0..3 {
                lo[k] = lo[k].min(pts[i][k]);
                hi[k] = hi[k].max(pts[i][k]);
            }
        }
        if faces.len() <= 12 {
            return Self {
                lo,
                hi,
                children: None,
                faces: faces.to_vec(),
            };
        }
        let k = usize::from(hi[1] - lo[1] > hi[0] - lo[0]);
        let mid = faces.len() / 2;
        let center = |t: &[usize; 3]| pts[t[0]][k] + pts[t[1]][k] + pts[t[2]][k];
        faces.select_nth_unstable_by(mid, |a, b| center(a).total_cmp(&center(b)));
        let (left, right) = faces.split_at_mut(mid);
        Self {
            lo,
            hi,
            children: Some(Box::new([Self::build(pts, left), Self::build(pts, right)])),
            faces: vec![],
        }
    }

    fn hidden(&self, pts: &[P], a: P, b: P, eps: f64, out: &mut Vec<(f64, f64)>) {
        if self.hi[2] <= a[2].min(b[2]) + eps
            || (0..2).any(|k| self.hi[k] < a[k].min(b[k]) || self.lo[k] > a[k].max(b[k]))
        {
            return;
        }
        if let Some(children) = &self.children {
            for node in children.iter() {
                node.hidden(pts, a, b, eps, out)
            }
            return;
        }
        let cross =
            |p: P, q: P, r: P| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        'faces: for face in &self.faces {
            let [p, q, r] = face.map(|i| pts[i]);
            let area = cross(p, q, r);
            if area.abs() < eps * eps {
                continue;
            }
            let weights = |x: P| {
                let u = cross(q, r, x) / area;
                let v = cross(r, p, x) / area;
                let w = 1. - u - v;
                [
                    u + 1e-10,
                    v + 1e-10,
                    w + 1e-10,
                    u * (p[2] - x[2]) + v * (q[2] - x[2]) + w * (r[2] - x[2]) - eps,
                ]
            };
            let (mut start, mut end) = (0_f64, 1_f64);
            for (x, y) in weights(a).into_iter().zip(weights(b)) {
                if x < 0. && y < 0. {
                    continue 'faces;
                }
                if x < 0. {
                    start = start.max(x / (x - y))
                }
                if y < 0. {
                    end = end.min(x / (x - y))
                }
                if start >= end {
                    continue 'faces;
                }
            }
            out.push((start, end));
        }
    }
}

fn split_edge(mut hidden: Vec<(f64, f64)>, mut emit: impl FnMut(f64, f64, bool)) {
    hidden.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut at = 0_f64;
    for (a, b) in hidden {
        if b <= at {
            continue;
        }
        if a > at {
            emit(at, a, false)
        }
        emit(at.max(a), b, true);
        at = b;
    }
    if at < 1. {
        emit(at, 1., false)
    }
}
/// Third-angle layout with optional hidden segments on a separate layer.
pub fn dxf(tri: &TriMesh, name: &str, density: f64, material: &str, options: Options) -> String {
    let show_hidden = options.hidden;
    let Some((lo, hi)) = tri.bounds() else {
        return String::new();
    };
    let size: [f64; 3] = std::array::from_fn(|i| hi[i] - lo[i]);
    let big = size.iter().cloned().fold(1., f64::max);
    let (gap, h) = (big * 0.35 + 10., big * 0.035 + 1.);
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let s6 = 1. / 6f64.sqrt();
    // View direction toward the camera, screen right, screen up, sheet position, label.
    let mut views: Vec<([f64; 3], [f64; 3], [f64; 3], [f64; 2], &str, f64)> = vec![
        (
            [0., -1., 0.],
            [1., 0., 0.],
            [0., 0., 1.],
            [0., 0.],
            "FRONT",
            1.,
        ),
        (
            [0., 0., 1.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., size[2] + gap],
            "TOP",
            1.,
        ),
        (
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [size[0] + gap, 0.],
            "RIGHT",
            1.,
        ),
        (
            [-1., -1., 1.],
            [s2, -s2, 0.],
            [s6, s6, 2. * s6],
            [size[0] + gap, size[2] + gap],
            "ISOMETRIC",
            1.,
        ),
    ];
    if options.detail {
        // An enlarged copy of the front view, marked by a circle there.
        views.push((
            [0., -1., 0.],
            [1., 0., 0.],
            [0., 0., 1.],
            [0., 2. * (size[2] + gap) + size[1] + gap],
            "DETAIL A  2:1",
            2.,
        ));
    }
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut sheet = Sheet(String::from("0\nSECTION\n2\nENTITIES\n"));
    let mut extent = [0f64, 0.];
    for (dir, right, up, at, label, scale) in views {
        let edges = tri.feature_edges(Some(dir));
        let flat = |p: [f64; 3]| [dot(p, right), dot(p, up)];
        let project = |p| [dot(p, right), dot(p, up), dot(p, dir)];
        let pts: Vec<_> = tri.points.iter().copied().map(project).collect();
        let tree = Occluders::build(&pts, &mut tri.tris.clone());
        let corner = edges
            .iter()
            .flatten()
            .map(|p| flat(*p))
            .fold([f64::MAX, f64::MAX], |m, p| {
                [m[0].min(p[0]), m[1].min(p[1])]
            });
        let place = |p: [f64; 3]| {
            [
                (flat(p)[0] - corner[0]) * scale + at[0],
                (flat(p)[1] - corner[1]) * scale + at[1],
            ]
        };
        for e in &edges {
            let (a, b) = (place(e[0]), place(e[1]));
            if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-6 {
                let mut spans = vec![];
                tree.hidden(&pts, project(e[0]), project(e[1]), big * 1e-8, &mut spans);
                let point = |t: f64| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                split_edge(spans, |start, end, hidden| {
                    if hidden && !show_hidden {
                        return;
                    }
                    let (p, q) = (point(start), point(end));
                    if (p[0] - q[0]).hypot(p[1] - q[1]) > 1e-5 {
                        if hidden {
                            sheet.line("HIDDEN", 8, p, q)
                        } else {
                            sheet.line("VISIBLE", 7, p, q)
                        }
                    }
                });
                extent = [extent[0].max(a[0]).max(b[0]), extent[1].max(a[1]).max(b[1])];
            }
        }
        sheet.text("NOTES", 4, [at[0], at[1] - 2.2 * h], h * 0.8, label);
    }
    if options.detail {
        // Mark the enlarged region with a circle in the front view.
        let centre = [size[0] / 2., size[2] / 2.];
        let radius = size[0].min(size[2]) / 4.;
        sheet.circle("NOTES", 1, centre, radius);
        sheet.text("NOTES", 1, [centre[0] + radius, centre[1] + radius], h, "A");
    }
    // Overall dimensions: width and height on the front view, depth on the top view.
    let mut dim = |a: [f64; 2], b: [f64; 2], off: [f64; 2], value: f64| {
        let (p, q) = (
            [a[0] + off[0], a[1] + off[1]],
            [b[0] + off[0], b[1] + off[1]],
        );
        sheet.line("DIMENSIONS", 3, p, q);
        sheet.line(
            "DIMENSIONS",
            3,
            a,
            [a[0] + off[0] * 1.2, a[1] + off[1] * 1.2],
        );
        sheet.line(
            "DIMENSIONS",
            3,
            b,
            [b[0] + off[0] * 1.2, b[1] + off[1] * 1.2],
        );
        sheet.text(
            "DIMENSIONS",
            3,
            [
                (p[0] + q[0]) / 2. + off[0] * 0.25 - h,
                (p[1] + q[1]) / 2. + off[1] * 0.25 + h * 0.3,
            ],
            h,
            &trim(value),
        );
    };
    let far = gap * 0.45;
    dim([0., size[2]], [size[0], size[2]], [0., far], size[0]);
    dim([0., 0.], [0., size[2]], [-far, 0.], size[2]);
    dim(
        [0., size[2] + gap],
        [0., size[2] + gap + size[1]],
        [-far, 0.],
        size[1],
    );
    if let Some((k, t)) = options.section {
        let z = lo[k] + size[k] * t;
        let at = [extent[0] + gap, 0.];
        let (u, v) = [(1, 2), (0, 2), (0, 1)][k];
        let place = |p: [f64; 2]| [at[0] + (p[0] - lo[u]), p[1] - lo[v]];
        let lines = section_lines(tri, k, z);
        for &[a, b] in &lines {
            sheet.line("CUT", 7, place(a), place(b))
        }
        hatch(&lines, big / 35., |a, b| {
            sheet.line("HATCH", 8, place(a), place(b))
        });
        let axis = ["X", "Y", "Z"][k];
        let label = format!(
            "A-A  {axis}={} MM{}",
            trim(z),
            if lines.is_empty() { "  (EMPTY)" } else { "" }
        );
        sheet.text("NOTES", 4, [at[0], -2.2 * h], h * 0.8, &label);
        extent[0] = at[0] + size[u].max(h * label.len() as f64 * 0.6);
        extent[1] = extent[1].max(size[v]);
        let (a, b) = match k {
            0 => ([size[0] * t, 0.], [size[0] * t, size[2]]),
            1 => (
                [0., size[2] + gap + size[1] * t],
                [size[0], size[2] + gap + size[1] * t],
            ),
            _ => ([0., size[2] * t], [size[0], size[2] * t]),
        };
        sheet.line("CUT_PLANE", 1, a, b);
        for p in [a, b] {
            sheet.text("CUT_PLANE", 1, p, h * 0.7, "A")
        }
    }
    // Border and title block.
    let (lo2, hi2) = (
        [-gap, -gap.max(14. * h)],
        [(extent[0] + gap).max(30. * h), extent[1] + gap],
    );
    sheet.rect("BORDER", 8, lo2, hi2);
    let block = [hi2[0] - h * 26., lo2[1]];
    sheet.rect("BORDER", 8, block, [hi2[0], lo2[1] + h * 9.]);
    let volume = tri.volume().abs();
    for (i, line) in [
        format!("PART: {name}"),
        "SCALE 1:1    UNITS: MM    THIRD ANGLE".to_string(),
        format!(
            "SIZE: {} x {} x {}",
            trim(size[0]),
            trim(size[1]),
            trim(size[2])
        ),
        format!(
            "VOLUME: {} MM3    MASS: {} G",
            trim(volume),
            trim(volume / 1000. * density)
        ),
        format!(
            "MATERIAL: {}",
            if material.is_empty() {
                "Custom"
            } else {
                material
            }
        ),
        if show_hidden {
            "RCAD MODELER  -  HIDDEN EDGES SHOWN"
        } else {
            "RCAD MODELER  -  VISIBLE EDGES"
        }
        .to_string(),
    ]
    .iter()
    .enumerate()
    {
        sheet.text(
            "NOTES",
            7,
            [block[0] + h, lo2[1] + h * (7.3 - 1.6 * i as f64)],
            h * 0.9,
            line,
        );
    }
    sheet.0 + "0\nENDSEC\n0\nEOF\n"
}

/// The same sheet as a one-page vector PDF (A3 landscape): visible edges solid, hidden
/// edges dashed, text in Helvetica. Built from the DXF so both outputs always agree.
pub fn pdf(dxf: &str) -> Vec<u8> {
    let rows: Vec<&str> = dxf.lines().collect();
    let (mut lines, mut texts) = (vec![], vec![]);
    let mut i = 0;
    while i + 1 < rows.len() {
        let kind = rows[i + 1].trim();
        if rows[i].trim() != "0" || !matches!(kind, "LINE" | "TEXT") {
            i += 2;
            continue;
        }
        let mut group = std::collections::HashMap::new();
        let mut j = i + 2;
        while j + 1 < rows.len() && rows[j].trim() != "0" {
            group.insert(rows[j].trim(), rows[j + 1]);
            j += 2;
        }
        let n = |k: &str| {
            group
                .get(k)
                .and_then(|v| v.trim().parse::<f64>().ok())
                .unwrap_or(0.)
        };
        if kind == "LINE" {
            let hidden = group.get("8").is_some_and(|l| l.trim() == "HIDDEN");
            lines.push((hidden, [n("10"), n("20"), n("11"), n("21")]));
        } else {
            let text = group.get("1").copied().unwrap_or("").trim_end().to_string();
            texts.push(([n("10"), n("20")], n("40"), text));
        }
        i = j;
    }
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut grow = |p: [f64; 2]| {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    };
    for (_, l) in &lines {
        grow([l[0], l[1]]);
        grow([l[2], l[3]]);
    }
    for (at, h, text) in &texts {
        grow(*at);
        grow([at[0] + 0.55 * h * text.chars().count() as f64, at[1] + h]);
    }
    if lo[0] > hi[0] {
        (lo, hi) = ([0.; 2], [1.; 2]);
    }
    let (page, margin) = ([1190.55, 841.89], 36.);
    let size = [(hi[0] - lo[0]).max(1e-6), (hi[1] - lo[1]).max(1e-6)];
    let scale = ((page[0] - 2. * margin) / size[0]).min((page[1] - 2. * margin) / size[1]);
    let at = |p: [f64; 2]| -> [f64; 2] {
        std::array::from_fn(|k| (page[k] - size[k] * scale) / 2. + (p[k] - lo[k]) * scale)
    };
    let mut body: Vec<u8> = b"0.6 w 1 J\n".to_vec();
    for pass in [false, true] {
        body.extend(if pass {
            &b"0.3 w 0.45 G [4 3] 0 d\n"[..]
        } else {
            &b"0 G [] 0 d\n"[..]
        });
        for (_, l) in lines.iter().filter(|(hidden, _)| *hidden == pass) {
            let (a, b) = (at([l[0], l[1]]), at([l[2], l[3]]));
            body.extend(format!("{:.2} {:.2} m {:.2} {:.2} l\n", a[0], a[1], b[0], b[1]).bytes());
        }
        body.extend(b"S\n");
    }
    body.extend(b"0 g\n");
    for (p, h, text) in &texts {
        let p = at(*p);
        body.extend(
            format!(
                "BT /F1 {:.2} Tf {:.2} {:.2} Td (",
                (h * scale).max(1.),
                p[0],
                p[1]
            )
            .bytes(),
        );
        for c in text.chars() {
            match c {
                '(' | ')' | '\\' => body.extend([b'\\', c as u8]),
                ' '..='~' => body.push(c as u8),
                // Latin-1 letters and signs such as the degree and multiplication marks.
                '\u{a0}'..='\u{ff}' => body.push(c as u32 as u8),
                _ => body.push(b'?'),
            }
        }
        body.extend(b") Tj ET\n");
    }
    let objects: [Vec<u8>; 5] = [
        b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec(),
        format!(
            "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {} {}] /Contents 4 0 R /Resources << /Font << /F1 5 0 R >> >> >>",
            page[0], page[1]
        )
        .into_bytes(),
        [
            format!("<< /Length {} >>\nstream\n", body.len()).into_bytes(),
            body,
            b"endstream".to_vec(),
        ]
        .concat(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>".to_vec(),
    ];
    let mut out = b"%PDF-1.4\n".to_vec();
    let mut offsets = vec![];
    for (k, object) in objects.iter().enumerate() {
        offsets.push(out.len());
        out.extend(format!("{} 0 obj\n", k + 1).bytes());
        out.extend(object);
        out.extend(b"\nendobj\n");
    }
    let xref = out.len();
    out.extend(format!("xref\n0 {}\n0000000000 65535 f \n", objects.len() + 1).bytes());
    for o in offsets {
        out.extend(format!("{o:010} 00000 n \n").bytes());
    }
    out.extend(
        format!(
            "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n",
            objects.len() + 1
        )
        .bytes(),
    );
    out
}
#[cfg(test)]
mod tests {
    #[test]
    fn pdf_sheet_is_a_valid_single_page_with_every_line_and_label() {
        let mut sheet = super::Sheet(String::from("0\nSECTION\n2\nENTITIES\n"));
        sheet.line("VISIBLE", 7, [0., 0.], [100., 0.]);
        sheet.line("VISIBLE", 7, [100., 0.], [100., 50.]);
        sheet.line("HIDDEN", 8, [0., 0.], [100., 50.]);
        sheet.text(
            "NOTES",
            4,
            [10., 60.],
            5.,
            "FRONT (2 x 4) 90\u{b0} \u{2300}",
        );
        let bytes = super::pdf(&sheet.0);
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.starts_with("%PDF-1.4\n") && text.ends_with("%%EOF\n"));
        assert_eq!(text.matches(" l\n").count(), 3);
        assert!(text.contains("[4 3] 0 d") && text.contains("(FRONT \\(2 x 4\\) 90"));
        assert!(bytes.windows(3).any(|w| w == [b'0', 0xb0, b' ']) && text.contains("?) Tj"));
        // Every cross-reference entry points at its object, and startxref at the table.
        let find = |needle: &str| {
            bytes
                .windows(needle.len())
                .position(|w| w == needle.as_bytes())
                .unwrap()
        };
        let table = find("xref\n0 6\n");
        let start: usize = text[text.rfind("startxref\n").unwrap() + 10..]
            .lines()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert_eq!(start, table);
        for k in 1..=5 {
            let entry = table + 9 + 20 * k;
            let offset: usize = text_at(&bytes, entry, 10).parse().unwrap();
            assert!(bytes[offset..].starts_with(format!("{k} 0 obj\n").as_bytes()));
        }
        // The page keeps the drawing inside its margins.
        let x: Vec<f64> = text
            .lines()
            .filter(|l| l.ends_with(" l"))
            .flat_map(|l| {
                l.split(' ')
                    .take(1)
                    .map(|v| v.parse::<f64>().unwrap())
                    .collect::<Vec<_>>()
            })
            .collect();
        assert!(x.iter().all(|v| (35.9..=1154.7).contains(v)));
        assert!(super::pdf("").starts_with(b"%PDF"));
    }
    fn text_at(bytes: &[u8], at: usize, len: usize) -> String {
        String::from_utf8(bytes[at..at + len].to_vec()).unwrap()
    }
    #[test]
    fn hatching_leaves_the_inner_loop_empty() {
        let mut lines = vec![];
        for (a, b) in [(0., 10.), (3., 7.)] {
            let rect = [[a, a], [b, a], [b, b], [a, b]];
            for i in 0..4 {
                lines.push([rect[i], rect[(i + 1) % 4]])
            }
        }
        let mut diagonal = vec![];
        super::hatch(&lines, 1., |a, b| {
            if a[0] == a[1] {
                diagonal.push((a[0], b[0]))
            }
        });
        assert_eq!(diagonal, vec![(0., 3.), (7., 10.)]);
    }
    #[test]
    fn drawing_links_are_relative_and_preserve_settings() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("sheet.rcadd");
        let source = dir.path().join("housing.rcadm");
        let settings = super::Options {
            hidden: true,
            section: Some((1, 0.65)),
            detail: false,
        };
        let text = settings.link(&path, &source, 2.7).unwrap();
        std::fs::write(&path, &text).unwrap();
        assert_eq!(
            super::Options::read(&path).unwrap(),
            (source, settings, 2.7)
        );
        for bad in ["../outside.rcadm", "side.rcadd", "C:\\\\bad.rcadm"] {
            std::fs::write(&path, text.replace("housing.rcadm", bad)).unwrap();
            assert!(super::Options::read(&path).is_err());
        }
    }
    #[test]
    fn clip_partial_edge_and_depth_crossing() {
        let pts = [[0., 0., 0.], [10., 0., 0.], [0., 10., 0.]];
        let tree = super::Occluders::build(&pts, &mut [[0, 1, 2]; 14]);
        for (a, b, expected) in [
            (
                [-2., 2., -1.],
                [10., 2., -1.],
                vec![(0., 1. / 6.), (5. / 6., 1.)],
            ),
            ([1., 1., -2.], [5., 1., 2.], vec![(0.5, 1.)]),
            ([0., 0., 0.], [10., 0., 0.], vec![(0., 1.)]),
        ] {
            let mut spans = vec![];
            tree.hidden(&pts, a, b, 1e-8, &mut spans);
            let mut visible = vec![];
            super::split_edge(spans, |u, v, hidden| {
                if !hidden {
                    visible.push((u, v))
                }
            });
            assert_eq!(visible.len(), expected.len());
            for ((u, v), (x, y)) in visible.into_iter().zip(expected) {
                assert!((u - x).abs() < 1e-6 && (v - y).abs() < 1e-6);
            }
        }
    }
    #[test]
    fn sheet_has_four_views_of_a_block() {
        let mut tri = crate::model::TriMesh::default();
        for x in [0., 60.] {
            for y in [0., 40.] {
                for z in [0., 20.] {
                    tri.points.push([x, y, z]);
                }
            }
        }
        // Outward-facing cube faces: index = x*4 + y*2 + z.
        for q in [
            [0, 1, 3, 2],
            [4, 6, 7, 5],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
            [1, 5, 7, 3],
        ] {
            tri.tris.push([q[0], q[1], q[2]]);
            tri.tris.push([q[0], q[2], q[3]]);
        }
        assert!((tri.volume() - 48000.).abs() < 1e-6);
        let text = super::dxf(
            &tri,
            "block",
            7.85,
            "Steel",
            super::Options {
                hidden: true,
                section: None,
                detail: false,
            },
        );
        let section = super::dxf(
            &tri,
            "block",
            7.85,
            "Steel",
            super::Options {
                hidden: false,
                section: Some((2, 0.25)),
                detail: false,
            },
        );
        assert!(
            section.contains("A-A  Z=5 MM")
                && section.contains("\nHATCH\n")
                && section.contains("\nCUT\n")
        );
        let clean = super::dxf(&tri, "block", 7.85, "Steel", Default::default());
        assert!(text.contains("\nHIDDEN\n") && !clean.contains("\nHIDDEN\n"));
        assert_eq!(clean.matches("\nVISIBLE\n").count(), 21);
        // 12 edges per view, fewer where edges project to points; plus dimensions and borders.
        let lines = text.matches("\nLINE\n").count();
        assert!(lines >= 4 * 8 + 9 + 8, "{lines}");
        for word in [
            "FRONT",
            "TOP",
            "RIGHT",
            "ISOMETRIC",
            "PART: block",
            "\n60\n",
            "\n40\n",
            "\n20\n",
        ] {
            assert!(text.contains(word), "{word}");
        }
        assert!(text.ends_with("0\nEOF\n"));
    }
}
