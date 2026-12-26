//! Drawing sheet: front, top, right and isometric views with overall dimensions and a title
//! block, written as plain DXF lines and text that RCAD Viewer (or any DXF program) opens.

use crate::model::TriMesh;

use serde_json::{Value, json};
use std::path::{Path, PathBuf};

/// A view added below the standard four, looking along `dir` toward the part.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtraView {
    pub label: String,
    pub dir: [f64; 3],
}

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub enum Kind {
    /// Distance from `from` to `to`.
    #[default]
    Linear,
    /// `from` is the centre, `to` a point on the circle.
    Radius,
    /// Same points as Radius, drawn through the centre and reading twice the distance.
    Diameter,
    /// The angle at `vertex` between the rays toward `from` and `to`.
    Angle,
}
impl Kind {
    fn name(self) -> &'static str {
        ["linear", "radius", "diameter", "angle"][self as usize]
    }
}

/// A dimension drawn in one view of the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct Dimension {
    pub kind: Kind,
    pub vertex: Option<[f64; 3]>,
    /// FRONT, TOP, RIGHT, ISOMETRIC or the label of an extra view.
    pub view: String,
    pub from: [f64; 3],
    pub to: [f64; 3],
    /// How far the dimension line sits from the points, in sheet mm; the sign picks the side.
    pub offset: Option<f64>,
}

/// A line of text at a place on the sheet, measured from the front view's lower left corner.
#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    pub at: [f64; 2],
    pub text: String,
}

#[derive(Default, Clone, Debug, PartialEq)]
pub struct Options {
    pub hidden: bool,
    pub section: Option<(usize, f64)>,
    pub detail: bool,
    /// Sheet scale: 2 is 2:1, 0.5 is 1:2. Zero means 1:1.
    pub scale: f64,
    pub views: Vec<ExtraView>,
    pub dimensions: Vec<Dimension>,
    pub notes: Vec<Note>,
}

/// Where a named view looks from. The up direction is always toward +Z, as in the standard views.
fn named_direction(name: &str) -> Option<[f64; 3]> {
    Some(match name.to_ascii_lowercase().as_str() {
        "front" => [0., -1., 0.],
        "back" => [0., 1., 0.],
        "left" => [-1., 0., 0.],
        "right" => [1., 0., 0.],
        "top" => [0., 0., 1.],
        "bottom" => [0., 0., -1.],
        _ => return None,
    })
}

/// Screen right and up for a view looking toward the camera along `dir`.
fn frame_of(dir: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let unit = |v: [f64; 3]| {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        v.map(|x| x / n)
    };
    let dir = unit(dir);
    let side = cross([0., 0., 1.], dir);
    let right = if side.iter().map(|x| x * x).sum::<f64>() < 1e-12 {
        [1., 0., 0.]
    } else {
        unit(side)
    };
    (right, cross(dir, right))
}

impl Options {
    pub fn json(&self) -> Value {
        let mut v = json!({"show_hidden":self.hidden,"section":self.section.map(|(k,t)|json!({"axis":(["x","y","z"][k]),"fraction":t})),"detail":self.detail});
        if self.scale > 0. {
            v["scale"] = json!(self.scale);
        }
        if !self.views.is_empty() {
            v["views"] = self
                .views
                .iter()
                .map(|e| json!({"direction": e.dir, "label": e.label}))
                .collect();
        }
        // Window edits can leave a dimension on a view that was removed, or a blank note;
        // those are not saved, so a saved sheet always reads back.
        let known = |d: &&Dimension| {
            ["FRONT", "TOP", "RIGHT", "ISOMETRIC"].contains(&d.view.as_str())
                || self.views.iter().any(|e| e.label == d.view)
        };
        if self.dimensions.iter().any(|d| known(&d)) {
            v["dimensions"] = self
                .dimensions
                .iter()
                .filter(known)
                .map(|d| json!({"type": d.kind.name(), "view": d.view, "from": d.from, "to": d.to, "vertex": d.vertex, "offset": d.offset}))
                .collect();
        }
        if self.notes.iter().any(|n| !n.text.trim().is_empty()) {
            v["notes"] = self
                .notes
                .iter()
                .filter(|n| !n.text.trim().is_empty())
                .map(|n| json!({"x": n.at[0], "y": n.at[1], "text": n.text}))
                .collect();
        }
        v
    }
    pub fn update(mut self, args: &Value) -> Result<Self, String> {
        let point3 = |v: &Value, what: &str| -> Result<[f64; 3], String> {
            let list = v
                .as_array()
                .filter(|a| a.len() == 3)
                .ok_or(format!("{what} must be [x, y, z]."))?;
            let mut out = [0.; 3];
            for (o, x) in out.iter_mut().zip(list) {
                *o = x
                    .as_f64()
                    .filter(|x| x.abs() < 1e7)
                    .ok_or(format!("{what} must be finite numbers."))?;
            }
            Ok(out)
        };
        let words = |s: &str, what: &str| -> Result<String, String> {
            let s = s.trim();
            if s.is_empty() || s.len() > 120 || s.chars().any(char::is_control) {
                return Err(format!("{what} must be 1 to 120 printable characters."));
            }
            Ok(s.to_string())
        };
        if let Some(v) = args.get("scale") {
            self.scale = if v.is_null() {
                0.
            } else {
                v.as_f64()
                    .filter(|x| (0.01..=100.).contains(x))
                    .ok_or("scale must be between 0.01 and 100 (2 is 2:1, 0.5 is 1:2).")?
            };
        }
        if let Some(v) = args.get("views") {
            let list = v.as_array().ok_or("views must be a list.")?;
            if list.len() > 8 {
                return Err("At most 8 extra views.".into());
            }
            self.views = list
                .iter()
                .map(|e| {
                    let named = e["view"].as_str();
                    let dir = match (named, e.get("direction")) {
                        (Some(name), None) => named_direction(name).ok_or(
                            "view must be front, back, left, right, top or bottom.".to_string(),
                        )?,
                        (None, Some(d)) => point3(d, "direction")?,
                        _ => return Err("A view needs either view or direction.".to_string()),
                    };
                    if dir.iter().map(|x| x * x).sum::<f64>() < 1e-12 {
                        return Err("A view direction cannot be zero.".to_string());
                    }
                    let label = match e["label"].as_str() {
                        Some(l) => words(l, "label")?,
                        None => named.map_or("AUXILIARY".into(), str::to_uppercase),
                    };
                    Ok(ExtraView {
                        label: label.to_uppercase(),
                        dir,
                    })
                })
                .collect::<Result<_, String>>()?;
        }
        if let Some(v) = args.get("dimensions") {
            let list = v.as_array().ok_or("dimensions must be a list.")?;
            if list.len() > 32 {
                return Err("At most 32 dimensions.".into());
            }
            let known = |name: &str| {
                ["FRONT", "TOP", "RIGHT", "ISOMETRIC"].contains(&name)
                    || self.views.iter().any(|e| e.label == name)
            };
            let dims = list
                .iter()
                .map(|d| {
                    let view = words(
                        d["view"].as_str().ok_or("A dimension needs a view.")?,
                        "view",
                    )?
                    .to_uppercase();
                    let view = if view == "ISO" {
                        "ISOMETRIC".into()
                    } else {
                        view
                    };
                    if !known(&view) {
                        return Err(format!("{view} is not a view of this sheet."));
                    }
                    let offset = match d.get("offset") {
                        None | Some(Value::Null) => None,
                        Some(o) => Some(
                            o.as_f64()
                                .filter(|x| x.abs() < 1e5)
                                .ok_or("offset must be a number.")?,
                        ),
                    };
                    let kind = match d.get("type").map(|k| k.as_str()) {
                        None | Some(Some("linear")) => Kind::Linear,
                        Some(Some("radius")) => Kind::Radius,
                        Some(Some("diameter")) => Kind::Diameter,
                        Some(Some("angle")) => Kind::Angle,
                        _ => return Err("type must be linear, radius, diameter or angle.".into()),
                    };
                    let vertex = match (kind, d.get("vertex")) {
                        (Kind::Angle, Some(v)) if !v.is_null() => Some(point3(v, "vertex")?),
                        (Kind::Angle, _) => return Err("An angle needs a vertex.".into()),
                        (_, None | Some(Value::Null)) => None,
                        _ => return Err("Only an angle takes a vertex.".into()),
                    };
                    Ok(Dimension {
                        kind,
                        vertex,
                        view,
                        from: point3(&d["from"], "from")?,
                        to: point3(&d["to"], "to")?,
                        offset,
                    })
                })
                .collect::<Result<Vec<_>, String>>()?;
            self.dimensions = dims;
        }
        if let Some(v) = args.get("notes") {
            let list = v.as_array().ok_or("notes must be a list.")?;
            if list.len() > 32 {
                return Err("At most 32 notes.".into());
            }
            self.notes = list
                .iter()
                .map(|n| {
                    let num = |k: &str| {
                        n[k].as_f64()
                            .filter(|x| x.abs() < 1e5)
                            .ok_or(format!("A note needs a number {k}."))
                    };
                    Ok(Note {
                        at: [num("x")?, num("y")?],
                        text: words(n["text"].as_str().ok_or("A note needs text.")?, "text")?,
                    })
                })
                .collect::<Result<_, String>>()?;
        }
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
    pub fn link(&self, path: &Path, source: &Path, density: f64) -> Result<String, String> {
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
    build(tri, name, density, material, options).0
}

/// Right, up, corner, scale and sheet position of one view.
type Frame = (String, [f64; 3], [f64; 3], [f64; 2], f64, [f64; 2]);

/// A place on a view that a dimension can be picked from.
pub struct Snap {
    pub view: String,
    pub at: [f64; 2],
    pub model: [f64; 3],
}

/// The sheet as screen-drawable lines and labels, plus everything that can be clicked.
#[derive(Default)]
pub struct Preview {
    pub lines: Vec<(String, [f64; 4])>,
    pub texts: Vec<([f64; 2], f64, String)>,
    pub snaps: Vec<Snap>,
}

pub fn preview(
    tri: &TriMesh,
    name: &str,
    density: f64,
    material: &str,
    options: Options,
) -> Preview {
    let (text, frames) = build(tri, name, density, material, options);
    let mut out = Preview::default();
    let rows: Vec<&str> = text.lines().collect();
    let (mut kind, mut layer, mut n, mut label) = ("", "", [0f64; 5], "");
    // A trailing group 0 flushes the last entity.
    for pair in rows.chunks_exact(2).chain([&["0", "EOF"][..]]) {
        match pair[0] {
            "0" => {
                match kind {
                    "LINE" => out
                        .lines
                        .push((layer.to_string(), [n[0], n[1], n[2], n[3]])),
                    "TEXT" => out.texts.push(([n[0], n[1]], n[4], label.to_string())),
                    _ => {}
                }
                (kind, n) = (pair[1], [0.; 5]);
            }
            "8" => layer = pair[1],
            "1" => label = pair[1],
            code => {
                if let Some(i) = ["10", "20", "11", "21", "40"]
                    .iter()
                    .position(|c| *c == code)
                {
                    n[i] = pair[1].parse().unwrap_or(0.);
                }
            }
        }
    }
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cylinders = crate::model::cylinders(tri);
    for (view, right, up, corner, f, at) in &frames {
        if view.starts_with("DETAIL") {
            continue;
        }
        let dir = [
            right[1] * up[2] - right[2] * up[1],
            right[2] * up[0] - right[0] * up[2],
            right[0] * up[1] - right[1] * up[0],
        ];
        // Corners of the drawn edges, and the centres of circles seen face on.
        let points = tri.feature_edges(Some(dir)).into_iter().flatten().chain(
            cylinders
                .iter()
                .filter(|c| dot(c.axis, dir).abs() > 0.999 * dot(dir, dir).sqrt())
                .map(|c| c.point),
        );
        out.snaps.extend(points.map(|p| Snap {
            view: view.clone(),
            at: [
                (dot(p, *right) - corner[0]) * f + at[0],
                (dot(p, *up) - corner[1]) * f + at[1],
            ],
            model: p,
        }));
    }
    out
}

/// Collects clicked points until they make a dimension of the chosen kind.
#[derive(Default)]
pub struct Picker {
    pub kind: Kind,
    pub view: String,
    pub points: Vec<[f64; 3]>,
}
impl Picker {
    pub fn prompt(&self) -> &'static str {
        match (self.kind, self.points.len()) {
            (Kind::Linear, 0) => "Click the first point",
            (Kind::Linear, _) => "Click the second point",
            (Kind::Radius | Kind::Diameter, 0) => "Click the circle's centre",
            (Kind::Radius | Kind::Diameter, _) => "Click a point on the circle",
            (Kind::Angle, 0) => "Click the vertex",
            (Kind::Angle, 1) => "Click a point on the first side",
            (Kind::Angle, _) => "Click a point on the second side",
        }
    }
    /// A click on another view starts again there.
    pub fn click(&mut self, snap: &Snap) -> Option<Dimension> {
        if snap.view != self.view {
            self.points.clear();
            self.view = snap.view.clone();
        }
        self.points.push(snap.model);
        let need = if self.kind == Kind::Angle { 3 } else { 2 };
        if self.points.len() < need {
            return None;
        }
        let p = std::mem::take(&mut self.points);
        // Extra views are dimensioned by their whole label.
        Some(Dimension {
            kind: self.kind,
            vertex: (need == 3).then(|| p[0]),
            view: self.view.clone(),
            from: p[need - 2],
            to: p[need - 1],
            offset: None,
        })
    }
}

fn build(
    tri: &TriMesh,
    name: &str,
    density: f64,
    material: &str,
    options: Options,
) -> (String, Vec<Frame>) {
    let show_hidden = options.hidden;
    let Some((lo, hi)) = tri.bounds() else {
        return (String::new(), vec![]);
    };
    let size: [f64; 3] = std::array::from_fn(|i| hi[i] - lo[i]);
    let sc = if options.scale > 0. {
        options.scale
    } else {
        1.
    };
    let sz = size.map(|s| s * sc);
    let big = size.iter().cloned().fold(1., f64::max);
    let bigs = big * sc;
    let (gap, h) = (bigs * 0.35 + 10., bigs * 0.035 + 1.);
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let s6 = 1. / 6f64.sqrt();
    // View direction toward the camera, screen right, screen up, sheet position, label.
    let mut views: Vec<([f64; 3], [f64; 3], [f64; 3], [f64; 2], String, f64)> = vec![
        (
            [0., -1., 0.],
            [1., 0., 0.],
            [0., 0., 1.],
            [0., 0.],
            "FRONT".into(),
            1.,
        ),
        (
            [0., 0., 1.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., sz[2] + gap],
            "TOP".into(),
            1.,
        ),
        (
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [sz[0] + gap, 0.],
            "RIGHT".into(),
            1.,
        ),
        (
            [-1., -1., 1.],
            [s2, -s2, 0.],
            [s6, s6, 2. * s6],
            [sz[0] + gap, sz[2] + gap],
            "ISOMETRIC".into(),
            1.,
        ),
    ];
    if options.detail {
        // An enlarged copy of the front view, marked by a circle there.
        views.push((
            [0., -1., 0.],
            [1., 0., 0.],
            [0., 0., 1.],
            [0., 2. * (sz[2] + gap) + sz[1] + gap],
            "DETAIL A  2:1".into(),
            2.,
        ));
    }
    // Extra views sit in a row under the front view, tops level, left to right.
    let corners: Vec<[f64; 3]> = (0..8)
        .map(|i| std::array::from_fn(|k| if i >> k & 1 == 0 { lo[k] } else { hi[k] }))
        .collect();
    let mut low = 0f64;
    let mut cursor = 0.;
    let top_of_row = -(3.5 * h + gap * 0.5);
    for extra in &options.views {
        let (right, up) = frame_of(extra.dir);
        let proj = |axis: [f64; 3]| {
            let v: Vec<f64> = corners
                .iter()
                .map(|c| c[0] * axis[0] + c[1] * axis[1] + c[2] * axis[2])
                .collect();
            v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min)
        };
        let (width, height) = (proj(right) * sc, proj(up) * sc);
        let at = [cursor, top_of_row - height];
        cursor += width + gap;
        low = low.min(at[1] - 3.5 * h);
        views.push((extra.dir, right, up, at, extra.label.clone(), 1.));
    }
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut sheet = Sheet(String::from("0\nSECTION\n2\nENTITIES\n"));
    let mut extent = [0f64, 0.];
    // Right, up, corner, scale and sheet position of each view, for the dimensions.
    let mut frames: Vec<Frame> = vec![];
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
        frames.push((label.clone(), right, up, corner, scale * sc, at));
        let place = |p: [f64; 3]| {
            [
                (flat(p)[0] - corner[0]) * scale * sc + at[0],
                (flat(p)[1] - corner[1]) * scale * sc + at[1],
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
        sheet.text("NOTES", 4, [at[0], at[1] - 2.2 * h], h * 0.8, &label);
    }
    if options.detail {
        // Mark the enlarged region with a circle in the front view.
        let centre = [sz[0] / 2., sz[2] / 2.];
        let radius = sz[0].min(sz[2]) / 4.;
        sheet.circle("NOTES", 1, centre, radius);
        sheet.text("NOTES", 1, [centre[0] + radius, centre[1] + radius], h, "A");
    }
    // Overall dimensions: width and height on the front view, depth on the top view.
    let mut dim = |a: [f64; 2], b: [f64; 2], off: [f64; 2], value: f64| {
        dimension(&mut sheet, h, a, b, off, &trim(value))
    };
    let far = gap * 0.45;
    dim([0., sz[2]], [sz[0], sz[2]], [0., far], size[0]);
    dim([0., 0.], [0., sz[2]], [-far, 0.], size[2]);
    dim(
        [0., sz[2] + gap],
        [0., sz[2] + gap + sz[1]],
        [-far, 0.],
        size[1],
    );
    // Dimensions the user placed, measured along the view as drawn.
    for d in &options.dimensions {
        let Some((_, right, up, corner, f, at)) = frames
            .iter()
            .find(|(l, ..)| *l == d.view || l.starts_with(&format!("{} ", d.view)))
        else {
            continue;
        };
        let on_sheet = |p: [f64; 3]| {
            [
                (dot(p, *right) - corner[0]) * f + at[0],
                (dot(p, *up) - corner[1]) * f + at[1],
            ]
        };
        let (a, b) = (on_sheet(d.from), on_sheet(d.to));
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        let mut reach = |q: [f64; 2]| extent = [extent[0].max(q[0]), extent[1].max(q[1])];
        match d.kind {
            Kind::Linear => {
                let delta = [
                    d.to[0] - d.from[0],
                    d.to[1] - d.from[1],
                    d.to[2] - d.from[2],
                ];
                let measured = dot(delta, *right).hypot(dot(delta, *up));
                if length < 1e-6 {
                    continue;
                }
                let side = d.offset.unwrap_or(far);
                let off = [-dy / length * side, dx / length * side];
                dimension(&mut sheet, h, a, b, off, &trim(measured));
                for q in [a, b] {
                    reach([q[0] + off[0], q[1] + off[1]]);
                }
            }
            Kind::Radius | Kind::Diameter => {
                // a is the centre, b a point on the circle.
                if length < 1e-6 {
                    continue;
                }
                let (value, tag) = if d.kind == Kind::Radius {
                    (length / f, "R ")
                } else {
                    (2. * length / f, "DIA ")
                };
                let start = if d.kind == Kind::Radius {
                    a
                } else {
                    [a[0] - dx, a[1] - dy]
                };
                sheet.line("DIMENSIONS", 3, start, b);
                // A short tail past the circle carries the text.
                let tail = [b[0] + dx / length * h * 2., b[1] + dy / length * h * 2.];
                sheet.line("DIMENSIONS", 3, b, tail);
                sheet.text(
                    "DIMENSIONS",
                    3,
                    [tail[0], tail[1] + h * 0.3],
                    h,
                    &format!("{tag}{}", trim(value)),
                );
                reach(tail);
                reach([tail[0] + h * 0.7 * 8., tail[1] + h]);
            }
            Kind::Angle => {
                let v = on_sheet(d.vertex.unwrap());
                let (u, w) = ([a[0] - v[0], a[1] - v[1]], [b[0] - v[0], b[1] - v[1]]);
                let (lu, lw) = (u[0].hypot(u[1]), w[0].hypot(w[1]));
                if lu < 1e-6 || lw < 1e-6 {
                    continue;
                }
                let (a0, a1) = (u[1].atan2(u[0]), w[1].atan2(w[0]));
                let mut sweep = a1 - a0;
                while sweep > std::f64::consts::PI {
                    sweep -= std::f64::consts::TAU;
                }
                while sweep < -std::f64::consts::PI {
                    sweep += std::f64::consts::TAU;
                }
                if sweep.abs() < 1e-6 {
                    continue;
                }
                let r = d.offset.map_or(lu.min(lw) * 0.6, f64::abs).max(h);
                sheet.line(
                    "DIMENSIONS",
                    3,
                    v,
                    [v[0] + u[0] / lu * r * 1.2, v[1] + u[1] / lu * r * 1.2],
                );
                sheet.line(
                    "DIMENSIONS",
                    3,
                    v,
                    [v[0] + w[0] / lw * r * 1.2, v[1] + w[1] / lw * r * 1.2],
                );
                let at = |t: f64| {
                    let g = a0 + sweep * t;
                    [v[0] + r * g.cos(), v[1] + r * g.sin()]
                };
                for i in 0..16 {
                    sheet.line(
                        "DIMENSIONS",
                        3,
                        at(i as f64 / 16.),
                        at((i + 1) as f64 / 16.),
                    );
                }
                let m = at(0.5);
                sheet.text(
                    "DIMENSIONS",
                    3,
                    [m[0] + h * 0.3, m[1] + h * 0.3],
                    h,
                    &format!("{} DEG", trim(sweep.abs().to_degrees())),
                );
                reach([v[0] + r * 1.2, v[1] + r * 1.2]);
                reach([m[0] + h * 6., m[1] + h]);
            }
        }
    }
    for n in &options.notes {
        sheet.text("NOTES", 7, n.at, h * 0.9, &n.text);
        extent = [
            extent[0].max(n.at[0] + h * 0.6 * n.text.len() as f64),
            extent[1].max(n.at[1] + h),
        ];
        low = low.min(n.at[1] - h);
    }
    if let Some((k, t)) = options.section {
        let z = lo[k] + size[k] * t;
        let at = [extent[0] + gap, 0.];
        let (u, v) = [(1, 2), (0, 2), (0, 1)][k];
        let place = |p: [f64; 2]| [at[0] + (p[0] - lo[u]) * sc, (p[1] - lo[v]) * sc];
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
        extent[0] = at[0] + sz[u].max(h * label.len() as f64 * 0.6);
        extent[1] = extent[1].max(sz[v]);
        let (a, b) = match k {
            0 => ([sz[0] * t, 0.], [sz[0] * t, sz[2]]),
            1 => (
                [0., sz[2] + gap + sz[1] * t],
                [sz[0], sz[2] + gap + sz[1] * t],
            ),
            _ => ([0., sz[2] * t], [sz[0], sz[2] * t]),
        };
        sheet.line("CUT_PLANE", 1, a, b);
        for p in [a, b] {
            sheet.text("CUT_PLANE", 1, p, h * 0.7, "A")
        }
    }
    // Border and title block.
    let (lo2, hi2) = (
        [-gap, -gap.max(14. * h).max(gap * 0.5 - low)],
        [(extent[0] + gap).max(30. * h), extent[1] + gap],
    );
    sheet.rect("BORDER", 8, lo2, hi2);
    let block = [hi2[0] - h * 26., lo2[1]];
    sheet.rect("BORDER", 8, block, [hi2[0], lo2[1] + h * 9.]);
    let volume = tri.volume().abs();
    for (i, line) in [
        format!("PART: {name}"),
        format!("SCALE {}    UNITS: MM    THIRD ANGLE", scale_text(sc)),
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
    (sheet.0 + "0\nENDSEC\n0\nEOF\n", frames)
}

/// A dimension line between two sheet points, pushed out by `off`, with its extension lines.
fn dimension(sheet: &mut Sheet, h: f64, a: [f64; 2], b: [f64; 2], off: [f64; 2], text: &str) {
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
        text,
    );
}

/// 1:1, 2:1 or 1:2 for the title block.
fn scale_text(sc: f64) -> String {
    if (sc - 1.).abs() < 1e-9 {
        "1:1".into()
    } else if sc > 1. {
        format!("{}:1", trim(sc))
    } else {
        format!("1:{}", trim(1. / sc))
    }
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
            ..Default::default()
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
                ..Default::default()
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
                ..Default::default()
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

    /// A 60 x 40 x 20 block, as a closed triangle mesh.
    fn block() -> crate::model::TriMesh {
        let mut tri = crate::model::TriMesh::default();
        for x in [0., 60.] {
            for y in [0., 40.] {
                for z in [0., 20.] {
                    tri.points.push([x, y, z]);
                }
            }
        }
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
        tri
    }

    /// The entities of a sheet: kind (LINE or TEXT), layer, and the numbers and text on it.
    fn entities(dxf: &str) -> Vec<(String, String, Vec<(i32, String)>)> {
        let rows: Vec<&str> = dxf.lines().collect();
        let mut out: Vec<(String, String, Vec<(i32, String)>)> = vec![];
        for pair in rows.chunks(2) {
            let [code, value] = pair else { continue };
            let code: i32 = code.trim().parse().unwrap_or(-1);
            match code {
                0 if matches!(value.trim(), "LINE" | "TEXT") => {
                    out.push((value.trim().into(), String::new(), vec![]))
                }
                0 => out.push((String::new(), String::new(), vec![])),
                8 => out.last_mut().unwrap().1 = value.trim().into(),
                c => out.last_mut().unwrap().2.push((c, value.trim().into())),
            }
        }
        out
    }
    fn lines_on<'a>(dxf: &'a str, layer: &str) -> Vec<[f64; 4]> {
        let get = |e: &[(i32, String)], c: i32| {
            e.iter()
                .find(|x| x.0 == c)
                .unwrap()
                .1
                .parse::<f64>()
                .unwrap()
        };
        entities(dxf)
            .into_iter()
            .filter(|e| e.0 == "LINE" && e.1 == layer)
            .map(|e| [get(&e.2, 10), get(&e.2, 20), get(&e.2, 11), get(&e.2, 21)])
            .collect()
    }
    fn texts_on(dxf: &str, layer: &str) -> Vec<String> {
        entities(dxf)
            .into_iter()
            .filter(|e| e.0 == "TEXT" && e.1 == layer)
            .map(|e| e.2.iter().find(|x| x.0 == 1).unwrap().1.clone())
            .collect()
    }
    fn parse(json: serde_json::Value) -> super::Options {
        super::Options::default().update(&json).unwrap()
    }

    #[test]
    fn the_sheet_scale_scales_the_views_but_not_the_dimension_values() {
        let (one, two) = (
            super::dxf(&block(), "b", 7.85, "Steel", Default::default()),
            super::dxf(
                &block(),
                "b",
                7.85,
                "Steel",
                parse(serde_json::json!({"scale": 2})),
            ),
        );
        assert!(
            texts_on(&one, "NOTES")
                .iter()
                .any(|t| t.contains("SCALE 1:1"))
        );
        assert!(
            texts_on(&two, "NOTES")
                .iter()
                .any(|t| t.contains("SCALE 2:1"))
        );
        // The overall width dimension line is twice as long, and still reads 60.
        let width = |d: &str| {
            let l = lines_on(d, "DIMENSIONS")[0];
            (l[2] - l[0]).hypot(l[3] - l[1])
        };
        assert!((width(&one) - 60.).abs() < 1e-3 && (width(&two) - 120.).abs() < 1e-3);
        assert!(texts_on(&two, "DIMENSIONS").contains(&"60".to_string()));
        let half = super::dxf(
            &block(),
            "b",
            7.85,
            "Steel",
            parse(serde_json::json!({"scale": 0.5})),
        );
        assert!(
            texts_on(&half, "NOTES")
                .iter()
                .any(|t| t.contains("SCALE 1:2"))
        );
        assert!((width(&half) - 30.).abs() < 1e-3);
    }

    #[test]
    fn extra_views_sit_below_the_standard_ones_inside_the_border() {
        let plain = super::dxf(&block(), "b", 7.85, "Steel", Default::default());
        let options = parse(serde_json::json!({"views": [
            {"view": "back"}, {"view": "left"}, {"direction": [1, 1, 0], "label": "aux a"}
        ]}));
        let sheet = super::dxf(&block(), "b", 7.85, "Steel", options);
        let notes = texts_on(&sheet, "NOTES");
        for label in ["BACK", "LEFT", "AUX A"] {
            assert!(notes.contains(&label.to_string()), "{label}");
        }
        // Nothing of the standard sheet sits below the front view; the extras do.
        let below = |d: &str| {
            lines_on(d, "VISIBLE")
                .iter()
                .filter(|l| l[1] < -1. && l[3] < -1.)
                .count()
        };
        assert_eq!((below(&plain), below(&sheet) > 0), (0, true));
        // Every line stays inside the border, which grew to hold them.
        let border = lines_on(&sheet, "BORDER");
        let (lo, hi) = (
            border
                .iter()
                .fold([f64::MAX; 2], |m, l| [m[0].min(l[0]), m[1].min(l[1])]),
            border
                .iter()
                .fold([f64::MIN; 2], |m, l| [m[0].max(l[0]), m[1].max(l[1])]),
        );
        for layer in ["VISIBLE", "DIMENSIONS"] {
            for l in lines_on(&sheet, layer) {
                for (x, y) in [(l[0], l[1]), (l[2], l[3])] {
                    assert!(
                        x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1],
                        "{layer} {l:?} {lo:?} {hi:?}"
                    );
                }
            }
        }
        // The back view of a block is the same size as the front: 60 wide, 20 high.
        let back = lines_on(&sheet, "VISIBLE");
        let in_row: Vec<_> = back
            .iter()
            .filter(|l| l[1] < -1. && l[3] < -1. && l[0] < 61. && l[2] < 61.)
            .collect();
        let (w, hgt) = (
            in_row.iter().map(|l| l[0].max(l[2])).fold(0., f64::max)
                - in_row
                    .iter()
                    .map(|l| l[0].min(l[2]))
                    .fold(f64::MAX, f64::min),
            in_row
                .iter()
                .map(|l| l[1].max(l[3]))
                .fold(f64::MIN, f64::max)
                - in_row
                    .iter()
                    .map(|l| l[1].min(l[3]))
                    .fold(f64::MAX, f64::min),
        );
        assert!(
            (w - 60.).abs() < 1e-3 && (hgt - 20.).abs() < 1e-3,
            "{w} x {hgt}"
        );
    }

    #[test]
    fn user_dimensions_and_notes_are_drawn_where_asked() {
        let plain = super::dxf(&block(), "b", 7.85, "Steel", Default::default());
        let options = parse(serde_json::json!({
            "dimensions": [
                {"view": "front", "from": [10, 0, 0], "to": [40, 0, 0]},
                {"view": "top", "from": [0, 5, 0], "to": [0, 30, 0], "offset": -12}
            ],
            "notes": [{"x": 5, "y": -20, "text": "BREAK ALL SHARP EDGES"}]
        }));
        let sheet = super::dxf(&block(), "b", 7.85, "Steel", options);
        let texts = texts_on(&sheet, "DIMENSIONS");
        assert!(
            texts.contains(&"30".to_string()) && texts.contains(&"25".to_string()),
            "{texts:?}"
        );
        // Each dimension adds a dimension line and two extension lines.
        assert_eq!(
            lines_on(&sheet, "DIMENSIONS").len(),
            lines_on(&plain, "DIMENSIONS").len() + 6
        );
        assert!(texts_on(&sheet, "NOTES").contains(&"BREAK ALL SHARP EDGES".to_string()));
        // The front dimension line runs along the 30 mm measured on the front view, off the part.
        let added = &lines_on(&sheet, "DIMENSIONS")[lines_on(&plain, "DIMENSIONS").len()];
        assert!((added[2] - added[0] - 30.).abs() < 1e-3 && added[1] == added[3]);
        // A dimension on a view that is not on the sheet is skipped, not an error.
        let missing = parse(
            serde_json::json!({"views": [{"view": "back"}], "dimensions": [{"view": "back", "from": [0,0,0], "to": [60,0,0]}]}),
        );
        let kept = super::Options {
            views: vec![],
            ..missing
        };
        let skipped = super::dxf(&block(), "b", 7.85, "Steel", kept);
        assert_eq!(
            lines_on(&skipped, "DIMENSIONS").len(),
            lines_on(&plain, "DIMENSIONS").len()
        );
    }

    #[test]
    fn drawing_extras_are_validated_and_survive_a_save() {
        let options = parse(serde_json::json!({
            "scale": 2, "show_hidden": true,
            "views": [{"view": "bottom"}, {"direction": [0, 1, 1], "label": "iso b"}],
            "dimensions": [{"view": "iso", "from": [0, 0, 0], "to": [1, 2, 3]}, {"view": "iso b", "from": [0,0,0], "to": [5,0,0], "offset": 3}],
            "notes": [{"x": 1, "y": 2, "text": "NOTE"}]
        }));
        assert_eq!(options.dimensions[0].view, "ISOMETRIC");
        let again = super::Options::default().update(&options.json()).unwrap();
        assert_eq!(again, options);
        let dir = tempfile::tempdir().unwrap();
        let (path, source) = (dir.path().join("s.rcadd"), dir.path().join("m.rcadm"));
        std::fs::write(&path, options.link(&path, &source, 7.85).unwrap()).unwrap();
        assert_eq!(
            super::Options::read(&path).unwrap(),
            (source, options, 7.85)
        );
        let bad = |json: serde_json::Value| super::Options::default().update(&json).is_err();
        assert!(bad(serde_json::json!({"scale": 0})) && bad(serde_json::json!({"scale": 1000})));
        assert!(bad(serde_json::json!({"views": [{"view": "up"}]})));
        assert!(bad(
            serde_json::json!({"views": [{"direction": [0, 0, 0]}]})
        ));
        assert!(bad(serde_json::json!({"views": [{}]})));
        assert!(bad(
            serde_json::json!({"views": (0..9).map(|_| serde_json::json!({"view": "back"})).collect::<Vec<_>>()})
        ));
        assert!(bad(
            serde_json::json!({"dimensions": [{"view": "back", "from": [0,0,0], "to": [1,0,0]}]})
        ));
        assert!(bad(
            serde_json::json!({"dimensions": [{"view": "front", "from": [0,0], "to": [1,0,0]}]})
        ));
        assert!(bad(
            serde_json::json!({"notes": [{"x": 1, "y": 1, "text": "bad\u{7}"}]})
        ));
        assert!(bad(
            serde_json::json!({"notes": [{"x": 1, "text": "no y"}]})
        ));
        // A null scale goes back to 1:1.
        assert_eq!(
            options_scale(
                &parse(serde_json::json!({"scale": 2}))
                    .update(&serde_json::json!({"scale": null}))
                    .unwrap()
            ),
            0.
        );
    }
    fn options_scale(o: &super::Options) -> f64 {
        o.scale
    }

    #[test]
    fn radius_diameter_and_angle_dimensions_read_the_true_values() {
        let plain = super::dxf(&block(), "b", 7.85, "Steel", Default::default());
        for scale in [1, 2] {
            let options = parse(serde_json::json!({"scale": scale, "dimensions": [
                {"type": "radius", "view": "front", "from": [30, 0, 10], "to": [40, 0, 10]},
                {"type": "diameter", "view": "front", "from": [30, 0, 10], "to": [30, 0, 17]},
                {"type": "angle", "view": "front", "vertex": [0, 0, 0], "from": [10, 0, 0], "to": [10, 0, 10]},
                {"type": "angle", "view": "top", "vertex": [0, 0, 0], "from": [10, 0, 0], "to": [-10, 0, 0], "offset": 8}
            ]}));
            let sheet = super::dxf(&block(), "b", 7.85, "Steel", options);
            let texts = texts_on(&sheet, "DIMENSIONS");
            for want in ["R 10", "DIA 14", "45 DEG", "180 DEG"] {
                assert!(
                    texts.contains(&want.to_string()),
                    "{want} in {texts:?} at scale {scale}"
                );
            }
            // The 45 degree arc: 16 segments and two rays; the diameter line runs through its centre.
            assert!(
                lines_on(&sheet, "DIMENSIONS").len()
                    >= lines_on(&plain, "DIMENSIONS").len() + 2 + 2 + 18 + 18
            );
        }
    }

    #[test]
    fn dimension_types_are_checked_and_survive_a_save() {
        let options = parse(serde_json::json!({"dimensions": [
            {"type": "angle", "view": "front", "vertex": [0, 0, 0], "from": [1, 0, 0], "to": [0, 0, 1]},
            {"type": "radius", "view": "top", "from": [0, 0, 0], "to": [5, 0, 0]}
        ]}));
        assert_eq!(
            super::Options::default().update(&options.json()).unwrap(),
            options
        );
        let bad = |json: serde_json::Value| super::Options::default().update(&json).is_err();
        let dim = |extra: serde_json::Value| {
            let mut d = serde_json::json!({"view": "front", "from": [0, 0, 0], "to": [1, 0, 0]});
            for (k, v) in extra.as_object().unwrap() {
                d[k] = v.clone();
            }
            serde_json::json!({"dimensions": [d]})
        };
        assert!(bad(dim(serde_json::json!({"type": "angle"}))));
        assert!(bad(dim(serde_json::json!({"type": "chord"}))));
        assert!(bad(dim(
            serde_json::json!({"type": "radius", "vertex": [0, 0, 0]})
        )));
        assert!(!bad(dim(
            serde_json::json!({"type": "angle", "vertex": [0, 0, 0]})
        )));
        // Points that coincide are skipped rather than drawing garbage.
        let same = parse(serde_json::json!({"dimensions": [
            {"type": "radius", "view": "front", "from": [1, 1, 1], "to": [1, 1, 1]},
            {"type": "angle", "view": "front", "vertex": [0, 0, 0], "from": [1, 0, 0], "to": [2, 0, 0]}
        ]}));
        let plain = super::dxf(&block(), "b", 7.85, "Steel", Default::default());
        let sheet = super::dxf(&block(), "b", 7.85, "Steel", same);
        assert_eq!(
            lines_on(&sheet, "DIMENSIONS").len(),
            lines_on(&plain, "DIMENSIONS").len()
        );
    }

    #[test]
    fn a_saved_sheet_drops_what_could_not_be_read_back() {
        let mut options = parse(serde_json::json!({
            "views": [{"view": "back"}],
            "dimensions": [{"view": "back", "from": [0, 0, 0], "to": [1, 0, 0]}, {"view": "front", "from": [0, 0, 0], "to": [2, 0, 0]}],
            "notes": [{"x": 0, "y": 0, "text": "KEEP"}]
        }));
        options.views.clear();
        options.notes.push(super::Note {
            at: [1., 1.],
            text: "  ".into(),
        });
        let read = super::Options::default().update(&options.json()).unwrap();
        assert_eq!((read.dimensions.len(), read.notes.len()), (1, 1));
        assert_eq!(read.dimensions[0].view, "FRONT");
    }

    #[test]
    fn clicking_preview_points_makes_dimensions_that_read_true() {
        for scale in [1, 2] {
            let mut options =
                parse(serde_json::json!({"scale": scale, "views": [{"view": "back"}]}));
            let view = super::preview(&block(), "b", 7.85, "Steel", options.clone());
            assert!(view.lines.len() > 20 && view.texts.iter().any(|t| t.2 == "FRONT"));
            let snap = |name: &str, x: f64, z: f64| {
                view.snaps
                    .iter()
                    .find(|s| s.view == name && s.model[0] == x && s.model[2] == z)
                    .unwrap()
            };
            let mut picker = super::Picker::default();
            // A click on another view starts over.
            assert!(picker.click(snap("BACK", 0., 0.)).is_none());
            assert!(picker.click(snap("FRONT", 0., 0.)).is_none());
            options
                .dimensions
                .push(picker.click(snap("FRONT", 60., 0.)).unwrap());
            picker.kind = super::Kind::Angle;
            for p in [(0., 0.), (60., 0.)] {
                assert!(picker.click(snap("BACK", p.0, p.1)).is_none());
            }
            options
                .dimensions
                .push(picker.click(snap("BACK", 0., 20.)).unwrap());
            let sheet = super::dxf(&block(), "b", 7.85, "Steel", options.clone());
            let texts = texts_on(&sheet, "DIMENSIONS");
            assert!(
                texts.contains(&"60".to_string()) && texts.contains(&"90 DEG".to_string()),
                "{texts:?}"
            );
            // Every snap sits on a drawn line of the sheet.
            let drawn = lines_on(&sheet, "VISIBLE");
            let at = snap("FRONT", 60., 20.).at;
            assert!(
                drawn
                    .iter()
                    .any(|l| (l[0] - at[0]).hypot(l[1] - at[1]) < 1e-3
                        || (l[2] - at[0]).hypot(l[3] - at[1]) < 1e-3)
            );
            assert_eq!(
                super::Options::default().update(&options.json()).unwrap(),
                options
            );
        }
    }
}
