//! Agent tools shared by the stdio MCP server (headless) and the desktop
//! control channel (`--control`), so an agent gets the same tools either way.
use crate::mesh::MeshStyle;
use crate::model::{self, Cache, Feature, Kind, Plane, Shape, TriMesh};
use crate::{Assembly, Comp};
use acadrust::render::View;
use acadrust::types::Vector3;
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Map, Value, json};
use std::path::{Component, Path, PathBuf};

/// Canvas size a headless session frames its camera for; previews keep its proportions.
pub const FRAME: (u32, u32) = (1600, 1000);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Background {
    Dark,
    Black,
    Gray,
    White,
}

impl Background {
    pub fn rgba(self) -> [f32; 4] {
        match self {
            Background::Dark => [33. / 255., 40. / 255., 48. / 255., 1.],
            Background::Black => [0., 0., 0., 1.],
            Background::Gray => [0.5, 0.5, 0.52, 1.],
            Background::White => [1., 1., 1., 1.],
        }
    }
    fn name(self) -> &'static str {
        ["dark", "black", "gray", "white"][self as usize]
    }
}

const AXES: [&str; 3] = ["x", "y", "z"];
const HOLE_TYPES: [&str; 5] = [
    "simple",
    "counterbore",
    "countersink",
    "tapped",
    "far_counterbore",
];
const ISO: [f64; 3] = [-1., -1., 1.];
const PRESETS: [(&str, [f64; 3]); 8] = [
    ("front", [0., -1., 0.]),
    ("back", [0., 1., 0.]),
    ("left", [-1., 0., 0.]),
    ("right", [1., 0., 0.]),
    ("top", [0., 0., 1.]),
    ("bottom", [0., 0., -1.]),
    ("iso", ISO),
    ("isometric", ISO),
];
const KINDS: [(&str, Kind); 30] = [
    ("variable_pattern", Kind::VariablePattern),
    ("insert_part", Kind::InsertPart),
    ("move_face", Kind::MoveFace),
    ("thicken", Kind::Thicken),
    ("heal", Kind::Heal),
    ("dome", Kind::Dome),
    ("sketch_pattern", Kind::SketchPattern),
    ("member", Kind::Member),
    ("sheet_metal", Kind::SheetMetal),
    ("weld", Kind::Weld),
    ("edge_flange", Kind::EdgeFlange),
    ("rib", Kind::Rib),
    ("body", Kind::Body),
    ("extrude", Kind::Extrude),
    ("revolve", Kind::Revolve),
    ("loft", Kind::Loft),
    ("sweep", Kind::Sweep),
    ("hole", Kind::Hole),
    ("chamfer", Kind::Chamfer),
    ("fillet", Kind::Fillet),
    ("linear_pattern", Kind::LinearPattern),
    ("circular_pattern", Kind::CircularPattern),
    ("table_pattern", Kind::TablePattern),
    ("curve_pattern", Kind::CurvePattern),
    ("fill_pattern", Kind::FillPattern),
    ("mirror", Kind::Mirror),
    ("scale", Kind::Scale),
    ("move", Kind::MoveBody),
    ("shell", Kind::Shell),
    ("draft", Kind::Draft),
];
const PLANES: [(&str, Plane); 3] = [
    ("front", Plane::Front),
    ("top", Plane::Top),
    ("right", Plane::Right),
];

fn kind_name(k: Kind) -> &'static str {
    KINDS.iter().find(|(_, x)| *x == k).map_or("", |(n, _)| n)
}
fn plane_name(p: Plane) -> &'static str {
    PLANES.iter().find(|(_, x)| *x == p).map_or("", |(n, _)| n)
}

// ------------------------------------------------------------------ session

/// One document and the camera: a part (feature list) or an assembly.
pub struct Model {
    pub features: Vec<Feature>,
    pub design: model::Design,
    pub drawing: crate::drawing::Options,
    pub cache: Cache,
    pub errors: Vec<Option<String>>,
    pub body: Option<model::Part>,
    pub tri: TriMesh,
    pub undo: Vec<model::Snapshot>,
    pub redo: Vec<model::Snapshot>,
    pub rollback: Option<usize>,
    pub assembly: Option<Assembly>,
    pub path: Option<PathBuf>,
    pub dirty: bool,
    pub density: f64,
    pub material: String,
    pub style: MeshStyle,
    pub view: View,
    pub background: Background,
    /// Canvas size the camera is framed for.
    pub size: (u32, u32),
    /// The document was replaced; the window should frame it.
    pub refit: bool,
}

impl Default for Model {
    fn default() -> Self {
        let mut view = View::default();
        view.look_along(Vector3::new(ISO[0], ISO[1], ISO[2]));
        Self {
            features: vec![],
            design: Default::default(),
            drawing: Default::default(),
            cache: vec![],
            errors: vec![],
            body: None,
            tri: TriMesh::default(),
            undo: vec![],
            redo: vec![],
            rollback: None,
            assembly: None,
            path: None,
            dirty: false,
            density: 7.85,
            material: "Steel".into(),
            style: MeshStyle::ShadedEdges,
            view,
            background: Background::Dark,
            size: FRAME,
            refit: false,
        }
    }
}

impl Model {
    pub fn rebuild(&mut self) {
        if let Some(asm) = &self.assembly {
            self.tri = asm.merged(0.);
            self.body = None;
            return;
        }
        let built = self.rollback.unwrap_or(usize::MAX).min(self.features.len());
        let (body, errors) = model::rebuild(&self.features[..built], &mut self.cache);
        self.tri = body.as_ref().map(model::mesh).unwrap_or_default();
        self.body = body;
        self.errors = errors;
    }

    pub fn configure(&mut self, mut design: model::Design) -> Result<()> {
        part_only(self)?;
        let mut features = self.features.clone();
        design.apply(&mut features).map_err(anyhow::Error::msg)?;
        if design == self.design && self.rollback.is_none() {
            return Ok(());
        }
        self.commit_design(features, design)?;
        self.fit();
        Ok(())
    }
    fn try_commit(&mut self, features: Vec<Feature>) -> Result<()> {
        self.design
            .check_edits(&features)
            .map_err(anyhow::Error::msg)?;
        self.commit_design(features, self.design.clone())
    }
    fn commit_design(&mut self, features: Vec<Feature>, design: model::Design) -> Result<()> {
        let mut cache = self.cache.clone();
        let (body, errors) = model::rebuild(&features, &mut cache);
        for (feature, error) in features.iter().zip(&errors) {
            if let Some(message) = error {
                let existing = self
                    .features
                    .iter()
                    .zip(&self.errors)
                    .any(|(old, e)| old == feature && e == error);
                ensure!(
                    existing,
                    "{} failed, so nothing was changed: {message}",
                    feature.name
                );
            }
        }
        self.undo.push((
            std::mem::replace(&mut self.features, features),
            std::mem::replace(&mut self.design, design),
        ));
        self.redo.clear();
        self.rollback = None;
        self.dirty = true;
        self.cache = cache;
        self.tri = body.as_ref().map(model::mesh).unwrap_or_default();
        self.body = body;
        self.errors = errors;
        Ok(())
    }

    fn replace(
        &mut self,
        features: Vec<Feature>,
        assembly: Option<Assembly>,
        path: Option<PathBuf>,
    ) {
        *self = Model {
            features,
            assembly,
            path,
            density: self.density,
            material: self.material.clone(),
            style: self.style,
            background: self.background,
            size: self.size,
            refit: true,
            ..Default::default()
        };
        self.rebuild();
        self.fit();
    }

    pub fn name(&self) -> String {
        self.path.as_ref().and_then(|p| p.file_stem()).map_or_else(
            || {
                if self.assembly.is_some() {
                    "Assem1"
                } else {
                    "Part1"
                }
                .to_string()
            },
            |s| s.to_string_lossy().into_owned(),
        )
    }

    /// Centre the camera on the model.
    pub fn fit(&mut self) {
        let (mut reach, mut centre) = (0f64, Vector3::ZERO);
        if let Some((lo, hi)) = self.tri.bounds() {
            let (lo, hi) = (vec3(lo), vec3(hi));
            centre = (lo + hi) * 0.5;
            reach = (hi - lo).length();
        }
        let aspect = (self.size.0 as f64 / self.size.1.max(1) as f64).min(1.);
        self.view.target = centre;
        self.view.height = if reach > 1e-9 {
            reach * 1.35 / aspect
        } else {
            160.
        };
    }

    fn meshes(&self) -> Vec<TriMesh> {
        match &self.assembly {
            Some(asm) => asm
                .comps
                .iter()
                .filter(|c| c.visible)
                .map(Comp::placed)
                .collect(),
            None => vec![self.tri.clone()],
        }
    }

    /// Fail unless the document can be written out as it stands.
    fn ready(&self) -> Result<()> {
        if let Some(asm) = &self.assembly {
            ensure!(
                asm.missing.is_empty(),
                "the assembly is missing components: {}",
                asm.missing.join("; ")
            );
        }
        ensure!(
            self.rollback.is_none(),
            "the feature tree is rolled back; call rollback_set with null first"
        );
        if let Some((i, e)) = self
            .errors
            .iter()
            .enumerate()
            .find_map(|(i, e)| e.as_ref().map(|e| (i, e)))
        {
            bail!("feature {} has an error: {e}", self.features[i].name);
        }
        Ok(())
    }
}

fn vec3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

// ------------------------------------------------------------------ roots

/// Folders an agent may read from and write to. No root means no access.
#[derive(Clone, Default)]
pub struct Roots {
    read: Vec<PathBuf>,
    write: Option<PathBuf>,
}

impl Roots {
    pub fn new(read: &[PathBuf], write: Option<&Path>) -> Result<Self> {
        let grant = |p: &Path| -> Result<PathBuf> {
            let real = std::fs::canonicalize(p)
                .with_context(|| format!("automation root does not exist: {}", p.display()))?;
            ensure!(
                real.is_dir(),
                "automation root is not a folder: {}",
                p.display()
            );
            Ok(real)
        };
        Ok(Self {
            read: read.iter().map(|p| grant(p)).collect::<Result<_>>()?,
            write: write.map(grant).transpose()?,
        })
    }

    pub fn describe(&self) -> Value {
        json!({"read": self.read.iter().map(|p| shown(p)).collect::<Vec<_>>(), "write": self.write.as_deref().map(shown)})
    }

    /// Whether a file sits below a read root.
    pub fn contains(&self, p: &Path) -> bool {
        std::fs::canonicalize(p).is_ok_and(|real| self.read.iter().any(|r| real.starts_with(r)))
    }

    /// A file below a read root. Relative requests try the roots in launch order.
    pub fn read(&self, request: &str) -> Result<PathBuf> {
        ensure!(
            !self.read.is_empty(),
            "no read root was granted; start the server with --automation-read-root <folder>"
        );
        let asked = Path::new(request);
        if asked.is_absolute() {
            let real =
                std::fs::canonicalize(asked).with_context(|| format!("not found: {request}"))?;
            ensure!(
                self.read.iter().any(|r| real.starts_with(r)),
                "{request} is outside the read roots"
            );
            ensure!(real.is_file(), "not a file: {request}");
            return Ok(real);
        }
        plain(asked)?;
        for root in &self.read {
            let candidate = root.join(asked);
            if !candidate.exists() {
                continue;
            }
            let real = std::fs::canonicalize(&candidate)?;
            ensure!(
                real.starts_with(root),
                "{request} leads outside its read root"
            );
            ensure!(real.is_file(), "not a file: {request}");
            return Ok(real);
        }
        bail!("{request} was not found under the read roots")
    }

    /// A file path below the write root with the extension `ext`. An existing
    /// file is replaced only with `overwrite`.
    pub fn write(&self, request: &str, ext: &str, overwrite: bool) -> Result<PathBuf> {
        let root = self.write.as_ref().context(
            "no write root was granted; start the server with --automation-write-root <folder>",
        )?;
        let asked = Path::new(request);
        ensure!(
            asked
                .extension()
                .is_some_and(|e| e.eq_ignore_ascii_case(ext)),
            "path must end in .{ext}"
        );
        let name = asked.file_name().context("path needs a file name")?;
        let folder = if asked.is_absolute() {
            asked.parent().context("path needs a folder")?.to_path_buf()
        } else {
            plain(asked)?;
            root.join(asked.parent().unwrap_or(Path::new("")))
        };
        let folder = std::fs::canonicalize(&folder)
            .with_context(|| format!("folder does not exist: {}", folder.display()))?;
        ensure!(
            folder.starts_with(root),
            "{request} is outside the write root"
        );
        let target = folder.join(name);
        if target.exists() {
            ensure!(
                overwrite,
                "{} already exists. Pass overwrite=true to replace it.",
                shown(&target)
            );
            ensure!(target.is_file(), "{} is not a file", shown(&target));
        }
        Ok(target)
    }
}

/// A root-relative request may only hold plain names: no `..`, `.`, root or drive.
fn plain(p: &Path) -> Result<()> {
    ensure!(
        p.components().next().is_some()
            && p.components().all(|c| matches!(c, Component::Normal(_))),
        "relative paths may only name folders and files below a root: {}",
        p.display()
    );
    Ok(())
}

/// A path without the `\\?\` prefix canonical Windows paths carry.
pub fn shown(p: &Path) -> String {
    let s = p.display().to_string();
    s.strip_prefix(r"\\?\")
        .map(str::to_owned)
        .unwrap_or_else(|| s)
}

// ------------------------------------------------------------------ schema

fn tool(
    name: &str,
    title: &str,
    description: &str,
    properties: Value,
    required: &[&str],
    (read_only, destructive, idempotent): (bool, bool, bool),
) -> Value {
    json!({
        "name": name,
        "title": title,
        "description": description,
        "inputSchema": {"type": "object", "properties": properties, "required": required, "additionalProperties": false},
        "annotations": {
            "title": title,
            "readOnlyHint": read_only,
            "destructiveHint": destructive,
            "idempotentHint": idempotent,
            "openWorldHint": false
        }
    })
}

fn feature_properties(adding: bool) -> Value {
    let xyz = |d: &str| json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": d});
    let mut p = json!({
        "name": {"type": "string", "description": "Feature name. Unique within the part."},
        "cut": {"type": "boolean", "description": "Remove material instead of adding it (extrude, revolve, loft, sweep). Holes are always cuts."},
        "plane": {"type": "string", "enum": ["front", "top", "right"], "description": "Sketch plane. Z is up; front looks along +Y, top along -Z, right along -X."},
        "offset": {"type": "number", "description": "Distance of the sketch plane from the origin along its normal, mm."},
        "shapes": {"type": "array", "description": "Closed profiles in sketch coordinates (mm). A shape inside another is a hole.", "items": {"type": "object", "properties": {
            "type": {"type": "string", "enum": ["rect", "circle", "polygon", "slot", "ngon", "ellipse", "arcs", "spline", "construction", "arc", "open", "open_spline", "conic"]},
            "x": {"type": "number"}, "y": {"type": "number"}, "w": {"type": "number"}, "h": {"type": "number"},
            "r": {"type": "number"}, "rx": {"type": "number"}, "ry": {"type": "number"},
            "cx": {"type": "number"}, "cy": {"type": "number"}, "start": {"type": "number"}, "end": {"type": "number", "description": "arc: the centre-point arc end angle in degrees, measured counter-clockwise from the X axis; start defaults to 0"},
            "x1": {"type": "number"}, "y1": {"type": "number"}, "x2": {"type": "number"}, "y2": {"type": "number"},
            "sides": {"type": "integer", "minimum": 3}, "rotation": {"type": "number"},
            "points": {"type": "array", "description": "polygon, spline, open and open_spline: [x, y] (open and open_spline are reference curves that never become part of a solid). conic: a parabola (a = focal distance) or, with hyperbola true, one hyperbola branch (semi-axes a and b) about its vertex x, y, turned by rotation degrees; span is the extent on each side (distance for a parabola, hyperbolic angle for a hyperbola). arcs: [x, y, bulge], where bulge is tan(arc angle / 4) of the segment to the next point, positive counter-clockwise, 0 or omitted for a straight line, 1 for a semicircle.", "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 3}}
        }, "required": ["type"]}},
        "amount": {"type": "number", "description": "Depth or height in mm; revolve angle in degrees; hole depth; chamfer distance; fillet radius; shell wall thickness; draft angle in degrees."},
        "reverse": {"type": "boolean", "description": "Work against the plane normal."},
        "mid": {"type": "boolean", "description": "Extrude equally to both sides."},
        "axis_v": {"type": "boolean", "description": "Revolve about the sketch's vertical axis instead of the horizontal one."},
        "suppressed": {"type": "boolean"},
        "count": {"type": "integer", "minimum": 2, "maximum":200, "description": "Instances in a pattern, the original included."},
        "source": {"type": "string", "description": "Name of the extrude, revolve, loft, sweep or hole that a pattern or mirror repeats."},
        "edges": {"type": "array", "items": {"type": "string"}, "description": "Edge ids from edges_list, for chamfer and fillet."},
        "end_scale": {"type": "number", "description": "Loft: size of the end profile relative to the start."},
        "end_shift_u": {"type": "number", "description": "Loft: end profile shift along sketch U."},
        "end_shift_v": {"type": "number", "description": "Loft: end profile shift along sketch V."},
        "travel_u": {"type": "number", "description": "Sweep: travel along sketch U."},
        "travel_v": {"type": "number", "description": "Sweep: travel along sketch V."},
        "hole_u": {"type": "number"}, "hole_v": {"type": "number"},
        "diameter": {"type": "number"},
        "hole_type": {"type": "string", "enum": ["simple", "counterbore", "countersink", "tapped", "far_counterbore"], "description": "far_counterbore steps a through hole from its far face: head_diameter and counterbore_depth give the bore, measured back from the bottom of the hole."},
        "head_diameter": {"type": "number"}, "counterbore_depth": {"type": "number"},
        "relations":{"type":"string","description":"Planar sketch: fix 0 0 0; h 0 1; distance 0 1 30; angle 0 1 1 2 90. Use profile:point across shapes."},
        "locations":{"type":"array","minItems":1,"maxItems":199,"items":xyz("XYZ displacement from the seed, mm"),"description":"Table offsets or successive path vertices, excluding the seed."},
        "width":{"type":"number"},"height":{"type":"number"},"pitch_u":{"type":"number"},"pitch_v":{"type":"number"},
        "spacing": xyz("Linear pattern: spacing along X, Y and Z, mm."),
        "axis_point": xyz("Circular pattern: a point on the axis."),
        "axis": {"type": "string", "enum": ["x", "y", "z"], "description": "Circular pattern axis direction."},
        "angle": {"type": "number", "description": "Circular pattern: total angle in degrees."},
        "factor": {"type": "number", "exclusiveMinimum": 0, "description": "Scale: uniform factor about the origin."},
        "shift": xyz("Move body: translation in mm."),
        "rotate_axis": {"type": "string", "enum": ["x", "y", "z"]},
        "rotate_angle": {"type": "number", "description": "Move body: rotation in degrees."}
    });

    p["target"] = json!({"type":"string","description":"Body to edit; Main by default."});
    p["new_body"] =
        json!({"type":"boolean","description":"Create target as a separate solid from a boss."});
    p["facet_tolerance"] = json!({"type":"number","minimum":0,"maximum":1,"description":"Body union, subtract or intersect: 0 preserves curves (default); 0.001 to 1 mm explicitly tessellates both operands."});
    p["operation"] = json!({"type":"string","enum":model::OPS});
    p["other"] = json!({"type":"string","description":"Tool body for Booleans or output name for copy/split."});
    p["path_points"] = json!({"type":"array","maxItems":64,"items":xyz("XYZ offset from the starting profile center"),"description":"Path sweep: first segment normal to sketch. Empty array returns to straight travel."});
    p["subdivisions"] = json!({"type":"integer","minimum":0,"maximum":16,"description":"0 or 1: polyline, 2–16: sampled cubic path."});
    p["twist"] =
        json!({"type":"number","description":"Total profile roll in degrees along the path."});
    p["member_profile"] =
        json!({"type":"string","enum":model::PROFILES,"description":"Structural member section."});
    p["size"] = json!({"type":"array","items":{"type":"number","exclusiveMinimum":0},"minItems":1,"maxItems":2,"description":"Member [width, height] in mm, or [diameter] for round sections."});
    p["wall"] =
        json!({"type":"number","exclusiveMinimum":0,"description":"Tube wall thickness, mm."});
    p["closed"] =
        json!({"type":"boolean","description":"Member: join the last node back to the first."});
    p["roll"] =
        json!({"type":"number","description":"Member: turn the section about the path, degrees."});
    p["scale"] = json!({"type":"number","exclusiveMinimum":0,"description":"variable_pattern: scale applied to every copy of the source."});
    p["path"] = json!({"type":"string","description":"insert_part: an .rcadm part or .stl mesh below a read root. Its bodies are added under the name in target, moved by shift."});
    p["standard"] = json!({"type":"string","enum":model::screw_sizes(),"description":"Hole: size the hole for an ISO metric (M3 to M24) or Unified inch (#4 to 3/4, UNC) screw; the result is always in mm. Clearance diameter by fit; counterbore for a socket head cap screw; tapped holes get the tap drill and a thread callout."});
    p["fit"] = json!({"type":"string","enum":["close","normal","loose"]});
    p["faces"] = json!({"type":"array","items":{},"description":"Flat faces by id from faces_list (\"f2\") or by a point on the face [x,y,z]. Shell: faces to leave open. Draft: faces to tilt about the neutral plane (plane, offset; amount is the angle). move_face and thicken: one face."});
    p["sketch"] = json!({"type":"string","description":"Sketch-driven pattern: the sketch feature whose vertices give the positions."});
    p["sketch"] = json!({"type":"string","description":"Sketch-driven pattern: the sketch feature whose vertices give the positions."});
    p["dome_height"] =
        json!({"type":"number","exclusiveMinimum":0,"description":"Dome height, mm."});
    p["rib_depth"] = json!({"type":"number","exclusiveMinimum":0,"description":"Rib depth in the sketch plane, mm."});
    p["rib_side"] =
        json!({"type":"boolean","description":"Rib: extend the other side of the line."});
    p["thickness"] = json!({"type":"number","exclusiveMinimum":0,"description":"Sheet metal thickness, or rib wall thickness along the sketch normal, mm."});
    p["edge_angle"] = json!({"type":"number","description":"Edge flange bend angle in degrees, 1–175. Positive bends to the left of the base profile at either end."});
    p["edge_end"] = json!({"type":"string","enum":["start","end"],"description":"Which end of the base flange profile carries the edge flange."});
    p["height"] = json!({"type":"number","exclusiveMinimum":0,"description":"Fill pattern area height, or edge flange leg length to the sharp corner, mm."});
    p["section"] = json!({"type":"string","description":"Weldment cut-list section label, such as \"40 x 40 x 3 SHS\"."});
    p["profile"] = json!({"type":"array","minItems":2,"maxItems":64,"items":{"type":"array","items":{"type":"number"},"minItems":2,"maxItems":2},"description":"Sheet metal: open path in sketch coordinates (mm). Each interior point becomes a bend. amount is the flange width."});
    p["thickness"] =
        json!({"type":"number","exclusiveMinimum":0,"description":"Sheet metal thickness, mm."});
    p["bend_radius"] =
        json!({"type":"number","minimum":0.05,"description":"Sheet metal inside bend radius, mm."});
    p["k_factor"] = json!({"type":"number","exclusiveMinimum":0,"maximum":1,"description":"Neutral-axis position as a fraction of thickness, for bend allowance."});
    p["flat"] = json!({"type":"boolean","description":"Sheet metal: build the flattened blank instead of the bent part."});
    p["flip"] = json!({"type":"boolean","description":"Sheet metal: put the thickness on the right of the profile instead of the left."});
    let map = p.as_object_mut().unwrap();
    if adding {
        map.insert(
            "kind".into(),
            json!({"type": "string", "enum": KINDS.iter().map(|(n, _)| *n).collect::<Vec<_>>()}),
        );
    } else {
        map.insert("feature".into(), json!({"type": "string", "description": "Name of the feature to change, or #index from doc_inspect."}));
    }
    p
}

/// Tool list. `bridge` adds the tools that need a running window.
pub fn tools(bridge: bool) -> Vec<Value> {
    const READ: (bool, bool, bool) = (true, false, true);
    const SET: (bool, bool, bool) = (false, false, true);
    const EDIT: (bool, bool, bool) = (false, false, false);
    const DISCARD: (bool, bool, bool) = (false, true, false);
    let discard = json!({"discard": {"type": "boolean", "description": "Throw away unsaved changes. Default false."}});
    let side = json!({"type": "integer", "minimum": 64, "maximum": 2048, "description": "Longest edge of the PNG in pixels. Default 1024."});
    let mut doc_open = json!({"path": {"type": "string", "description": "Relative to a read root, or absolute beneath one. .rcadm, .rcada, .rcadd, .sldprt, .sldasm, .step or .stp"}});
    doc_open
        .as_object_mut()
        .unwrap()
        .extend(discard.as_object().unwrap().clone());
    let mut doc_new = json!({"type": {"type": "string", "enum": ["part", "assembly"]}});
    doc_new
        .as_object_mut()
        .unwrap()
        .extend(discard.as_object().unwrap().clone());
    let mut list = vec![
        tool(
            "list_formats",
            "List supported formats",
            "File types RCAD Modeler opens and writes.",
            json!({}),
            &[],
            READ,
        ),
        tool(
            "doc_new",
            "Start a new document",
            "Replace the session with a blank part or an empty assembly. Refused with unsaved changes unless discard is true.",
            doc_new,
            &[],
            DISCARD,
        ),
        tool(
            "doc_open",
            "Open a file",
            "Open a linked drawing (.rcadd) as its source and drawing settings, a saved RCAD part (.rcadm), an RCAD assembly (.rcada), or a SOLIDWORKS or STEP file as read-only reference geometry in an assembly. Refused with unsaved changes unless discard is true.",
            doc_open,
            &["path"],
            DISCARD,
        ),
        tool(
            "doc_save",
            "Save the document",
            "Write the part as .rcadm or the assembly as .rcada below the write root. Replaces an existing file only with overwrite.",
            json!({"path": {"type": "string"}, "overwrite": {"type": "boolean"}}),
            &["path"],
            (false, true, false),
        ),
        tool(
            "pack_and_go",
            "Pack the assembly into a folder",
            "Copy the open assembly and every part file it uses into the folder of the given .rcada path, below the write root, and write the assembly there with bare part names so the folder opens anywhere. Parts that share a name get a number. Nothing is written if a part file is missing or a file would be replaced without overwrite.",
            json!({"path": {"type": "string"}, "overwrite": {"type": "boolean"}}),
            &["path"],
            (false, true, false),
        ),
        tool(
            "doc_inspect",
            "Inspect the document",
            "The feature tree with each feature's settings and build error, the rollback point, undo depth, the body (volume in mm³, surface area, bounds, centre of gravity, mass at the density), assembly components, display and camera.",
            json!({}),
            &[],
            READ,
        ),
        tool(
            "design_set",
            "Edit equations or switch configuration",
            "Set the complete table or activate a named configuration. Read document.design first. One assignment per line. Example: t=8\\nBase.amount=t\\n[Heavy]\\nt=16\\n[Light]\\nt=4. Empty source removes equations, preserving current dimensions.",
            json!({"source":{"type":"string"},"active":{"type":"string"}}),
            &[],
            SET,
        ),
        tool(
            "history_step",
            "Undo or redo",
            "Step the feature history back or forward by one change.",
            json!({"direction": {"type": "string", "enum": ["undo", "redo"]}}),
            &["direction"],
            SET,
        ),
        tool(
            "feature_add",
            "Add a feature",
            "Append a feature and rebuild. The first feature must be an extrude, revolve, loft or sweep boss. If the kernel can't build the result, nothing changes and the error comes back. Parameters that don't belong to the kind are refused.",
            feature_properties(true),
            &["kind"],
            EDIT,
        ),
        tool(
            "feature_update",
            "Change a feature",
            "Change the settings of an existing feature and rebuild. Only the parameters you pass change. If the rebuild breaks, nothing changes.",
            feature_properties(false),
            &["feature"],
            EDIT,
        ),
        tool(
            "feature_delete",
            "Delete a feature",
            "Remove a feature. Refused while a pattern or mirror still repeats it.",
            json!({"feature": {"type": "string"}}),
            &["feature"],
            DISCARD,
        ),
        tool(
            "feature_move",
            "Reorder a feature",
            "Move a feature to a new position in the tree. If a later feature stops building, nothing changes.",
            json!({"feature": {"type": "string"}, "to": {"type": "integer", "minimum": 0}}),
            &["feature", "to"],
            EDIT,
        ),
        tool(
            "rollback_set",
            "Roll the tree back",
            "Show the part as it was after the first n features, or pass null to roll forward to the end. Exports are refused while rolled back.",
            json!({"to": {"type": ["integer", "null"], "minimum": 0}}),
            &["to"],
            SET,
        ),
        tool(
            "edges_list",
            "List the straight edges of the body",
            "Straight outside edges of the current body with ids for feature_add chamfer and fillet. Ids are valid until the part changes.",
            json!({}),
            &[],
            READ,
        ),
        tool(
            "faces_list",
            "List the flat faces of the body",
            "Flat faces with straight edges: id, outward normal, a point inside the face and area. Use the ids in \"faces\" for shell, draft, move_face and thicken. Ids are valid until the part changes.",
            json!({}),
            &[],
            READ,
        ),
        tool(
            "cost_estimate",
            "Estimate cost and footprint",
            "Machined-from-block estimate for the open part with its material: stock is the bounding box, machine time comes from the default raster toolpath unless given, and setup is shared over the quantity. Also returns embodied carbon and energy of the stock. Prices and footprint factors are rough defaults for comparison, not quotations.",
            json!({"price_per_kg": {"type": "number", "minimum": 0}, "rate_per_hour": {"type": "number", "minimum": 0},
                "machining_minutes": {"type": "number", "minimum": 0}, "setup_minutes": {"type": "number", "minimum": 0},
                "quantity": {"type": "number", "minimum": 1}}),
            &[],
            READ,
        ),
        tool(
            "tolerance_stack",
            "Stack up tolerances",
            "One-dimensional stack of contributors, each a signed nominal with plus and minus magnitudes (minus defaults to plus). Returns the nominal, worst-case limits and the root-sum-square band.",
            json!({"dimensions": {"type": "array", "items": {"type": "object"}}}),
            &["dimensions"],
            READ,
        ),
        tool(
            "design_sweep",
            "Sweep one feature value",
            "Rebuild the part for each value of one feature's amount or offset without changing the document, and report volume, mass and any rebuild error per value.",
            json!({"feature": {"type": "string"}, "field": {"type": "string", "enum": ["amount", "offset"]},
                "values": {"type": "array", "items": {"type": "number"}}}),
            &["feature", "values"],
            READ,
        ),
        tool(
            "macro_run",
            "Run a recorded macro",
            "Run a JSON file from a read root holding an array of {\"tool\": name, \"arguments\": {...}} steps, in order, against the open document. Stops at the first failing step; earlier steps stay applied.",
            json!({"path": {"type": "string"}}),
            &["path"],
            EDIT,
        ),
        tool(
            "mass_set",
            "Set the material",
            "Choose a preset material, or give a custom density in g/cm³. Used for mass, bills of materials and drawings.",
            json!({"material": {"type": "string", "enum": model::MATERIALS.map(|(n, _)| n)}, "density": {"type": "number", "exclusiveMinimum": 0, "maximum": 30}}),
            &[],
            SET,
        ),
        tool(
            "study_run",
            "Run a static stress study",
            "Samples the body onto 8-node bricks that fill its bounding box, holds one box face, loads another and solves with a conjugate gradient. Returns displacement and von Mises stress. Bricks stair-step curved walls and stiffen thin bending members.",
            json!({"cell": {"type": "number", "exclusiveMinimum": 0, "description": "Brick size in mm."},
                "material": {"type": "string", "enum": model::MATERIALS.map(|(n, _)| n)},
                "youngs": {"type": "number", "exclusiveMinimum": 0}, "poisson": {"type": "number", "minimum": 0, "maximum": 0.49},
                "fixed_face": {"type": "number", "minimum": 0, "maximum": 5}, "loaded_face": {"type": "number", "minimum": 0, "maximum": 5},
                "force": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}}),
            &[],
            READ,
        ),
        tool(
            "toolpath",
            "Generate 3-axis milling G-code",
            "A flat end mill rastering the part from the top, level by level. Returns G-code plus a summary of the cut length and time. The stock is the part's bounding box.",
            json!({"tool": {"type": "number", "exclusiveMinimum": 0}, "stepover": {"type": "number", "exclusiveMinimum": 0},
                "stepdown": {"type": "number", "exclusiveMinimum": 0}, "feed": {"type": "number", "exclusiveMinimum": 0},
                "plunge": {"type": "number", "exclusiveMinimum": 0}, "clearance": {"type": "number", "exclusiveMinimum": 0}}),
            &[],
            READ,
        ),
        tool(
            "mold",
            "Split a part into core and cavity",
            "Builds an oversized block, cuts the (optionally shrunk) part out and splits the cavity at a parting plane. Writes mold-block.step, mold-core.step and mold-cavity.step beside the model.",
            json!({"parting_axis": {"type": "number", "minimum": 0, "maximum": 2, "description": "0 x, 1 y, 2 z"},
                "parting_offset": {"type": "number", "description": "Parting plane offset along that axis."},
                "margin": {"type": "number", "exclusiveMinimum": 0, "description": "Stock margin around the part, mm."},
                "shrink": {"type": "number", "minimum": 0, "maximum": 0.2, "description": "Shrinkage allowance."}}),
            &[],
            READ,
        ),
        tool(
            "view_set",
            "Set the camera and display",
            "Point the camera with a preset or direction, zoom, fit, and set the display style and the background used for renders.",
            json!({
                "preset": {"type": "string", "enum": ["front", "back", "left", "right", "top", "bottom", "iso"]},
                "direction": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": "From the model toward the camera"},
                "zoom": {"type": "number", "exclusiveMinimum": 0},
                "fit": {"type": "boolean"},
                "style": {"type": "string", "enum": ["ShadedEdges", "Shaded", "HiddenLines", "Wireframe", "XRay", "Facets"]},
                "background": {"type": "string", "enum": ["dark", "black", "gray", "white"]}
            }),
            &[],
            SET,
        ),
        tool(
            "render_preview",
            "Render a preview",
            "Render the document with the current camera and style and return a PNG. On an assembly, explode (mm) offsets each component by index along Z for a spread-out view; omit for the assembled view. When assembly_explode steps are set, explode is instead a percent of each step.",
            json!({"max_side": side.clone(), "explode": {"type": "number"}}),
            &[],
            READ,
        ),
        tool(
            "assembly_insert",
            "Insert a component",
            "Add a part from a read root to the open assembly: an .rcadm part, a .rcada assembly (used as one rigid subassembly, its own parts kept in or below its folder), or a .sldprt or STEP file as reference geometry.",
            json!({"path": {"type": "string"},"configuration":{"type":"string"}}),
            &["path"],
            EDIT,
        ),
        tool(
            "assembly_place",
            "Place a component",
            "Move, turn or hide a component. The turn is about one axis through the origin and happens before the move.",
            json!({
                "component": {"type": "string", "description": "Name or #index from doc_inspect"},
                "configuration":{"type":"string"},
                "position": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "axis": {"type": "string", "enum": ["x", "y", "z"]},
                "angle": {"type": "number"},
                "visible": {"type": "boolean"}
            }),
            &["component"],
            SET,
        ),
        tool(
            "assembly_mate",
            "Constrain a component",
            "Seat and center use bounds. Point matches local XYZ datums; distance_x/y/z offsets one world coordinate by gap. limit_x/y/z allows travel within ±gap of the parent datum on one world axis. slot_x/y/z also aligns the other two coordinates. Both require two local points and nonnegative gap. symmetric_x/y/z mirrors the parent datum across the world plane at coordinate gap on that axis (gap may be negative) and aligns the other two coordinates. face makes two opposite planar faces meet (child_face/parent_face, optional gap). concentric aligns two cylindrical axes. angle tilts two faces to a signed angle (in angle). tangent brings two faces touching with opposite normals. gear turns the child opposite to the parent by the ratio in gap (child angle = -gap x parent angle). width centers the child datum on the midpoint of two parent points (child_point, parent_point, parent_point2). path keeps the child datum on the segment between the two parent points. Clear releases all child mates.",
            json!({"component":{"type":"string"},"parent":{"type":"string"},"mode":{"type":"string","enum":["seat","center","clear","point","distance_x","distance_y","distance_z","limit_x","limit_y","limit_z","slot_x","slot_y","slot_z","symmetric_x","symmetric_y","symmetric_z","gear","width","path","face","concentric","angle","tangent"]},"child_face":{"type":"integer","minimum":0},"parent_face":{"type":"integer","minimum":0},"child_point":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"parent_point":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"parent_point2":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"child_cylinder":{"type":"integer","minimum":0,"description":"concentric: use the numbered cylinder from the child's doc_inspect cylinders list (a hole or a boss) instead of the whole part"},"parent_cylinder":{"type":"integer","minimum":0},"gap":{"type":"number"},"angle":{"type":"number","description":"angle mate: the signed angle in degrees between the two face normals"}}),
            &["component", "mode"],
            SET,
        ),
        tool(
            "assembly_explode",
            "Set an exploded-view step",
            "Set where a component moves in the exploded view: an offset in mm at 100 %. render_preview then takes explode as a percent of every step. All steps zero clears the exploded view.",
            json!({"component": {"type": "string"}, "offset": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}}),
            &["component", "offset"],
            SET,
        ),
        tool(
            "assembly_remove",
            "Remove a component",
            "Take a component out of the assembly.",
            json!({"component": {"type": "string"}}),
            &["component"],
            DISCARD,
        ),
        tool(
            "assembly_check",
            "Check for interference",
            "Report pairs of components where one reaches inside the other.",
            json!({}),
            &[],
            READ,
        ),
        tool(
            "doc_export",
            "Export the document",
            "Write STL, STEP (parts only), a DXF sheet or linked .rcadd drawing beside its saved model, a PNG of the current view or a bill of materials CSV below the write root. Refused while a feature has an error or the tree is rolled back. Replaces a file only with overwrite.",
            json!({
                "format": {"type": "string", "enum": ["stl", "step", "dxf", "pdf","flat_dxf","cutlist_csv","rcadd", "png", "bom_csv"]},
                "feature":{"type":"string","description":"flat_dxf or cutlist_csv: feature name or #index. Defaults to the first sheet-metal or weldment feature."},
                "path": {"type": "string", "description": "Relative to the write root, or absolute beneath it, ending in .stl, .step, .dxf, .rcadd, .png or .csv"},
                "overwrite": {"type": "boolean"},
                "decimate": {"type": "number", "exclusiveMinimum": 0, "description": "STL: merge vertices on a grid of this many mm for a lighter mesh"},
                "section":{"type":["object","null"],"properties":{"axis":{"enum":["x","y","z"]},"fraction":{"type":"number","exclusiveMinimum":0,"exclusiveMaximum":1}},"required":["axis","fraction"],"additionalProperties":false},
                "show_hidden":{"type":"boolean","description":"DXF: include occluded segments on the HIDDEN layer"},
                "detail":{"type":"boolean","description":"DXF: add an enlarged front view with a marker circle"},
                "scale":{"type":["number","null"],"minimum":0.01,"maximum":100,"description":"Drawing sheet scale: 2 is 2:1, 0.5 is 1:2. null returns to 1:1."},
                "views":{"type":"array","maxItems":8,"description":"Extra views in a row under the front view. Each is {view: front|back|left|right|top|bottom} or {direction:[x,y,z] looking toward the part}, with an optional label.","items":{"type":"object","properties":{"view":{"enum":["front","back","left","right","top","bottom"]},"direction":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"label":{"type":"string"}},"additionalProperties":false}},
                "dimensions":{"type":"array","maxItems":32,"description":"Dimensions between two model points, measured along the named view (FRONT, TOP, RIGHT, ISOMETRIC or an extra view's label). offset is the sheet distance of the dimension line; its sign picks the side.","items":{"type":"object","properties":{"type":{"enum":["linear","radius","diameter","angle"],"description":"linear (default): from to to. radius and diameter: from is the centre, to a point on the circle. angle: the angle at vertex between the rays toward from and to; offset is the arc radius."},"vertex":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"view":{"type":"string"},"from":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"to":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"offset":{"type":"number"}},"required":["view","from","to"],"additionalProperties":false}},
                "notes":{"type":"array","maxItems":32,"description":"Text on the sheet at x,y mm from the front view's lower left corner.","items":{"type":"object","properties":{"x":{"type":"number"},"y":{"type":"number"},"text":{"type":"string"}},"required":["x","y","text"],"additionalProperties":false}},
                "max_side": side.clone()
            }),
            &["format", "path"],
            (false, true, false),
        ),
    ];
    if bridge {
        list.push(tool("ui_inspect", "Inspect the window", "Open document, status line, selected feature, open sketch, canvas size, the window's roots and the document as doc_inspect reports it.", json!({}), &[], READ));
        list.push(tool("ui_screenshot", "Screenshot the window's document", "Render the document with the window's camera and display style at the canvas proportions. Panels are not drawn.", json!({"max_side": side}), &[], READ));
    }
    list
}

/// Reject unknown tools, unknown arguments and missing required ones (JSON-RPC -32602).
pub fn validate(name: &str, args: &Value, bridge: bool) -> std::result::Result<(), String> {
    let list = tools(bridge);
    let spec = list
        .iter()
        .find(|t| t["name"] == name)
        .ok_or_else(|| format!("unknown tool: {name}"))?;
    let empty = Map::new();
    let given = match args {
        Value::Null => &empty,
        Value::Object(m) => m,
        _ => return Err(format!("arguments for {name} must be an object")),
    };
    let props = spec["inputSchema"]["properties"]
        .as_object()
        .unwrap_or(&empty);
    if let Some(key) = given.keys().find(|k| !props.contains_key(*k)) {
        return Err(format!("unknown argument \"{key}\" for {name}"));
    }
    for key in spec["inputSchema"]["required"]
        .as_array()
        .into_iter()
        .flatten()
    {
        let key = key.as_str().unwrap_or_default();
        if !given.contains_key(key) {
            return Err(format!("{name} needs \"{key}\""));
        }
    }
    Ok(())
}

// ------------------------------------------------------------------ arguments

fn get<'a>(a: &'a Value, k: &str) -> Option<&'a Value> {
    a.get(k).filter(|v| !v.is_null())
}
fn text_arg<'a>(a: &'a Value, k: &str) -> Result<Option<&'a str>> {
    get(a, k)
        .map(|v| {
            v.as_str()
                .with_context(|| format!("\"{k}\" must be a string"))
        })
        .transpose()
}
fn flag(a: &Value, k: &str) -> Result<Option<bool>> {
    get(a, k)
        .map(|v| {
            v.as_bool()
                .with_context(|| format!("\"{k}\" must be true or false"))
        })
        .transpose()
}
fn number(a: &Value, k: &str) -> Result<Option<f64>> {
    get(a, k)
        .map(|v| {
            v.as_f64()
                .filter(|x| x.is_finite())
                .with_context(|| format!("\"{k}\" must be a finite number"))
        })
        .transpose()
}
fn whole(a: &Value, k: &str) -> Result<Option<u64>> {
    get(a, k)
        .map(|v| {
            v.as_u64()
                .with_context(|| format!("\"{k}\" must be a whole number"))
        })
        .transpose()
}
fn triple(a: &Value, k: &str) -> Result<Option<[f64; 3]>> {
    let Some(v) = get(a, k) else { return Ok(None) };
    let n: Option<Vec<f64>> = v.as_array().and_then(|i| {
        i.iter()
            .map(|x| x.as_f64().filter(|x| x.is_finite()))
            .collect()
    });
    match n.as_deref() {
        Some([x, y, z]) => Ok(Some([*x, *y, *z])),
        _ => bail!("\"{k}\" must be [x, y, z]"),
    }
}
fn axis_arg(a: &Value, k: &str) -> Result<Option<f64>> {
    text_arg(a, k)?
        .map(|s| {
            ["x", "y", "z"]
                .iter()
                .position(|n| n.eq_ignore_ascii_case(s))
                .map(|i| i as f64)
                .with_context(|| format!("\"{k}\" must be x, y or z"))
        })
        .transpose()
}
pub fn max_side(a: &Value) -> Result<u32> {
    let side = whole(a, "max_side")?.unwrap_or(1024);
    ensure!((64..=2048).contains(&side), "max_side must be 64 to 2048");
    Ok(side as u32)
}

fn shape_from(v: &Value) -> Result<Shape> {
    let t = v
        .get("type")
        .and_then(Value::as_str)
        .context("every shape needs a type")?;
    let num = |k: &str| -> Result<f64> {
        v.get(k)
            .and_then(Value::as_f64)
            .filter(|x| x.is_finite())
            .with_context(|| format!("a {t} needs a number \"{k}\""))
    };
    let shape = match t {
        "rect" => Shape::Rect {
            x: num("x")?,
            y: num("y")?,
            w: num("w")?,
            h: num("h")?,
        },
        "circle" => Shape::Circle {
            x: num("x")?,
            y: num("y")?,
            r: num("r")?,
        },
        "slot" => Shape::Slot {
            x1: num("x1")?,
            y1: num("y1")?,
            x2: num("x2")?,
            y2: num("y2")?,
            r: num("r")?,
        },
        "ellipse" => Shape::Ellipse {
            x: num("x")?,
            y: num("y")?,
            rx: num("rx")?,
            ry: num("ry")?,
        },
        "arc" => Shape::Arcs(model::arc_segment(
            num("cx")?,
            num("cy")?,
            v.get("r")
                .and_then(Value::as_f64)
                .filter(|r| r.is_finite() && *r > 0.)
                .context("an arc needs a positive radius")?,
            v.get("start").and_then(Value::as_f64).unwrap_or(0.),
            v.get("end")
                .and_then(Value::as_f64)
                .filter(|x| x.is_finite())
                .context("an arc needs an end angle in degrees")?,
        )),
        "ngon" => Shape::Ngon {
            x: num("x")?,
            y: num("y")?,
            r: num("r")?,
            n: v.get("sides")
                .and_then(Value::as_u64)
                .filter(|n| (3..=1000).contains(n))
                .context("an ngon needs \"sides\" from 3 to 1000")? as usize,
            rot: v.get("rotation").and_then(Value::as_f64).unwrap_or(0.),
        },
        "polygon" => {
            let points: Option<Vec<[f64; 2]>> =
                v.get("points").and_then(Value::as_array).and_then(|p| {
                    p.iter()
                        .map(|q| match q.as_array()?.as_slice() {
                            [x, y] => Some([
                                x.as_f64().filter(|x| x.is_finite())?,
                                y.as_f64().filter(|y| y.is_finite())?,
                            ]),
                            _ => None,
                        })
                        .collect()
                });
            let points = points.context("a polygon needs \"points\" as [[x, y], ...]")?;
            ensure!(
                (3..=10000).contains(&points.len()),
                "a polygon needs 3 to 10000 points"
            );
            Shape::Poly(points)
        }
        "arcs" | "spline" => {
            let rows = v
                .get("points")
                .and_then(Value::as_array)
                .with_context(|| format!("{t} needs \"points\""))?;
            let mut points = vec![];
            for row in rows {
                let n: Option<Vec<f64>> = row.as_array().and_then(|r| {
                    r.iter()
                        .map(|x| x.as_f64().filter(|x| x.is_finite()))
                        .collect()
                });
                match (t, n.as_deref()) {
                    (_, Some([x, y])) => points.push([*x, *y, 0.]),
                    ("arcs", Some([x, y, b])) if b.abs() <= 20. => points.push([*x, *y, *b]),
                    _ => bail!(
                        "arcs points are [x, y] or [x, y, bulge] with |bulge| at most 20; spline points are [x, y]"
                    ),
                }
            }
            if t == "arcs" {
                ensure!(
                    (2..=2000).contains(&points.len()),
                    "arcs need 2 to 2000 points"
                );
                Shape::Arcs(points)
            } else {
                ensure!(
                    (3..=500).contains(&points.len()),
                    "a spline needs 3 to 500 points"
                );
                Shape::Spline(points.iter().map(|q| [q[0], q[1]]).collect())
            }
        }
        "construction" => {
            let n: Option<Vec<f64>> = v.get("points").and_then(Value::as_array).and_then(|p| {
                p.iter()
                    .map(|x| x.as_f64().filter(|x| x.is_finite()))
                    .collect()
            });
            match n.as_deref() {
                Some([x1, y1, x2, y2]) => Shape::Construction([*x1, *y1], [*x2, *y2]),
                _ => bail!("construction needs points [x1, y1, x2, y2]"),
            }
        }
        "open" | "open_spline" => {
            let points: Option<Vec<[f64; 2]>> =
                v.get("points").and_then(Value::as_array).and_then(|p| {
                    p.iter()
                        .map(|q| {
                            let q = q.as_array()?;
                            let (x, y) = (q.first()?.as_f64()?, q.get(1)?.as_f64()?);
                            (x.is_finite() && y.is_finite()).then_some([x, y])
                        })
                        .collect()
                });
            let points = points.context("points must be [x, y] pairs")?;
            if t == "open" {
                Shape::Open(points)
            } else {
                Shape::OpenSpline(points)
            }
        }
        "conic" => Shape::Conic {
            x: num("x")?,
            y: num("y")?,
            a: num("a")?,
            b: if v.get("hyperbola").and_then(Value::as_bool) == Some(true) {
                num("b")?
            } else {
                v.get("b").and_then(Value::as_f64).unwrap_or(1.)
            },
            rot: v.get("rotation").and_then(Value::as_f64).unwrap_or(0.),
            span: num("span")?,
            hyper: v.get("hyperbola").and_then(Value::as_bool) == Some(true),
        },
        other => bail!("unknown shape type {other}"),
    };
    ensure!(
        shape.valid(),
        "the {t} is degenerate (zero size or fewer than three distinct points)"
    );
    Ok(shape)
}

fn shape_json(s: &Shape) -> Value {
    match s {
        Shape::Rect { x, y, w, h } => json!({"type": "rect", "x": x, "y": y, "w": w, "h": h}),
        Shape::Circle { x, y, r } => json!({"type": "circle", "x": x, "y": y, "r": r}),
        Shape::Poly(p) => json!({"type": "polygon", "points": p}),
        Shape::Arcs(p) => json!({"type": "arcs", "points": p}),
        Shape::Spline(p) => json!({"type": "spline", "points": p}),
        Shape::Construction(a, b) => json!({"type": "construction", "points": [a, b]}),
        Shape::Open(p) => json!({"type": "open", "points": p}),
        Shape::OpenSpline(p) => json!({"type": "open_spline", "points": p}),
        Shape::Conic {
            x,
            y,
            a,
            b,
            rot,
            span,
            hyper,
        } => {
            json!({"type": "conic", "x": x, "y": y, "a": a, "b": b, "rotation": rot, "span": span, "hyperbola": hyper})
        }
        Shape::Slot { x1, y1, x2, y2, r } => {
            json!({"type": "slot", "x1": x1, "y1": y1, "x2": x2, "y2": y2, "r": r})
        }
        Shape::Ngon { x, y, r, n, rot } => {
            json!({"type": "ngon", "x": x, "y": y, "r": r, "sides": n, "rotation": rot})
        }
        Shape::Ellipse { x, y, rx, ry } => {
            json!({"type": "ellipse", "x": x, "y": y, "rx": rx, "ry": ry})
        }
    }
}

/// Which parameters each kind accepts, beyond the general ones.
fn only_for(key: &str) -> Option<&'static [Kind]> {
    Some(match key {
        "operation" | "facet_tolerance" => &[Kind::Body],
        "other" => &[Kind::Body, Kind::Weld, Kind::Thicken],
        "section" => &[Kind::Weld],
        "profile" | "thickness" => &[Kind::SheetMetal, Kind::Rib],
        "bend_radius" | "k_factor" | "flat" | "flip" => &[Kind::SheetMetal],
        "new_body" => &[
            Kind::Extrude,
            Kind::Revolve,
            Kind::Loft,
            Kind::Sweep,
            Kind::SheetMetal,
        ],
        "mid" => &[Kind::Extrude, Kind::SheetMetal, Kind::Rib],
        "member_profile" | "size" | "wall" | "closed" | "roll" => &[Kind::Member],
        "path_points" => &[Kind::Sweep, Kind::Member],
        "relations" | "shapes" => &[Kind::Extrude, Kind::Revolve, Kind::Loft, Kind::Sweep],
        "axis_v" => &[Kind::Revolve],
        "end_scale" | "end_shift_u" | "end_shift_v" => &[Kind::Loft],
        "subdivisions" | "twist" | "travel_u" | "travel_v" => &[Kind::Sweep],
        "hole_u" | "hole_v" | "diameter" | "hole_type" | "head_diameter" | "counterbore_depth" => {
            &[Kind::Hole]
        }
        "edges" => &[Kind::Chamfer, Kind::Fillet],
        "path" => &[Kind::InsertPart],
        "standard" | "fit" => &[Kind::Hole],
        "faces" => &[Kind::Shell, Kind::Draft, Kind::MoveFace, Kind::Thicken],
        "locations" => &[
            Kind::TablePattern,
            Kind::CurvePattern,
            Kind::VariablePattern,
        ],
        "height" => &[Kind::FillPattern, Kind::EdgeFlange],
        "edge_end" => &[Kind::EdgeFlange],
        "width" | "pitch_u" | "pitch_v" => &[Kind::FillPattern],
        "count" => &[
            Kind::LinearPattern,
            Kind::CircularPattern,
            Kind::CurvePattern,
        ],
        "source" => &[
            Kind::LinearPattern,
            Kind::CircularPattern,
            Kind::Mirror,
            Kind::CurvePattern,
            Kind::TablePattern,
            Kind::FillPattern,
            Kind::EdgeFlange,
            Kind::SketchPattern,
            Kind::VariablePattern,
        ],
        "sketch" => &[Kind::SketchPattern],
        "scale" => &[Kind::VariablePattern],
        "edge_angle" => &[Kind::EdgeFlange],
        "rib_depth" | "rib_side" => &[Kind::Rib],
        "dome_height" => &[Kind::Dome],
        "spacing" => &[Kind::LinearPattern],
        "axis_point" | "axis" | "angle" => &[Kind::CircularPattern],
        "factor" => &[Kind::Scale],
        "shift" => &[Kind::MoveBody, Kind::Body, Kind::InsertPart],
        "rotate_axis" | "rotate_angle" => &[Kind::MoveBody, Kind::Body],
        "cut" => &[Kind::Extrude, Kind::Revolve, Kind::Loft, Kind::Sweep],
        "plane" | "offset" => &[
            Kind::Body,
            Kind::SheetMetal,
            Kind::Rib,
            Kind::Extrude,
            Kind::Revolve,
            Kind::Loft,
            Kind::Sweep,
            Kind::Hole,
            Kind::Mirror,
            Kind::FillPattern,
            Kind::LinearPattern,
            Kind::CircularPattern,
            Kind::Draft,
        ],
        _ => return None,
    })
}

/// Edge ids are the straight outside edges of the body, in `straight_edges` order.
fn face_list(m: &Model) -> Vec<model::FlatFace> {
    m.body
        .as_ref()
        .map(|p| model::face_list(p, None))
        .unwrap_or_default()
}

fn edge_list(m: &Model) -> Vec<[[f64; 3]; 2]> {
    m.body
        .as_ref()
        .map(model::straight_edges)
        .unwrap_or_default()
}

fn apply_params(m: &Model, f: &mut Feature, a: &Value) -> Result<()> {
    for (key, _) in a
        .as_object()
        .into_iter()
        .flatten()
        .filter(|(_, v)| !v.is_null())
    {
        if let Some(kinds) = only_for(key) {
            ensure!(
                kinds.contains(&f.kind),
                "\"{key}\" does not apply to a {} feature",
                kind_name(f.kind)
            );
        }
    }
    if let Some(s) = text_arg(a, "target")? {
        f.target = s.into();
    }
    if let Some(v) = flag(a, "new_body")? {
        f.new_body = v;
    }
    if let Some(s) = text_arg(a, "operation")? {
        ensure!(model::OPS.contains(&s), "unknown body operation");
        f.operation = s.into();
    }
    if let Some(s) = text_arg(a, "other")? {
        ensure!(!s.chars().any(char::is_control), "invalid body name");
        f.other = s.into();
    }
    if let Some(s) = text_arg(a, "name")? {
        ensure!(
            !s.trim().is_empty() && s.len() <= 120 && !s.contains(['\t', '\n', '\r']),
            "the name must be 1 to 120 characters on one line"
        );
        f.name = s.to_owned();
    }
    if let Some(s) = text_arg(a, "plane")? {
        f.plane = PLANES
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(s))
            .map(|(_, p)| *p)
            .with_context(|| format!("unknown plane {s}"))?;
    }
    if let Some(x) = number(a, "offset")? {
        f.offset = x;
    }
    if let Some(x) = number(a, "amount")? {
        f.amount = x;
    }
    for (key, slot) in [
        ("cut", &mut f.cut),
        ("reverse", &mut f.reverse),
        ("mid", &mut f.mid),
        ("axis_v", &mut f.axis_v),
        ("suppressed", &mut f.suppressed),
    ] {
        if let Some(b) = flag(a, key)? {
            *slot = b;
        }
    }
    if f.kind == Kind::Hole {
        f.cut = true;
    }
    if let Some(shapes) = get(a, "shapes") {
        let items = shapes.as_array().context("\"shapes\" must be a list")?;
        ensure!(items.len() <= 200, "at most 200 shapes per feature");
        f.shapes = items.iter().map(shape_from).collect::<Result<_>>()?;
    }
    if let Some(r) = text_arg(a, "relations")? {
        f.relations = r.split_whitespace().collect::<Vec<_>>().join(" ");
    }
    f.solve_sketch().map_err(anyhow::Error::msg)?;
    if let Some(rows) = get(a, "locations") {
        let rows = rows.as_array().context("locations must be an array")?;
        ensure!((1..200).contains(&rows.len()), "provide 1–199 locations");
        f.locations = rows
            .iter()
            .map(|row| triple(&json!({"location":row}), "location")?.context("missing location"))
            .collect::<Result<_>>()?;
    }
    if let Some(n) = whole(a, "count")? {
        ensure!((2..=200).contains(&n), "count must be 2 to 200");
        f.count = n as usize;
    }
    if let Some(s) = text_arg(a, "source")? {
        f.source = s.to_owned();
    }
    let set = |slot: &mut f64, v: Option<f64>| {
        if let Some(v) = v {
            *slot = v;
        }
    };
    let p = &mut f.p;
    match f.kind {
        Kind::Loft => {
            if f.shapes.len() > 1 {
                ensure!(
                    ["end_scale", "end_shift_u", "end_shift_v"]
                        .iter()
                        .all(|k| get(a, k).is_none()),
                    "multiple profiles define the loft directly"
                );
            }
            set(&mut p[0], number(a, "end_scale")?);
            set(&mut p[1], number(a, "end_shift_u")?);
            set(&mut p[2], number(a, "end_shift_v")?);
        }
        Kind::Sweep => {
            if let Some(points) = get(a, "path_points") {
                let rows = points.as_array().context("path_points must be a list")?;
                ensure!(rows.len() <= 64, "at most 64 path vertices");
                f.locations = rows
                    .iter()
                    .map(|row| triple(&json!({"point":row}), "point")?.context("missing point"))
                    .collect::<Result<_>>()?;
            }
            if f.locations.is_empty() && get(a, "path_points").is_some() {
                p[3] = 0.;
                p[4] = 0.;
            }
            if let Some(n) = whole(a, "subdivisions")? {
                ensure!((0..=16).contains(&n), "use 0–16 subdivisions");
                p[3] = n as f64;
            }
            set(&mut p[4], number(a, "twist")?);
            if f.locations.is_empty() {
                ensure!(
                    p[4] == 0. && p[3] == 0.,
                    "set a path for twist and subdivisions"
                );
            } else {
                ensure!(
                    get(a, "amount").is_none()
                        && get(a, "travel_u").is_none()
                        && get(a, "travel_v").is_none()
                        && get(a, "reverse").is_none(),
                    "path_points replaces normal height and travel"
                );
            }
            set(&mut p[1], number(a, "travel_u")?);
            set(&mut p[2], number(a, "travel_v")?);
        }
        Kind::Member => {
            if let Some(points) = get(a, "path_points") {
                let rows = points.as_array().context("path_points must be a list")?;
                ensure!(
                    (2..=64).contains(&rows.len()),
                    "a member path has 2–64 nodes"
                );
                f.locations = rows
                    .iter()
                    .map(|row| triple(&json!({"point":row}), "point")?.context("missing point"))
                    .collect::<Result<_>>()?;
            }
            if let Some(t) = text_arg(a, "member_profile")? {
                p[0] = model::PROFILES
                    .iter()
                    .position(|n| *n == t)
                    .with_context(|| format!("unknown member_profile {t}"))?
                    as f64;
            }
            if let Some(size) = get(a, "size") {
                let n: Option<Vec<f64>> = size
                    .as_array()
                    .and_then(|v| v.iter().map(Value::as_f64).collect());
                match n.as_deref() {
                    Some([w]) => (p[1], p[2]) = (*w, *w),
                    Some([w, h]) => (p[1], p[2]) = (*w, *h),
                    _ => bail!("size is [width, height] or [diameter]"),
                }
            }
            set(&mut p[3], number(a, "wall")?);
            set(
                &mut p[4],
                flag(a, "closed")?.map(|b| f64::from(u8::from(b))),
            );
            set(&mut p[5], number(a, "roll")?);
            f.cut = false;
            if get(a, "target").is_none() && f.target == "Main" {
                f.target = f.name.clone();
            }
        }
        Kind::SketchPattern => {
            if let Some(s) = text_arg(a, "source")? {
                f.source = s.into();
            }
            if let Some(s) = text_arg(a, "sketch")? {
                f.other = s.into();
            }
            f.cut = false;
        }
        Kind::Dome => {
            set(&mut p[0], number(a, "dome_height")?);
            f.cut = false;
        }
        Kind::Rib => {
            if let Some(rows) = get(a, "profile") {
                let rows = rows
                    .as_array()
                    .context("profile must be a list of [u, v]")?;
                ensure!(rows.len() == 2, "a rib needs exactly two profile points");
                f.locations = rows
                    .iter()
                    .map(|row| match row.as_array().map(Vec::as_slice) {
                        Some([u, v]) => Ok([
                            u.as_f64().context("profile values must be numbers")?,
                            v.as_f64().context("profile values must be numbers")?,
                            0.,
                        ]),
                        _ => bail!("each profile point is [u, v]"),
                    })
                    .collect::<Result<_>>()?;
            }
            set(&mut p[0], number(a, "rib_depth")?);
            set(&mut f.amount, number(a, "thickness")?);
            set(
                &mut p[4],
                flag(a, "rib_side")?.map(|b| f64::from(u8::from(b))),
            );
            f.cut = false;
        }
        Kind::EdgeFlange => {
            if let Some(s) = text_arg(a, "source")? {
                f.source = s.into();
            }
            set(&mut f.amount, number(a, "height")?);
            set(&mut p[1], number(a, "edge_angle")?);
            if let Some(end) = text_arg(a, "edge_end")? {
                ensure!(matches!(end, "start" | "end"), "edge_end is start or end");
                p[2] = f64::from(u8::from(end == "start"));
            }
            f.cut = false;
        }
        Kind::Weld => {
            if let Some(s) = text_arg(a, "section")? {
                ensure!(
                    !s.is_empty() && s.len() <= 80 && !s.chars().any(char::is_control),
                    "section must be a short label"
                );
                f.other = s.into();
            }
            f.cut = false;
        }
        Kind::SheetMetal => {
            if let Some(rows) = get(a, "profile") {
                let rows = rows
                    .as_array()
                    .context("profile must be a list of [u, v]")?;
                ensure!((2..=64).contains(&rows.len()), "profile needs 2–64 points");
                f.locations = rows
                    .iter()
                    .map(|row| match row.as_array().map(Vec::as_slice) {
                        Some([u, v]) => Ok([
                            u.as_f64().context("profile values must be numbers")?,
                            v.as_f64().context("profile values must be numbers")?,
                            0.,
                        ]),
                        _ => bail!("each profile point is [u, v]"),
                    })
                    .collect::<Result<_>>()?;
            }
            set(&mut p[0], number(a, "thickness")?);
            set(&mut p[1], number(a, "bend_radius")?);
            set(&mut p[2], number(a, "k_factor")?);
            set(&mut p[3], flag(a, "flat")?.map(|b| f64::from(u8::from(b))));
            set(&mut p[4], flag(a, "flip")?.map(|b| f64::from(u8::from(b))));
            f.cut = false;
        }
        Kind::Hole => {
            set(&mut p[0], number(a, "hole_u")?);
            set(&mut p[1], number(a, "hole_v")?);
            set(&mut p[2], number(a, "diameter")?);
            if let Some(t) = text_arg(a, "hole_type")? {
                p[3] = HOLE_TYPES
                    .iter()
                    .position(|n| n.eq_ignore_ascii_case(t))
                    .with_context(|| format!("unknown hole_type {t}"))?
                    as f64;
            }
            if let Some(size) = text_arg(a, "standard")? {
                let fit = match text_arg(a, "fit")?.unwrap_or("normal") {
                    "close" => 0,
                    "normal" => 1,
                    "loose" => 2,
                    other => bail!("unknown fit {other}"),
                };
                model::hole_standard(p, size, fit).map_err(anyhow::Error::msg)?;
            }
            set(&mut p[4], number(a, "head_diameter")?);
            set(&mut p[5], number(a, "counterbore_depth")?);
        }
        Kind::FillPattern => {
            for (i, key) in ["width", "height", "pitch_u", "pitch_v"].iter().enumerate() {
                set(&mut p[i], number(a, key)?);
            }
        }
        Kind::LinearPattern => {
            if let Some(s) = triple(a, "spacing")? {
                p[..3].copy_from_slice(&s);
            }
        }
        Kind::CircularPattern => {
            if let Some(s) = triple(a, "axis_point")? {
                p[..3].copy_from_slice(&s);
            }
            set(&mut p[3], axis_arg(a, "axis")?);
            set(&mut p[4], number(a, "angle")?);
        }
        Kind::Scale => set(&mut p[0], number(a, "factor")?),
        Kind::VariablePattern => {
            if let Some(s) = text_arg(a, "source")? {
                f.source = s.into();
            }
            if let Some(l) = get(a, "locations") {
                let rows = l
                    .as_array()
                    .context("\"locations\" must be a list of [x, y, z]")?;
                ensure!((1..200).contains(&rows.len()), "give 1 to 199 locations");
                f.locations = rows
                    .iter()
                    .map(|r| {
                        let n: Option<Vec<f64>> = r.as_array().and_then(|x| {
                            x.iter()
                                .map(|v| v.as_f64().filter(|v| v.is_finite()))
                                .collect()
                        });
                        match n.as_deref() {
                            Some([x, y, z]) => Ok([*x, *y, *z]),
                            _ => bail!("each location is [x, y, z]"),
                        }
                    })
                    .collect::<Result<Vec<_>>>()?;
            }
            if let Some(s) = number(a, "scale")? {
                ensure!(s > 0., "scale must be positive");
                f.p[0] = s;
            }
        }
        Kind::InsertPart => {
            if let Some(s) = text_arg(a, "path")? {
                f.source = s.into();
            }
            if let Some(s) = triple(a, "shift")? {
                f.p[..3].copy_from_slice(&s);
            }
        }
        Kind::Body | Kind::MoveBody => {
            if let Some(tol) = number(a, "facet_tolerance")? {
                ensure!(
                    matches!(f.operation.as_str(), "union" | "subtract" | "intersect"),
                    "facet_tolerance requires a Boolean operation"
                );
                ensure!(
                    tol == 0. || (0.001..=1.).contains(&tol),
                    "Invalid facet tolerance"
                );
                p[5] = tol;
            }
            if let Some(s) = triple(a, "shift")? {
                p[..3].copy_from_slice(&s);
            }
            set(&mut p[3], axis_arg(a, "rotate_axis")?);
            set(&mut p[4], number(a, "rotate_angle")?);
        }
        _ => {}
    }
    if let Some(ids) = get(a, "faces") {
        let all = face_list(m);
        let ids = ids.as_array().context("\"faces\" must be a list")?;
        f.locations = ids
            .iter()
            .map(|id| {
                if let Some(s) = id.as_str() {
                    let i: usize = s
                        .strip_prefix('f')
                        .and_then(|n| n.parse().ok())
                        .with_context(|| format!("bad face id {s}"))?;
                    return all
                        .get(i)
                        .map(|f| f.point)
                        .with_context(|| format!("no face {s}; call faces_list again"));
                }
                let p: Vec<f64> = id
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(|x| x.as_f64().filter(|x| x.is_finite()))
                    .collect();
                <[f64; 3]>::try_from(p)
                    .ok()
                    .context("a face is an id like \"f2\" or a point [x,y,z]")
            })
            .collect::<Result<_>>()?;
    }
    if let Some(ids) = get(a, "edges") {
        let all = edge_list(m);
        let ids = ids.as_array().context("\"edges\" must be a list of ids")?;
        ensure!(!ids.is_empty(), "name at least one edge");
        f.edges = ids
            .iter()
            .map(|id| {
                let s = id.as_str().context("edge ids are strings like \"e3\"")?;
                let i: usize = s
                    .strip_prefix('e')
                    .and_then(|n| n.parse().ok())
                    .with_context(|| format!("bad edge id {s}"))?;
                all.get(i)
                    .copied()
                    .with_context(|| format!("no edge {s}; call edges_list again"))
            })
            .collect::<Result<_>>()?;
    }
    Ok(())
}

fn check_feature(features: &[Feature], index: usize) -> Result<()> {
    let f = &features[index];
    ensure!(
        f.amount.is_finite() && f.offset.is_finite() && f.p.iter().all(|x| x.is_finite()),
        "numbers must be finite"
    );
    ensure!(
        features
            .iter()
            .enumerate()
            .all(|(i, g)| i == index || g.name != f.name),
        "another feature is already named {}",
        f.name
    );
    if f.kind == Kind::InsertPart {
        ensure!(!f.source.is_empty(), "give the file to insert in \"path\"");
    }
    if matches!(f.kind, Kind::MoveFace | Kind::Thicken) {
        ensure!(f.locations.len() == 1, "name exactly one face in \"faces\"");
        ensure!(
            f.kind != Kind::Thicken || !f.other.is_empty(),
            "give the new body a name in \"other\""
        );
    }
    if f.kind == Kind::SketchPattern {
        ensure!(
            !f.source.is_empty() && !f.other.is_empty(),
            "choose a source and a sketch"
        );
    }
    if f.kind == Kind::Dome {
        ensure!(f.p[0] > 0., "dome height must be positive");
    }
    if f.kind == Kind::Rib {
        f.rib_outline().map_err(anyhow::Error::msg)?;
    }
    if f.kind == Kind::Member {
        f.member_plan().map_err(anyhow::Error::msg)?;
    }
    if f.kind == Kind::EdgeFlange {
        model::developed(features, index).map_err(anyhow::Error::msg)?;
    }
    if f.kind == Kind::Weld {
        ensure!(!f.other.is_empty(), "name the weldment profile");
    }
    if f.kind == Kind::SheetMetal {
        f.flat().map_err(anyhow::Error::msg)?;
    }
    if f.kind.sketched() {
        ensure!(
            f.shapes.iter().any(|s| s.valid()),
            "{} needs at least one closed profile in \"shapes\"",
            kind_name(f.kind)
        );
    }
    if matches!(f.kind, Kind::Chamfer | Kind::Fillet) {
        ensure!(
            !f.edges.is_empty(),
            "{} needs \"edges\" from edges_list",
            kind_name(f.kind)
        );
    }
    if f.kind.repeats() {
        let source = features[..index].iter().find(|g| g.name == f.source);
        ensure!(
            source.is_some_and(|g| g.kind.sketched() || g.kind == Kind::Hole),
            "\"source\" must name an earlier extrude, revolve, loft, sweep or hole"
        );
        if f.kind != Kind::Mirror {
            ensure!(f.count >= 2, "a pattern needs count of 2 or more");
        }
    }
    let base_needed = !(f.kind.base() && !f.cut);
    let any_before = features[..index]
        .iter()
        .any(|g| !g.suppressed && g.kind.base() && !g.cut);
    ensure!(
        !base_needed || any_before,
        "add a base feature first: an extrude, revolve, loft or sweep boss"
    );
    Ok(())
}

fn find(m: &Model, key: &str) -> Result<usize> {
    if let Some(i) = key.strip_prefix('#').and_then(|n| n.parse::<usize>().ok()) {
        ensure!(i < m.features.len(), "no feature {key}");
        return Ok(i);
    }
    m.features
        .iter()
        .position(|f| f.name == key)
        .with_context(|| format!("no feature named \"{key}\""))
}

fn part_only(m: &Model) -> Result<()> {
    ensure!(
        m.assembly.is_none(),
        "this is an assembly; use doc_new with type part, or open a .rcadm file"
    );
    Ok(())
}

// ------------------------------------------------------------------ tools

/// Run one tool. In bridge mode the window's own state is moved in and out around this call.
pub fn call(m: &mut Model, roots: &Roots, name: &str, a: &Value) -> Result<Vec<Value>> {
    match name {
        "list_formats" => json_content(&formats()),
        "doc_new" => {
            guard_unsaved(m, a)?;
            let assembly = match text_arg(a, "type")?.unwrap_or("part") {
                "part" => None,
                "assembly" => Some(Assembly::default()),
                other => bail!("unknown type {other}"),
            };
            m.replace(vec![], assembly, None);
            m.material = "Steel".into();
            m.density = 7.85;
            m.design = model::Design::default();
            Ok(vec![text(if m.assembly.is_some() {
                "New empty assembly."
            } else {
                "New blank part."
            })])
        }
        "doc_open" => open(m, roots, a),
        "doc_save" => save(m, roots, a),
        "pack_and_go" => {
            let asm = m.assembly.as_ref().context("no assembly is open")?;
            ensure!(
                asm.missing.is_empty(),
                "the assembly is missing components: {}",
                asm.missing.join("; ")
            );
            let overwrite = flag(a, "overwrite")? == Some(true);
            let target = roots.write(
                text_arg(a, "path")?.context("\"path\" is required")?,
                "rcada",
                overwrite,
            )?;
            let (dir, name) = (
                target.parent().context("path needs a folder")?,
                target.file_name().context("path needs a file name")?,
            );
            let files = asm
                .pack(dir, &name.to_string_lossy(), overwrite)
                .map_err(anyhow::Error::msg)?;
            let shown: Vec<_> = files.iter().map(|f| shown(f)).collect();
            Ok(vec![text(format!(
                "Packed {} files: {}.",
                files.len(),
                shown.join(", ")
            ))])
        }
        "doc_inspect" => json_content(&inspect(m)),
        "design_set" => {
            let source = text_arg(a, "source")?;
            let active = text_arg(a, "active")?;
            ensure!(
                source.is_some() || active.is_some(),
                "supply source or active"
            );
            let mut design = m.design.clone();
            if let Some(s) = source {
                design.source = s.into();
                if !design.names().contains(&design.active) {
                    design.active.clear();
                }
            }
            if let Some(s) = active {
                design.active = s.into();
            }
            m.configure(design)?;
            json_content(&inspect(m)["document"]["design"])
        }
        "history_step" => {
            part_only(m)?;
            let redo = match text_arg(a, "direction")?.context("\"direction\" is required")? {
                "undo" => false,
                "redo" => true,
                other => bail!("unknown direction {other}"),
            };
            let (from, to) = if redo {
                (&mut m.redo, &mut m.undo)
            } else {
                (&mut m.undo, &mut m.redo)
            };
            let (features, design) = from.pop().context(if redo {
                "nothing to redo"
            } else {
                "nothing to undo"
            })?;
            m.rollback = None;
            to.push((
                std::mem::replace(&mut m.features, features),
                std::mem::replace(&mut m.design, design),
            ));
            m.dirty = true;
            m.rebuild();
            Ok(vec![text(format!(
                "{} features; {} undo, {} redo left.",
                m.features.len(),
                m.undo.len(),
                m.redo.len()
            ))])
        }
        "feature_add" | "feature_update" if get(a, "path").is_some() => {
            // A derived part may only come from a readable root; store the resolved path.
            let path = roots.read(text_arg(a, "path")?.context("\"path\" must be text")?)?;
            let mut b = a.clone();
            b["path"] = json!(path.to_string_lossy());
            if name == "feature_add" {
                feature_add(m, &b)
            } else {
                feature_update(m, &b)
            }
        }
        "feature_add" => feature_add(m, a),
        "feature_update" => feature_update(m, a),
        "feature_delete" => {
            part_only(m)?;
            let i = find(
                m,
                text_arg(a, "feature")?.context("\"feature\" is required")?,
            )?;
            let name = m.features[i].name.clone();
            if let Some(user) = m
                .features
                .iter()
                .find(|g| g.kind.repeats() && g.source == name)
            {
                bail!(
                    "{} still repeats {name}; delete or change it first",
                    user.name
                );
            }
            let mut features = m.features.clone();
            features.remove(i);
            m.try_commit(features)?;
            Ok(vec![text(format!(
                "Deleted {name}; {} features left.",
                m.features.len()
            ))])
        }
        "feature_move" => {
            part_only(m)?;
            let i = find(
                m,
                text_arg(a, "feature")?.context("\"feature\" is required")?,
            )?;
            let to = whole(a, "to")?.context("\"to\" is required")? as usize;
            ensure!(
                to < m.features.len(),
                "to must be 0 to {}",
                m.features.len() - 1
            );
            let mut features = m.features.clone();
            let f = features.remove(i);
            features.insert(to, f);
            for (k, g) in features.iter().enumerate() {
                if g.kind.repeats() {
                    ensure!(
                        features[..k].iter().any(|s| s.name == g.source),
                        "{} would come before the feature it repeats",
                        g.name
                    );
                }
            }
            m.try_commit(features)?;
            Ok(vec![text(format!("Moved to position {to}."))])
        }
        "rollback_set" => {
            part_only(m)?;
            m.rollback = match get(a, "to") {
                None => None,
                Some(v) => {
                    let n = v
                        .as_u64()
                        .context("\"to\" must be a whole number or null")?
                        as usize;
                    ensure!(
                        n <= m.features.len(),
                        "to must be 0 to {}",
                        m.features.len()
                    );
                    (n < m.features.len()).then_some(n)
                }
            };
            m.rebuild();
            Ok(vec![text(match m.rollback {
                Some(n) => format!("Showing the first {n} of {} features.", m.features.len()),
                None => "Rolled forward to the end.".into(),
            })])
        }
        "faces_list" => {
            part_only(m)?;
            let rows: Vec<Value> = face_list(m)
                .iter()
                .enumerate()
                .map(|(i, f)| json!({"id": format!("f{i}"), "normal": f.normal, "point": f.point, "area": f.area}))
                .collect();
            json_content(&json!({"faces": rows}))
        }
        "edges_list" => {
            part_only(m)?;
            let edges = edge_list(m);
            let rows: Vec<Value> = edges
                .iter()
                .enumerate()
                .map(|(i, e)| {
                    let len = (vec3(e[0]) - vec3(e[1])).length();
                    json!({"id": format!("e{i}"), "from": e[0], "to": e[1], "length": len})
                })
                .collect();
            json_content(&json!({"edges": rows}))
        }
        "study_run" => {
            let (youngs, poisson) = match text_arg(a, "material")? {
                Some(n) => model::elastic(n),
                None => {
                    let y =
                        number(a, "youngs")?.context("youngs is required without a material")?;
                    let p =
                        number(a, "poisson")?.context("poisson is required without a material")?;
                    (y, p)
                }
            };
            let study = model::Study {
                cell: number(a, "cell")?.context("cell is required")?,
                youngs,
                poisson,
                fixed: number(a, "fixed_face")?.context("fixed_face is required")? as usize,
                loaded: number(a, "loaded_face")?.context("loaded_face is required")? as usize,
                force: triple(a, "force")?.context("force [x,y,z] is required")?,
            };
            let out = model::study_solve(&m.tri, &study).map_err(anyhow::Error::msg)?;
            Ok(vec![text(serde_json::to_string_pretty(&json!({
                "elements": out.elements, "nodes": out.nodes, "cell": out.cell,
                "loaded_area": out.loaded_area, "max_displacement": out.max_displacement,
                "max_von_mises": out.max_von_mises, "iterations": out.iterations,
                "residual": out.residual
            }))?)])
        }
        "toolpath" => {
            let job = model::CamJob {
                tool: number(a, "tool")?.unwrap_or(6.),
                stepover: number(a, "stepover")?.unwrap_or(3.),
                stepdown: number(a, "stepdown")?.unwrap_or(2.),
                feed: number(a, "feed")?.unwrap_or(600.),
                plunge: number(a, "plunge")?.unwrap_or(200.),
                clearance: number(a, "clearance")?.unwrap_or(5.),
            };
            let p = model::mill(&m.tri, &job).map_err(anyhow::Error::msg)?;
            Ok(vec![text(format!(
                "{}\n\n(cut {:.0} mm, rapid {:.0} mm, {} levels, {} rows, ~{:.1} min)",
                p.gcode, p.cut_mm, p.rapid_mm, p.levels, p.rows, p.minutes
            ))])
        }
        "mold" => {
            part_only(m)?;
            let part = m.body.as_ref().context("no body")?;
            let axis = number(a, "parting_axis")?.context("parting_axis is required")? as usize;
            if axis > 2 {
                bail!("parting_axis is 0 (x), 1 (y) or 2 (z)")
            }
            let parting = [0., 1., 2.].map(|k| (k == axis as f64) as u8 as f64);
            let offset = number(a, "parting_offset")?.unwrap_or(0.);
            let margin = number(a, "margin")?.context("margin is required")?;
            let shrink = number(a, "shrink")?.unwrap_or(0.);
            let (block, core, cavity, _) =
                model::mold(part, parting, offset, margin, shrink).map_err(anyhow::Error::msg)?;
            let mut out = vec![];
            for (name, solid) in [("block", &block), ("core", &core), ("cavity", &cavity)] {
                let mut part: model::Part = Default::default();
                part.insert(name.to_string(), std::sync::Arc::new(solid.clone()));
                let path = roots.write(&format!("mold-{name}.step"), "step", true)?;
                write_file(&path, model::step_text(&part).as_bytes(), true)?;
                out.push(path);
            }
            Ok(vec![text(serde_json::to_string_pretty(&json!({
                "files": out,
                "block_volume": model::solid_mesh(&block).volume(),
                "core_volume": model::solid_mesh(&core).volume(),
                "cavity_volume": model::solid_mesh(&cavity).volume()
            }))?)])
        }
        "cost_estimate" => {
            ensure!(!m.tri.tris.is_empty(), "there is no body to cost");
            let quantity = number(a, "quantity")?.unwrap_or(1.);
            ensure!(
                quantity >= 1. && quantity.fract() == 0.,
                "quantity is a whole number from 1"
            );
            let c = model::estimate(
                &m.tri,
                &m.material,
                m.density,
                number(a, "price_per_kg")?,
                number(a, "rate_per_hour")?.unwrap_or(60.),
                number(a, "machining_minutes")?,
                number(a, "setup_minutes")?.unwrap_or(30.),
                quantity as usize,
            )
            .map_err(anyhow::Error::msg)?;
            json_content(&json!({
                "material": m.material, "mass_kg": c.mass_kg, "stock_kg": c.stock_kg,
                "machining_minutes": c.minutes, "material_cost": c.material,
                "machining_cost": c.machining, "setup_cost_each": c.setup, "unit_cost": c.unit,
                "total_cost": c.total, "co2_kg_each": c.co2_kg, "energy_mj_each": c.energy_mj
            }))
        }
        "tolerance_stack" => {
            let rows = get(a, "dimensions")
                .and_then(Value::as_array)
                .context("\"dimensions\" is a list of {nominal, plus, minus}")?;
            ensure!((1..=200).contains(&rows.len()), "give 1 to 200 dimensions");
            let dims = rows
                .iter()
                .map(|r| {
                    let n = |k: &str| r.get(k).and_then(Value::as_f64).filter(|x| x.is_finite());
                    let nominal = n("nominal").context("each dimension needs a nominal")?;
                    let plus = n("plus").unwrap_or(0.);
                    let minus = n("minus").unwrap_or(plus);
                    ensure!(
                        plus >= 0. && minus >= 0.,
                        "plus and minus are positive magnitudes"
                    );
                    Ok((nominal, plus, minus))
                })
                .collect::<Result<Vec<_>>>()?;
            let s = model::stack(&dims);
            json_content(&json!({
                "nominal": s[0], "worst_case_min": s[1], "worst_case_max": s[2],
                "rss_min": s[3], "rss_max": s[4]
            }))
        }
        "design_sweep" => {
            part_only(m)?;
            let i = find(
                m,
                text_arg(a, "feature")?.context("\"feature\" is required")?,
            )?;
            let field = text_arg(a, "field")?.unwrap_or("amount");
            let values = get(a, "values")
                .and_then(Value::as_array)
                .context("\"values\" is a list of numbers")?
                .iter()
                .map(|v| {
                    v.as_f64()
                        .filter(|x| x.is_finite())
                        .context("values must be numbers")
                })
                .collect::<Result<Vec<f64>>>()?;
            ensure!((1..=50).contains(&values.len()), "give 1 to 50 values");
            let mut rows = vec![];
            for v in values {
                let mut features = m.features.clone();
                match field {
                    "amount" => features[i].amount = v,
                    "offset" => features[i].offset = v,
                    other => bail!("unknown field {other}; use amount or offset"),
                }
                let (part, errors) = model::rebuild(&features, &mut vec![]);
                let error = errors.into_iter().flatten().next();
                let volume = part
                    .as_ref()
                    .filter(|_| error.is_none())
                    .map(|p| model::mesh(p).volume());
                rows.push(json!({
                    "value": v, "volume_mm3": volume,
                    "mass_g": volume.map(|x| x / 1000. * m.density), "error": error
                }));
            }
            json_content(&json!({"feature": m.features[i].name, "field": field, "results": rows}))
        }
        "macro_run" => {
            let path = roots.read(text_arg(a, "path")?.context("\"path\" is required")?)?;
            let text = std::fs::read_to_string(&path)?;
            ensure!(text.len() <= 1 << 20, "a macro is at most 1 MiB");
            let steps: Vec<Value> = serde_json::from_str(&text)
                .context("a macro is a JSON array of {\"tool\": name, \"arguments\": {...}}")?;
            ensure!(steps.len() <= 1000, "a macro has at most 1000 steps");
            let mut done = vec![];
            for (i, step) in steps.iter().enumerate() {
                let tool = step
                    .get("tool")
                    .and_then(Value::as_str)
                    .with_context(|| format!("step {} has no tool name", i + 1))?;
                ensure!(tool != "macro_run", "macros cannot run macros");
                let args = step.get("arguments").cloned().unwrap_or_else(|| json!({}));
                validate(tool, &args, false)
                    .map_err(|e| anyhow::anyhow!("step {} ({tool}): {e}", i + 1))?;
                call(m, roots, tool, &args).with_context(|| {
                    format!(
                        "step {} ({tool}) failed; the {} steps before it stay applied",
                        i + 1,
                        i
                    )
                })?;
                done.push(tool.to_owned());
            }
            json_content(&json!({"steps": done.len(), "tools": done}))
        }
        "mass_set" => {
            if let Some(name) = text_arg(a, "material")? {
                let d = model::MATERIALS
                    .iter()
                    .find(|(n, _)| *n == name)
                    .map(|(_, d)| *d)
                    .with_context(|| format!("unknown material {name}"))?;
                m.material = name.to_owned();
                m.density = d;
                Ok(vec![text(format!("Material set to {name} ({d} g/cm³)."))])
            } else {
                m.density = number(a, "density")?
                    .filter(|d| *d > 0. && *d <= 30.)
                    .context("density must be above 0 and at most 30")?;
                m.material = "Custom".into();
                Ok(vec![text(format!("Density set to {} g/cm³.", m.density))])
            }
        }
        "view_set" => view_set(m, a),
        "render_preview" => Ok(vec![image_content(&preview(
            m,
            max_side(a)?,
            number(a, "explode")?.unwrap_or(0.),
        )?)]),
        "assembly_insert" => {
            let asm = m
                .assembly
                .as_mut()
                .context("no assembly is open; call doc_new with type assembly")?;
            let path = roots.read(text_arg(a, "path")?.context("\"path\" is required")?)?;
            ensure!(
                m.path
                    .as_ref()
                    .and_then(|p| std::fs::canonicalize(p).ok())
                    .as_ref()
                    != Some(&path),
                "an assembly cannot contain itself"
            );
            let comp = Comp::load_variant(&path, text_arg(a, "configuration")?)
                .map_err(anyhow::Error::msg)?;
            let name = comp.name.clone();
            asm.comps.push(comp);
            asm.selected = Some(asm.comps.len() - 1);
            m.dirty = true;
            m.rebuild();
            m.fit();
            Ok(vec![text(format!(
                "Inserted {name} as #{}.",
                m.assembly.as_ref().map_or(0, |a| a.comps.len() - 1)
            ))])
        }
        "assembly_place" => {
            let i = component(m, a)?;
            let pos = triple(a, "position")?;
            let axis = axis_arg(a, "axis")?;
            let angle = number(a, "angle")?;
            let visible = flag(a, "visible")?;
            let asm = m.assembly.as_mut().context("no assembly is open")?;
            let c = &mut asm.comps[i];
            let prior = c.clone();
            if let Some(active) = text_arg(a, "configuration")? {
                c.select_variant(active).map_err(anyhow::Error::msg)?;
            }
            if let Some(p) = pos {
                c.pos = p;
            }
            if let Some(x) = axis {
                c.axis = x as usize;
            }
            if let Some(x) = angle {
                c.angle = x;
            }
            if let Some(v) = visible {
                c.visible = v;
            }
            let name = c.name.clone();
            if let Err(e) = asm.solve_mates() {
                let c = &mut asm.comps[i];
                *c = prior;
                bail!("{e}");
            }
            m.dirty = true;
            m.rebuild();
            Ok(vec![text(format!("Placed {name}."))])
        }
        "assembly_mate" => {
            let child = component(m, a)?;
            let mode = text_arg(a, "mode")?.context("mode required")?;
            let parent = if mode == "clear" {
                child
            } else {
                component(m, &json!({"component":a["parent"]}))?
            };
            let gap = number(a, "gap")?.unwrap_or(0.);
            let points = [triple(a, "child_point")?, triple(a, "parent_point")?];
            let datum = mode == "point"
                || mode.starts_with("distance_")
                || mode.starts_with("limit_")
                || mode.starts_with("slot_")
                || mode.starts_with("symmetric_")
                || mode == "width"
                || mode == "path";
            ensure!(
                points.iter().all(|p| p.is_some() == datum),
                "provide both local points for datum mates only"
            );
            ensure!(mode != "clear" || gap == 0., "clear accepts no gap");
            if mode == "width" || mode == "path" {
                ensure!(
                    triple(a, "parent_point2")?.is_some(),
                    "width and path mates need a second parent point"
                );
            }
            let asm = m.assembly.as_mut().context("no assembly")?;
            if mode == "face" || mode == "angle" || mode == "tangent" {
                let cf = whole(a, "child_face")?.unwrap_or(0) as usize;
                let pf = whole(a, "parent_face")?.unwrap_or(0) as usize;
                match mode {
                    "angle" => asm
                        .angle_mate(child, parent, cf, pf, number(a, "angle")?.unwrap_or(90.))
                        .map_err(anyhow::Error::msg)?,
                    "tangent" => asm
                        .tangent_mate(child, parent, cf, pf)
                        .map_err(anyhow::Error::msg)?,
                    _ => asm
                        .face_mate(child, parent, cf, pf, gap)
                        .map_err(anyhow::Error::msg)?,
                };
            } else if mode == "width" || mode == "path" {
                let cp = triple(a, "child_point")?.unwrap_or_default();
                let pp1 = triple(a, "parent_point")?.unwrap_or_default();
                let pp2 = triple(a, "parent_point2")?.unwrap_or_default();
                if mode == "width" {
                    asm.width_mate(child, parent, cp, pp1, pp2)
                        .map_err(anyhow::Error::msg)?;
                } else {
                    asm.path_mate(child, parent, cp, pp1, pp2)
                        .map_err(anyhow::Error::msg)?;
                }
            } else if mode == "concentric" {
                asm.concentric_mate_with(
                    child,
                    parent,
                    whole(a, "child_cylinder")?.map(|v| v as usize),
                    whole(a, "parent_cylinder")?.map(|v| v as usize),
                )
                .map_err(anyhow::Error::msg)?;
            } else {
                asm.mate_points(
                    child,
                    parent,
                    mode,
                    gap,
                    points.map(Option::unwrap_or_default),
                )
                .map_err(anyhow::Error::msg)?;
            }
            m.dirty = true;
            m.rebuild();
            Ok(vec![text(format!("Updated mates for #{child}."))])
        }
        "assembly_explode" => {
            let i = component(m, a)?;
            let offset = triple(a, "offset")?.context("offset required")?;
            ensure!(
                offset.iter().all(|v| v.abs() <= 1e6),
                "offset must be within 1,000,000 mm"
            );
            let asm = m.assembly.as_mut().context("no assembly is open")?;
            asm.comps[i].blast = offset;
            m.dirty = true;
            m.rebuild();
            Ok(vec![text(format!("Set the exploded-view step of #{i}."))])
        }
        "assembly_remove" => {
            let i = component(m, a)?;
            let asm = m.assembly.as_mut().context("no assembly is open")?;
            let c = asm.remove_component(i);
            m.dirty = true;
            m.rebuild();
            Ok(vec![text(format!("Removed {}.", c.name))])
        }
        "assembly_check" => {
            let asm = m.assembly.as_ref().context("no assembly is open")?;
            Ok(vec![text(asm.interference())])
        }
        "doc_export" => export(m, roots, a),
        other => bail!("{other} is not available here"),
    }
}

fn guard_unsaved(m: &Model, a: &Value) -> Result<()> {
    ensure!(
        !m.dirty || flag(a, "discard")? == Some(true),
        "the document has unsaved changes; save it with doc_save, or pass discard=true to throw them away"
    );
    Ok(())
}

fn component(m: &Model, a: &Value) -> Result<usize> {
    let asm = m.assembly.as_ref().context("no assembly is open")?;
    let key = text_arg(a, "component")?.context("\"component\" is required")?;
    if let Some(i) = key.strip_prefix('#').and_then(|n| n.parse::<usize>().ok()) {
        ensure!(i < asm.comps.len(), "no component {key}");
        return Ok(i);
    }
    let hits: Vec<usize> = asm
        .comps
        .iter()
        .enumerate()
        .filter(|(_, c)| c.name.eq_ignore_ascii_case(key))
        .map(|(i, _)| i)
        .collect();
    match hits.as_slice() {
        [i] => Ok(*i),
        [] => bail!("no component named \"{key}\""),
        _ => bail!("several components are named \"{key}\"; use #index from doc_inspect"),
    }
}

fn open(m: &mut Model, roots: &Roots, a: &Value) -> Result<Vec<Value>> {
    guard_unsaved(m, a)?;
    let path = roots.read(text_arg(a, "path")?.context("\"path\" is required")?)?;
    let linked = if crate::import::ext(&path) == "rcadd" {
        Some(crate::drawing::Options::read(&path).map_err(anyhow::Error::msg)?)
    } else {
        None
    };
    let path = if let Some((source, _, _)) = &linked {
        ensure!(
            roots.contains(source),
            "drawing source missing or outside read roots"
        );
        source.clone()
    } else {
        path
    };
    match crate::import::ext(&path).as_str() {
        "rcadm" => {
            let text = std::fs::read_to_string(&path)?;
            let (features, design) = model::Design::load(&text).map_err(anyhow::Error::msg)?;
            for f in features.iter().filter(|f| f.kind == Kind::InsertPart) {
                ensure!(
                    roots.contains(Path::new(&f.source)),
                    "the inserted part {} is outside the read roots",
                    f.source
                );
            }
            m.replace(features, None, Some(path));
            m.design = design.clone();
            m.material = design.material;
            m.density = design.density;
        }
        "rcada" => {
            let text = std::fs::read_to_string(&path)?;
            let (asm, _) = Assembly::from_text_checked(&text, &path, |p| roots.contains(p))
                .map_err(anyhow::Error::msg)?;
            m.replace(vec![], Some(asm), Some(path));
        }
        "sldprt" | "sldasm" | "step" | "stp" => {
            let asm = crate::import::geometry(&path).map_err(anyhow::Error::msg)?;
            m.replace(vec![], Some(asm), Some(path));
        }
        "slddrw" => bail!("drawings are images; RCAD Modeler does not open them over MCP"),
        other => bail!("unsupported file type .{other}"),
    }
    if let Some((_, options, density)) = linked {
        m.drawing = options;
        m.density = density;
    }
    json_content(&summary(m))
}

fn save(m: &mut Model, roots: &Roots, a: &Value) -> Result<Vec<Value>> {
    let asm = m.assembly.is_some();
    if let Some(asm) = &m.assembly {
        ensure!(
            asm.missing.is_empty(),
            "the assembly is missing components: {}",
            asm.missing.join("; ")
        );
    }
    let overwrite = flag(a, "overwrite")? == Some(true);
    let path = roots.write(
        text_arg(a, "path")?.context("\"path\" is required")?,
        if asm { "rcada" } else { "rcadm" },
        overwrite,
    )?;
    let body = match &m.assembly {
        Some(asm) => asm.to_text(),
        None => {
            m.design.material = m.material.clone();
            m.design.density = m.density;
            m.design.save(&m.features)
        }
    };
    write_file(&path, body.as_bytes(), overwrite)?;
    m.path = Some(path.clone());
    m.dirty = false;
    Ok(vec![text(format!("Saved {}.", shown(&path)))])
}

fn feature_add(m: &mut Model, a: &Value) -> Result<Vec<Value>> {
    part_only(m)?;
    let kind = text_arg(a, "kind")?.context("\"kind\" is required")?;
    let kind = KINDS
        .iter()
        .find(|(n, _)| *n == kind)
        .map(|(_, k)| *k)
        .with_context(|| format!("unknown kind {kind}"))?;
    let cut = flag(a, "cut")?.unwrap_or(kind == Kind::Hole);
    let probe = Feature::new(kind, cut, 0);
    let mut number = m
        .features
        .iter()
        .filter(|g| g.label() == probe.label())
        .count()
        + 1;
    let mut f = Feature::new(kind, cut, number);
    while m.features.iter().any(|g| g.name == f.name) {
        number += 1;
        f = Feature::new(kind, cut, number);
    }
    if let Some(last) = m.features.last() {
        f.plane = last.plane;
    }
    if kind.repeats() {
        if kind != Kind::FillPattern {
            f.plane = Plane::Right;
        }
        f.source = m
            .features
            .iter()
            .rev()
            .find(|g| g.kind.sketched() || g.kind == Kind::Hole)
            .map(|g| g.name.clone())
            .unwrap_or_default();
    }
    apply_params(m, &mut f, a)?;
    let mut features = m.features.clone();
    features.push(f);
    check_feature(&features, features.len() - 1)?;
    m.try_commit(features)?;
    m.fit();
    json_content(&json!({"added": feature_json(m, m.features.len() - 1)}))
}

fn feature_update(m: &mut Model, a: &Value) -> Result<Vec<Value>> {
    part_only(m)?;
    let i = find(
        m,
        text_arg(a, "feature")?.context("\"feature\" is required")?,
    )?;
    let mut f = m.features[i].clone();
    let old = f.name.clone();
    apply_params(m, &mut f, a)?;
    let mut features = m.features.clone();
    for child in &mut features[i + 1..] {
        if child.source == old && f.name != old {
            child.source = f.name.clone();
        }
    }
    features[i] = f;
    check_feature(&features, i)?;
    m.try_commit(features)?;
    json_content(&json!({"updated": feature_json(m, i)}))
}

fn view_set(m: &mut Model, a: &Value) -> Result<Vec<Value>> {
    if let Some(name) = text_arg(a, "style")? {
        m.style = *MeshStyle::ALL
            .iter()
            .find(|s| format!("{s:?}").eq_ignore_ascii_case(name))
            .with_context(|| format!("unknown style {name}"))?;
    }
    if let Some(bg) = text_arg(a, "background")? {
        m.background = match bg.to_ascii_lowercase().as_str() {
            "dark" => Background::Dark,
            "black" => Background::Black,
            "gray" | "grey" => Background::Gray,
            "white" => Background::White,
            _ => bail!("unknown background {bg}"),
        };
    }
    let mut direction = None;
    if let Some(p) = text_arg(a, "preset")? {
        direction = Some(
            PRESETS
                .iter()
                .find(|(n, _)| n.eq_ignore_ascii_case(p))
                .map(|(_, d)| *d)
                .with_context(|| format!("unknown preset {p}"))?,
        );
    }
    if let Some(d) = triple(a, "direction")? {
        ensure!(direction.is_none(), "give preset or direction, not both");
        ensure!(
            d.iter().any(|x| x.abs() > 1e-12),
            "direction must not be all zero"
        );
        direction = Some(d);
    }
    if let Some(d) = direction {
        m.view.look_along(vec3(d));
    }
    if flag(a, "fit")?.unwrap_or(direction.is_some()) {
        m.fit();
    }
    if let Some(z) = number(a, "zoom")? {
        ensure!(z > 0., "zoom must be above 0");
        m.view.height /= z;
    }
    json_content(&camera(m))
}

/// Width and height with the longest side `side`, keeping the proportions of `size`.
pub fn fit_side((w, h): (u32, u32), side: u32) -> (u32, u32) {
    let (w, h, s) = (w.max(1) as u64, h.max(1) as u64, side as u64);
    if w >= h {
        (s as u32, ((s * h + w / 2) / w).max(1) as u32)
    } else {
        (((s * w + h / 2) / h).max(1) as u32, s as u32)
    }
}

pub fn preview(m: &Model, side: u32, explode: f64) -> Result<Vec<u8>> {
    ensure!(
        !m.tri.tris.is_empty() || m.assembly.as_ref().is_some_and(|a| !a.comps.is_empty()),
        "there is no geometry to render yet"
    );
    let mut meshes = m.meshes();
    if let (Some(asm), true) = (&m.assembly, explode != 0.) {
        for (i, (c, mesh)) in asm
            .comps
            .iter()
            .filter(|c| c.visible)
            .zip(&mut meshes)
            .enumerate()
        {
            let shift = asm.explode_shift(i, c, explode);
            for p in &mut mesh.points {
                for k in 0..3 {
                    p[k] += shift[k];
                }
            }
        }
    }
    let (w, h) = fit_side(m.size, side);
    png(&crate::render_meshes(
        &meshes,
        m.style,
        &m.view,
        w,
        h,
        m.background.rgba(),
    )?)
}

pub fn png(img: &image::RgbaImage) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    img.write_to(
        &mut std::io::Cursor::new(&mut bytes),
        image::ImageFormat::Png,
    )?;
    Ok(bytes)
}

/// Write beside the target, then move into place, so a failure leaves nothing half-written.
pub(crate) fn write_file(path: &Path, bytes: &[u8], overwrite: bool) -> Result<()> {
    let mut temp = tempfile::NamedTempFile::new_in(path.parent().context("no folder")?)?;
    std::io::Write::write_all(&mut temp, bytes)?;
    if overwrite {
        temp.persist(path)?;
    } else {
        temp.persist_noclobber(path)?;
    }
    Ok(())
}

fn export(m: &mut Model, roots: &Roots, a: &Value) -> Result<Vec<Value>> {
    let format = text_arg(a, "format")?.context("\"format\" is required")?;
    ensure!(
        (matches!(format, "dxf" | "pdf" | "rcadd") && a.get("feature").is_none())
            || [
                "section",
                "show_hidden",
                "scale",
                "views",
                "dimensions",
                "notes"
            ]
            .iter()
            .all(|k| a.get(*k).is_none()),
        "drawing settings require DXF or rcadd"
    );
    let options = m.drawing.clone().update(a).map_err(anyhow::Error::msg)?;
    let ext = match format {
        "rcadd" => "rcadd",
        "flat_dxf" => "dxf",
        "cutlist_csv" => "csv",
        "stl" => "stl",
        "step" => "step",
        "dxf" => "dxf",
        "pdf" => "pdf",
        "png" => "png",
        "bom_csv" => "csv",
        other => bail!("unknown format {other}"),
    };
    let overwrite = flag(a, "overwrite")? == Some(true);
    let path = roots.write(
        text_arg(a, "path")?.context("\"path\" is required")?,
        ext,
        overwrite,
    )?;
    m.ready()?;
    let bytes = match format {
        "png" => preview(m, max_side(a)?, number(a, "explode")?.unwrap_or(0.))?,
        "step" => {
            let body = m.body.as_ref().context(
                "only a part with a body exports as STEP; assemblies export as STL or DXF",
            )?;
            model::step_text(body).into_bytes()
        }
        "cutlist_csv"
            if text_arg(a, "feature")?.is_none()
                && m.features
                    .iter()
                    .any(|f| f.kind == Kind::Member && !f.suppressed) =>
        {
            model::member_cut_csv(&m.features, m.density).into_bytes()
        }
        "cutlist_csv" => {
            let f = match text_arg(a, "feature")? {
                Some(name) => &m.features[find(m, name)?],
                None => m
                    .features
                    .iter()
                    .find(|f| f.kind == Kind::Weld && !f.suppressed)
                    .context("the part has no weldment cut list")?,
            };
            ensure!(
                !f.other.is_empty(),
                "set a profile label on the weldment feature"
            );
            model::cut_list_csv(f, &m.tri).into_bytes()
        }
        "flat_dxf" => {
            let i = match text_arg(a, "feature")? {
                Some(name) => find(m, name)?,
                None => m
                    .features
                    .iter()
                    .position(|f| f.kind == Kind::SheetMetal && !f.suppressed)
                    .context("the part has no sheet-metal feature")?,
            };
            let flat = model::developed(&m.features, i).map_err(anyhow::Error::msg)?;
            model::flat_dxf(&flat, &m.features[i].name).into_bytes()
        }
        _ if m.tri.tris.is_empty() => bail!("there is no body yet; add a feature first"),
        "stl" => match number(a, "decimate")? {
            Some(cell) => {
                ensure!(cell > 0., "decimate is a positive cell size in mm");
                let coarse = model::decimated(&m.tri, cell);
                ensure!(
                    !coarse.tris.is_empty(),
                    "that cell size collapses the whole mesh"
                );
                crate::stl_bytes(&coarse)
            }
            None => crate::stl_bytes(&m.tri),
        },
        "rcadd" => {
            ensure!(!m.dirty, "save the model before linking a drawing");
            options
                .link(
                    &path,
                    m.path.as_deref().context("save the model first")?,
                    m.density,
                )
                .map_err(anyhow::Error::msg)?
                .into_bytes()
        }
        "dxf" => {
            crate::drawing::dxf(&m.tri, &m.name(), m.density, &m.material, options).into_bytes()
        }
        "pdf" => crate::drawing::pdf(&crate::drawing::dxf(
            &m.tri,
            &m.name(),
            m.density,
            &m.material,
            options,
        )),
        _ => bom_csv(m).into_bytes(),
    };
    write_file(&path, &bytes, overwrite)?;
    Ok(vec![text(format!(
        "Wrote {} ({} bytes).",
        shown(&path),
        bytes.len()
    ))])
}

fn bom_csv(m: &Model) -> String {
    let mut rows: std::collections::BTreeMap<String, (usize, f64, f64)> = Default::default();
    match &m.assembly {
        Some(asm) => {
            for c in &asm.comps {
                let e = rows
                    .entry(c.label())
                    .or_insert((0, c.tri.volume().abs(), c.density));
                e.0 += 1;
                e.2 = c.density;
            }
        }
        None => {
            rows.insert(m.name(), (1, m.tri.volume().abs(), m.density));
        }
    }
    let mut csv = String::from("Item,Part,Qty,Volume each (mm3),Mass each (g)\n");
    for (i, (name, (qty, volume, density))) in rows.iter().enumerate() {
        csv += &format!(
            "{},\"{}\",{qty},{volume:.3},{:.3}\n",
            i + 1,
            name.replace('"', "\"\""),
            volume / 1000. * density
        );
    }
    csv
}

// ------------------------------------------------------------------ reports

fn formats() -> Value {
    json!({
        "open": ["rcadm", "rcada","rcadd", "sldprt", "sldasm", "step", "stp"],
        "save": ["rcadm", "rcada"],
        "export": ["stl", "step", "dxf", "pdf","flat_dxf","cutlist_csv","rcadd", "png", "csv"],
    })
}

fn camera(m: &Model) -> Value {
    let v = &m.view;
    json!({"target": [v.target.x, v.target.y, v.target.z], "direction": [v.direction.x, v.direction.y, v.direction.z], "height": v.height, "twist": v.twist})
}

fn named_params(f: &Feature, tri: &TriMesh, all: &[Feature], index: usize) -> Value {
    let flat_pattern = || {
        model::developed(all, index).ok().map(|b|json!({"length":b.length,"width":b.width,"bends":b.bends.iter().map(|x|json!({"angle":x.angle,"position":x.position,"allowance":x.allowance})).collect::<Vec<_>>()}))
    };
    let p = &f.p;
    let axis = |x: f64| ["x", "y", "z"][(x as usize).min(2)];
    match f.kind {
        Kind::Loft if f.has_sections() => {
            json!({"profiles":f.shapes.len(),"spacing":f.amount/(f.shapes.len()-1) as f64})
        }
        Kind::Loft => json!({"end_scale": p[0], "end_shift_u": p[1], "end_shift_v": p[2]}),
        Kind::Sweep if !f.locations.is_empty() => {
            json!({"path_points":f.locations,"subdivisions":p[3] as usize,"twist":p[4]})
        }
        Kind::Sweep => json!({"travel_u": p[1], "travel_v": p[2]}),
        Kind::Hole => {
            json!({"hole_u": p[0], "hole_v": p[1], "diameter": p[2], "hole_type": HOLE_TYPES[(p[3] as usize).min(4)], "head_diameter": p[4], "counterbore_depth": p[5], "thread": model::thread_note(p)})
        }
        Kind::LinearPattern => {
            json!({"spacing": [p[0], p[1], p[2]], "count": f.count, "source": f.source})
        }
        Kind::CircularPattern => {
            json!({"axis_point": [p[0], p[1], p[2]], "axis": axis(p[3]), "angle": p[4], "count": f.count, "source": f.source})
        }
        Kind::FillPattern => {
            json!({"width":p[0],"height":p[1],"pitch_u":p[2],"pitch_v":p[3],"source":f.source})
        }
        Kind::TablePattern | Kind::CurvePattern => {
            json!({"locations":f.locations,"source":f.source,"count":if f.kind==Kind::TablePattern{f.locations.len()+1}else{f.count}})
        }
        Kind::SheetMetal => {
            json!({"profile":f.locations.iter().map(|q|[q[0],q[1]]).collect::<Vec<_>>(),"thickness":p[0],"bend_radius":p[1],"k_factor":p[2],"flat":p[3]!=0.,"flip":p[4]!=0.,
                "flat_pattern":flat_pattern()})
        }
        Kind::Member => {
            let plan = f.member_plan().unwrap_or_default();
            let rows = model::member_cut_list(std::slice::from_ref(f));
            json!({"member_profile":model::PROFILES[(p[0] as usize).min(3)],"size":[p[1],p[2]],"wall":p[3],"closed":p[4]!=0.,"roll":p[5],"path_points":f.locations,
                "label":f.member_label(),"bodies":(1..=plan.len()).map(|i|format!("{}-{i}",f.target)).collect::<Vec<_>>(),
                "total_length_mm":plan.iter().map(|s|s.length).sum::<f64>(),
                "cut_list":rows.iter().map(|r|json!({"qty":r.qty,"length_mm":r.length})).collect::<Vec<_>>()})
        }
        Kind::VariablePattern => {
            json!({"source":f.source,"scale":p[0],"locations":f.locations})
        }
        Kind::InsertPart => {
            json!({"path":f.source,"shift":[p[0],p[1],p[2]]})
        }
        Kind::MoveFace | Kind::Thicken | Kind::Heal => {
            json!({"faces":f.locations,"other":f.other})
        }
        Kind::SketchPattern => {
            json!({"source":f.source,"sketch":f.other})
        }
        Kind::Dome => {
            json!({"dome_height":p[0]})
        }
        Kind::Rib => {
            json!({"profile":f.locations.iter().map(|q|[q[0],q[1]]).collect::<Vec<_>>(),"rib_depth":p[0],"thickness":f.amount,"rib_side":p[4]!=0.})
        }
        Kind::EdgeFlange => {
            json!({"source":f.source,"height":f.amount,"edge_angle":p[1],"edge_end":if p[2]!=0.{"start"}else{"end"},"flat_pattern":flat_pattern()})
        }
        Kind::Weld => {
            let members = model::cut_list(tri);
            json!({"profile":f.other,"members":members.iter().map(|x|json!({"qty":x.count,"length_mm":x.length,"total_mm":x.total})).collect::<Vec<_>>()})
        }
        Kind::Mirror => json!({"source": f.source}),
        Kind::Body => {
            json!({"operation":f.operation,"facet_tolerance":p[5],"other":f.other,"shift":[p[0],p[1],p[2]],"rotate_axis":axis(p[3]),"rotate_angle":p[4]})
        }
        Kind::Scale => json!({"factor": p[0]}),
        Kind::MoveBody => {
            json!({"shift": [p[0], p[1], p[2]], "rotate_axis": axis(p[3]), "rotate_angle": p[4]})
        }
        Kind::Chamfer | Kind::Fillet => json!({"edge_count": f.edges.len()}),
        _ => json!({}),
    }
}

fn feature_json(m: &Model, i: usize) -> Value {
    let f = &m.features[i];
    json!({
        "index": i,
        "name": f.name,
        "kind": kind_name(f.kind),"target":f.target,"new_body":f.new_body,
        "label": f.label(),
        "cut": f.cut,
        "plane": plane_name(f.plane),
        "offset": f.offset,
        "amount": f.amount,
        "reverse": f.reverse,
        "mid": f.mid,
        "axis_v": f.axis_v,
        "suppressed": f.suppressed,
        "constraint_status":if f.relations.is_empty(){None}else{f.clone().solve_relations().ok().map(|s|json!({"free_coordinates":s.free,"redundant":s.redundant,"residual":s.residual}))},
        "relations": f.relations,"shapes": f.shapes.iter().map(shape_json).collect::<Vec<_>>(),
        "params": named_params(f, &m.tri, &m.features, i),
        "error": m.errors.get(i).cloned().flatten(),
    })
}

fn summary(m: &Model) -> Value {
    json!({
        "type": if m.assembly.is_some() { "assembly" } else { "part" },
        "name": m.name(),
        "path": m.path.as_deref().map(shown),
        "features": m.features.len(),
        "components": m.assembly.as_ref().map(|a| a.comps.len()),
        "missing": m.assembly.as_ref().map(|a| a.missing.clone()),
    })
}

pub fn inspect(m: &Model) -> Value {
    let body = (!m.tri.tris.is_empty()).then(|| {
        let (lo, hi) = m.tri.bounds().unwrap_or_default();
        let volume = m.tri.volume().abs();
        json!({
            "solid": m.body.is_some(),"names":m.body.as_ref().map(|p|p.keys().collect::<Vec<_>>()),
            "triangles": m.tri.tris.len(),
            "volume_mm3": volume,
            "surface_area_mm2": m.tri.area(),
            "bounds": {"min": lo, "max": hi, "size": [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]]},
            "centroid": m.tri.centroid(),
            "mass_g": volume / 1000. * m.density,
        })
    });
    let comps: Option<Vec<Value>> = m.assembly.as_ref().map(|a| {
        a.comps
            .iter()
            .enumerate()
            .map(|(i, c)| {
                json!({
                    "id": format!("#{i}"),
                    "name": c.name,
                    "configuration":c.variant.as_ref().map(|v|&v.1.active), "configurations":c.variant.as_ref().map(|v|v.1.names()),
                    "path": shown(&c.path),
                    "reference": crate::import::foreign(&c.path),
                    "position": c.pos,
                    "explode_step": c.blast,
                    "axis": AXES[c.axis.min(2)],
                    "angle": c.angle,
                    "visible": c.visible,
                    "cylinder": c.cylinder().map(|(axis, point)| json!({"axis": axis, "point": point})),
                    "cylinders": c.cylinders().iter().take(32).enumerate().map(|(n, y)| json!({"id": n, "axis": y.axis, "point": y.point, "radius": y.radius})).collect::<Vec<_>>(),
                    "faces": c.faces().iter().take(16).map(|f|json!({"normal":f.normal,"area":f.area})).collect::<Vec<_>>(),
                })
            })
            .collect()
    });
    json!({"document": {
        "type": if m.assembly.is_some() { "assembly" } else { "part" },
        "name": m.name(),
        "path": m.path.as_deref().map(shown),
        "dirty": m.dirty,
        "features": (0..m.features.len()).map(|i| feature_json(m, i)).collect::<Vec<_>>(),
        "rollback": m.rollback,
        "design":m.assembly.is_none().then(||json!({"active":if m.design.active.is_empty(){"Default"}else{&m.design.active},"source":m.design.source,"configurations":m.design.names()})),
        "history": {"undo": m.undo.len(), "redo": m.redo.len()},
        "body": body,
        "components": comps,
        "mates":m.assembly.as_ref().map(|a|a.mates.iter().map(|mate|json!({"component":format!("#{}",mate.child),"parent":format!("#{}",mate.parent),"mode":mate.mode(),"gap":mate.gap,"child_point":mate.datum().then_some(mate.points[0]),"parent_point":mate.datum().then_some(mate.points[1]),"parent_point2":(mate.mode()=="width"||mate.mode()=="path").then_some(mate.points[2])})).collect::<Vec<_>>()),
        "missing": m.assembly.as_ref().map(|a| a.missing.clone()),
        "density_g_cm3": m.density,"material":m.material,"drawing":m.drawing.json(),
        "display": {"style": format!("{:?}", m.style), "background": m.background.name()},
        "camera": camera(m),
    }})
}

pub fn resources() -> Value {
    json!([
        {"uri": "rcad://document", "name": "document", "title": "Open document", "description": "The session's document, as doc_inspect reports it", "mimeType": "application/json"},
        {"uri": "rcad://formats", "name": "formats", "title": "Supported formats", "description": "File types RCAD Modeler opens, saves and exports", "mimeType": "application/json"}
    ])
}

pub fn read_resource(m: &Model, uri: &str) -> Result<Value> {
    let body = match uri {
        "rcad://document" => inspect(m),
        "rcad://formats" => formats(),
        _ => bail!("unknown resource {uri}"),
    };
    Ok(
        json!({"contents": [{"uri": uri, "mimeType": "application/json", "text": serde_json::to_string_pretty(&body)?}]}),
    )
}

// ------------------------------------------------------------------ content

pub fn text(s: impl Into<String>) -> Value {
    json!({"type": "text", "text": s.into()})
}

pub fn json_content(v: &Value) -> Result<Vec<Value>> {
    Ok(vec![text(serde_json::to_string_pretty(v)?)])
}

pub fn image_content(png: &[u8]) -> Value {
    json!({"type": "image", "data": base64(png), "mimeType": "image/png"})
}

/// A tool result that reports a failure to the agent.
pub fn failure(message: String) -> Value {
    json!({"content": [text(message)], "isError": true})
}

fn base64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        s.push(T[(n >> 18 & 63) as usize] as char);
        s.push(T[(n >> 12 & 63) as usize] as char);
        s.push(if c.len() > 1 {
            T[(n >> 6 & 63) as usize] as char
        } else {
            '='
        });
        s.push(if c.len() > 2 {
            T[(n & 63) as usize] as char
        } else {
            '='
        });
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(m: &mut Model, roots: &Roots, name: &str, args: Value) -> Result<Value> {
        validate(name, &args, false).map_err(anyhow::Error::msg)?;
        let content = call(m, roots, name, &args)?;
        let t = content[0]["text"].as_str().unwrap_or_default();
        Ok(serde_json::from_str(t).unwrap_or_else(|_| json!(t)))
    }

    #[test]
    fn design_configurations_drive_geometry_history_and_component_variants() {
        let out = tempfile::tempdir().unwrap();
        let roots = Roots::new(&[out.path().into()], Some(out.path())).unwrap();
        let mut m = Model::default();
        run(&mut m,&roots,"feature_add",json!({"kind":"extrude","name":"Plate","plane":"top","amount":1,"shapes":[{"type":"rect","x":0,"y":0,"w":40,"h":20}]})).unwrap();
        let source = "Plate.amount = depth\nPlate.width = 2 * Plate.height\nPlate.height = max(10, 4*depth)\n[Light]\ndepth = 3\n[Heavy]\ndepth = sqrt(64)";
        run(
            &mut m,
            &roots,
            "design_set",
            json!({"source":source,"active":"Light"}),
        )
        .unwrap();
        assert!((m.tri.volume() - 864.).abs() < 0.001);
        run(&mut m, &roots, "design_set", json!({"active":"Heavy"})).unwrap();
        assert!((m.tri.volume() - 16384.).abs() < 0.001);
        run(&mut m, &roots, "history_step", json!({"direction":"undo"})).unwrap();
        assert_eq!(m.design.active, "Light");
        assert!(
            run(
                &mut m,
                &roots,
                "feature_update",
                json!({"feature":"Plate","amount":7})
            )
            .is_err()
        );
        assert!(
            run(
                &mut m,
                &roots,
                "design_set",
                json!({"source":"Plate.amount = 1/0"})
            )
            .is_err()
        );
        assert_eq!(m.redo.len(), 1);
        run(&mut m, &roots, "history_step", json!({"direction":"redo"})).unwrap();
        assert_eq!(m.design.active, "Heavy");
        run(&mut m, &roots, "doc_save", json!({"path":"p.rcadm"})).unwrap();
        run(&mut m, &roots, "doc_new", json!({"type":"assembly"})).unwrap();
        for name in ["Light", "Heavy"] {
            run(
                &mut m,
                &roots,
                "assembly_insert",
                json!({"path":"p.rcadm","configuration":name}),
            )
            .unwrap();
        }
        run(
            &mut m,
            &roots,
            "assembly_mate",
            json!({"component":"#1","parent":"#0","mode":"seat"}),
        )
        .unwrap();
        run(&mut m, &roots, "doc_save", json!({"path":"a.rcada"})).unwrap();
        run(&mut m, &roots, "doc_open", json!({"path":"a.rcada"})).unwrap();
        assert_eq!(m.assembly.as_ref().unwrap().comps[1].pos[2], 3.);
        let csv = bom_csv(&m);
        assert!(csv.contains("p [Light]") && csv.contains("p [Heavy]"));
        run(
            &mut m,
            &roots,
            "assembly_place",
            json!({"component":"#0","configuration":"Heavy"}),
        )
        .unwrap();
        assert_eq!(m.assembly.as_ref().unwrap().comps[1].pos[2], 8.);
        assert_eq!(bom_csv(&m).lines().count(), 2);
        assert!(
            run(
                &mut m,
                &roots,
                "assembly_place",
                json!({"component":"#0","configuration":"invalid"})
            )
            .is_err()
        );
        assert_eq!(m.assembly.as_ref().unwrap().comps[1].pos[2], 8.);
    }
    #[test]
    fn base64_matches_the_standard_examples() {
        assert_eq!(base64(b"Man"), "TWFu");
        assert_eq!(base64(b"Ma"), "TWE=");
        assert_eq!(base64(b"M"), "TQ==");
        assert_eq!(base64(b""), "");
    }

    #[test]
    fn roots_keep_requests_inside() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("a.rcadm"), "x").unwrap();
        let roots = Roots::new(&[dir.path().into()], Some(dir.path())).unwrap();
        assert!(roots.read("a.rcadm").is_ok());
        assert!(roots.read("../a.rcadm").is_err());
        assert!(roots.read("./a.rcadm").is_err());
        assert!(roots.read("missing.rcadm").is_err());
        let outside = std::fs::canonicalize("Cargo.toml").unwrap();
        assert!(roots.read(outside.to_str().unwrap()).is_err());
        assert!(roots.write("out.stl", "stl", false).is_ok());
        assert!(roots.write("out.png", "stl", false).is_err());
        assert!(roots.write("no/such/out.stl", "stl", false).is_err());
        assert!(roots.write("../out.stl", "stl", false).is_err());
        std::fs::write(dir.path().join("out.stl"), "x").unwrap();
        assert!(roots.write("out.stl", "stl", false).is_err());
        assert!(roots.write("out.stl", "stl", true).is_ok());
        assert!(Roots::default().read("a.rcadm").is_err());
        assert!(Roots::default().write("x.stl", "stl", false).is_err());
        assert!(Roots::new(&["no-such-folder".into()], None).is_err());
    }

    #[test]
    fn arguments_are_strict_and_every_tool_has_four_hints() {
        assert!(validate("feature_add", &json!({"kind": "extrude"}), false).is_ok());
        assert!(
            validate(
                "feature_add",
                &json!({"kind": "extrude", "bogus": 1}),
                false
            )
            .unwrap_err()
            .contains("bogus")
        );
        assert!(validate("feature_add", &json!({}), false).is_err());
        assert!(validate("ui_inspect", &json!({}), false).is_err());
        assert!(validate("ui_inspect", &json!({}), true).is_ok());
        for t in tools(true) {
            for hint in [
                "readOnlyHint",
                "destructiveHint",
                "idempotentHint",
                "openWorldHint",
            ] {
                assert!(
                    t["annotations"][hint].is_boolean(),
                    "{} lacks {hint}",
                    t["name"]
                );
            }
        }
    }

    #[test]
    fn failed_edit_preserves_saved_state_and_redo() {
        let mut m = Model::default();
        let mut base = Feature::new(Kind::Extrude, false, 1);
        base.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 10.,
            h: 10.,
        }];
        m.try_commit(vec![base.clone()]).unwrap();
        m.dirty = false;
        m.redo.push((vec![base.clone()], Default::default()));
        m.rollback = Some(1);
        let mut invalid = base.clone();
        invalid.amount = 0.;
        assert!(m.try_commit(vec![invalid]).is_err());
        assert!(!m.dirty);
        assert_eq!(m.features, vec![base.clone()]);
        assert_eq!(m.redo, vec![(vec![base], Default::default())]);
        assert_eq!(m.rollback, Some(1));
    }
    #[test]
    fn an_agent_models_a_flanged_plate_and_saves_it() {
        let out = tempfile::tempdir().unwrap();
        let roots = Roots::new(&[out.path().into()], Some(out.path())).unwrap();
        let mut m = Model::default();
        // A cut with no base feature is refused.
        assert!(run(&mut m, &roots, "feature_add", json!({"kind": "extrude", "cut": true, "plane": "top", "amount": 5, "shapes": [{"type": "circle", "x": 0, "y": 0, "r": 3}]})).is_err());
        assert!(
            run(
                &mut m,
                &roots,
                "feature_add",
                json!({"kind": "extrude", "diameter": 5})
            )
            .is_err(),
            "a parameter for another kind is refused"
        );
        assert!(
            run(&mut m, &roots, "feature_add", json!({"kind": "extrude"})).is_err(),
            "no profile"
        );

        run(
            &mut m,
            &roots,
            "feature_add",
            json!({"kind": "extrude", "plane": "top", "amount": 12,
            "shapes": [{"type": "rect", "x": 0, "y": 0, "w": 60, "h": 40}]}),
        )
        .unwrap();
        run(
            &mut m,
            &roots,
            "feature_add",
            json!({"kind": "hole", "plane": "top", "offset": 12, "amount": 8,
            "hole_u": 10, "hole_v": 10, "diameter": 6}),
        )
        .unwrap();
        run(
            &mut m,
            &roots,
            "feature_add",
            json!({"kind": "linear_pattern", "spacing": [20, 0, 0], "count": 3}),
        )
        .unwrap();

        let info = run(&mut m, &roots, "doc_inspect", json!({})).unwrap();
        let d = &info["document"];
        assert_eq!(d["features"].as_array().unwrap().len(), 3);
        assert!(
            d["features"]
                .as_array()
                .unwrap()
                .iter()
                .all(|f| f["error"].is_null())
        );
        let size = &d["body"]["bounds"]["size"];
        assert!(
            (size[0].as_f64().unwrap() - 60.).abs() < 0.01
                && (size[2].as_f64().unwrap() - 12.).abs() < 0.01,
            "{size}"
        );
        let solid = d["body"]["volume_mm3"].as_f64().unwrap();
        // Triangulated volume reads a little high; just confirm three holes left, not none.
        assert!(
            ((28800. - solid) / (3. * std::f64::consts::PI * 9. * 8.) - 1.).abs() < 0.08,
            "three holes should be gone: {solid}"
        );

        // A fillet needs edge ids from edges_list.
        assert!(
            run(
                &mut m,
                &roots,
                "feature_add",
                json!({"kind": "fillet", "amount": 1})
            )
            .is_err()
        );
        let edges = run(&mut m, &roots, "edges_list", json!({})).unwrap();
        let first = edges["edges"][0]["id"].as_str().unwrap().to_owned();
        run(
            &mut m,
            &roots,
            "feature_add",
            json!({"kind": "chamfer", "amount": 1, "edges": [first]}),
        )
        .unwrap();
        assert!(
            run(
                &mut m,
                &roots,
                "feature_add",
                json!({"kind": "chamfer", "edges": ["e9999"]})
            )
            .is_err()
        );

        // A change that breaks the part is rolled back.
        let before = m.features.len();
        assert!(
            run(
                &mut m,
                &roots,
                "feature_update",
                json!({"feature": "#0", "amount": 0})
            )
            .is_err()
        );
        assert_eq!(m.features.len(), before);
        assert!(m.errors.iter().all(Option::is_none));
        assert!(
            run(&mut m, &roots, "feature_delete", json!({"feature": "#1"})).is_err(),
            "the pattern still repeats the hole"
        );
        run(
            &mut m,
            &roots,
            "feature_update",
            json!({"feature": "#0", "amount": 12, "name": "Plate"}),
        )
        .unwrap();
        assert_eq!(m.features[0].name, "Plate");

        run(&mut m, &roots, "history_step", json!({"direction": "undo"})).unwrap();
        run(&mut m, &roots, "history_step", json!({"direction": "redo"})).unwrap();
        run(&mut m, &roots, "rollback_set", json!({"to": 1})).unwrap();
        assert!(
            run(
                &mut m,
                &roots,
                "doc_export",
                json!({"format": "stl", "path": "x.stl"})
            )
            .is_err(),
            "rolled back"
        );
        run(&mut m, &roots, "rollback_set", json!({"to": null})).unwrap();

        run(
            &mut m,
            &roots,
            "view_set",
            json!({"preset": "front", "zoom": 2, "style": "Shaded", "background": "white"}),
        )
        .unwrap();
        run(&mut m, &roots, "mass_set", json!({"density": 2.7})).unwrap();
        for (format, file) in [
            ("stl", "p.stl"),
            ("step", "p.step"),
            ("dxf", "p.dxf"),
            ("bom_csv", "bom.csv"),
        ] {
            run(
                &mut m,
                &roots,
                "doc_export",
                json!({"format": format, "path": file}),
            )
            .unwrap();
        }
        assert!(
            run(
                &mut m,
                &roots,
                "doc_export",
                json!({"format": "stl", "path": "p.stl"})
            )
            .is_err()
        );
        run(
            &mut m,
            &roots,
            "doc_export",
            json!({"format": "stl", "path": "p.stl", "overwrite": true}),
        )
        .unwrap();
        let stl = std::fs::metadata(out.path().join("p.stl")).unwrap().len();
        assert!(stl > 84 && (stl - 84) % 50 == 0);
        assert!(
            std::fs::read_to_string(out.path().join("p.step"))
                .unwrap()
                .contains("ISO-10303")
        );

        assert!(
            run(&mut m, &roots, "doc_new", json!({})).is_err(),
            "unsaved changes"
        );
        run(&mut m, &roots, "doc_save", json!({"path": "plate.rcadm"})).unwrap();
        run(&mut m, &roots, "doc_new", json!({})).unwrap();
        assert!(m.features.is_empty());
        run(&mut m, &roots, "doc_open", json!({"path": "plate.rcadm"})).unwrap();
        assert_eq!(m.features.len(), 4);
        assert!(m.errors.iter().all(Option::is_none));
    }

    #[test]
    fn an_agent_builds_an_assembly_from_saved_parts() {
        let out = tempfile::tempdir().unwrap();
        let roots = Roots::new(&[out.path().into()], Some(out.path())).unwrap();
        let mut m = Model::default();
        run(&mut m, &roots, "feature_add", json!({"kind": "extrude", "plane": "top", "amount": 10, "shapes": [{"type": "rect", "x": 0, "y": 0, "w": 10, "h": 10}]})).unwrap();
        run(&mut m, &roots, "doc_save", json!({"path": "cube.rcadm"})).unwrap();
        run(&mut m, &roots, "doc_new", json!({"type": "assembly"})).unwrap();
        assert!(
            run(&mut m, &roots, "feature_add", json!({"kind": "extrude"})).is_err(),
            "part tools refuse an assembly"
        );
        run(
            &mut m,
            &roots,
            "assembly_insert",
            json!({"path": "cube.rcadm"}),
        )
        .unwrap();
        run(
            &mut m,
            &roots,
            "assembly_insert",
            json!({"path": "cube.rcadm"}),
        )
        .unwrap();
        run(
            &mut m,
            &roots,
            "assembly_place",
            json!({"component": "#1", "position": [5, 5, 5]}),
        )
        .unwrap();
        assert!(
            run(&mut m, &roots, "assembly_check", json!({}))
                .unwrap()
                .as_str()
                .unwrap()
                .starts_with("Interference")
        );
        run(
            &mut m,
            &roots,
            "assembly_place",
            json!({"component": "#1", "position": [30, 0, 0]}),
        )
        .unwrap();
        assert_eq!(
            run(&mut m, &roots, "assembly_check", json!({})).unwrap(),
            "No interference found."
        );
        assert!(
            run(
                &mut m,
                &roots,
                "assembly_place",
                json!({"component": "#7", "visible": false})
            )
            .is_err()
        );
        run(
            &mut m,
            &roots,
            "doc_export",
            json!({"format": "bom_csv", "path": "bom.csv"}),
        )
        .unwrap();
        let csv = std::fs::read_to_string(out.path().join("bom.csv")).unwrap();
        assert!(csv.contains("\"cube\",2,"), "{csv}");
        assert!(
            run(
                &mut m,
                &roots,
                "doc_export",
                json!({"format": "step", "path": "a.step"})
            )
            .is_err()
        );
        run(&mut m, &roots, "doc_save", json!({"path": "pair.rcada"})).unwrap();
        run(&mut m, &roots, "doc_new", json!({})).unwrap();
        run(&mut m, &roots, "doc_open", json!({"path": "pair.rcada"})).unwrap();
        assert_eq!(m.assembly.as_ref().unwrap().comps.len(), 2);
        run(
            &mut m,
            &roots,
            "assembly_remove",
            json!({"component": "#0"}),
        )
        .unwrap();
        assert_eq!(m.assembly.as_ref().unwrap().comps.len(), 1);
    }
}
