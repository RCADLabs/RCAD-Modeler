#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
//! RCAD Modeler: a parametric part modeler that hands its models to RCAD Viewer.

mod automation;
#[allow(dead_code)]
mod canvas;
mod control;
mod drawing;
mod import;
mod mates;
mod mcp;
#[allow(dead_code)]
mod mesh;
mod model;
fn checked_part(path: &Path) -> Result<model::Part, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    build_part(&model::Design::load(&text)?.0)
}
fn build_part(features: &[Feature]) -> Result<model::Part, String> {
    let (body, errors) = model::rebuild(features, &mut vec![]);
    if let Some(e) = errors.into_iter().flatten().next() {
        return Err(e);
    }
    body.ok_or("No solid body.".into())
}

use std::path::{Path, PathBuf};

use acadrust::CadDocument;
use acadrust::entities::{EntityType, Mesh};
use acadrust::render::{CompileOptions, Scene, View, compile};
use acadrust::tables::Layer;
use acadrust::types::{Color, Vector3};
use eframe::egui::{self, Color32, Key, PointerButton, Pos2, Rect, Sense, Stroke, Vec2};
use eframe::egui_wgpu::RenderState;

use canvas::Canvas;
use mesh::MeshStyle;
use model::{Cache, Feature, Kind, Plane, Shape, TriMesh};

const APP_NAME: &str = "RCAD Modeler";
const I_BOX: &str = "\u{e061}";
const I_REV: &str = "\u{e2ea}";
const I_CUT: &str = "\u{e2f0}";
const I_PEN: &str = "\u{e4f0}";
const I_OPEN: &str = "\u{e247}";
const I_SAVE: &str = "\u{e14d}";
const I_FIT: &str = "\u{e112}";
const I_SEL: &str = "\u{e1c3}";
const I_INFO: &str = "\u{e0f9}";
const I_VIEW: &str = "\u{e2d0}";
const BLUE: Color32 = Color32::from_rgb(25, 95, 210);
const ORANGE: Color32 = Color32::from_rgb(235, 120, 20);
const GREEN: Color32 = Color32::from_rgb(40, 150, 90);
const ISO: [f64; 3] = [-1., -1., 1.];

/// Label and the direction from the model toward the camera.
const VIEWS: &[(&str, [f64; 3])] = &[
    ("Front", [0., -1., 0.]),
    ("Back", [0., 1., 0.]),
    ("Left", [-1., 0., 0.]),
    ("Right", [1., 0., 0.]),
    ("Top", [0., 0., 1.]),
    ("Bottom", [0., 0., -1.]),
    ("Isometric", ISO),
];

#[derive(Clone, Copy, PartialEq)]
enum Draw {
    Select,
    Line,
    /// Continues the line chain with an arc tangent to the last segment.
    Arc,
    Spline,
    /// A standalone arc through two endpoints and a third point.
    Arc3,
    /// A centre-point arc: click the centre, then the start and end of the arc.
    ArcCenter,
    /// A two-point reference line that never becomes part of the solid.
    Centerline,
    Rect,
    Circle,
    Slot,
    Ngon,
    Ellipse,
    /// An open curve through the clicked points. Reference only.
    OpenSpline,
    /// A parabola: click the vertex, then a point along its axis.
    Parabola,
    /// One branch of a hyperbola: click the vertex, then a point along its axis.
    Hyperbola,
    /// Click a line to cut it back to the nearest crossings.
    Trim,
}

#[derive(Clone, Copy, PartialEq)]
enum Tab {
    Features,
    Sketch,
    Evaluate,
}

/// The feature being created or changed, with its sketch open.
struct Edit {
    index: Option<usize>,
    f: Feature,
    tool: Draw,
    /// Points clicked so far for the shape being drawn.
    pending: Vec<[f64; 2]>,
    /// Bulge of the segment that leaves each pending point.
    bulges: Vec<f64>,
    picked: Option<usize>,
    /// Edges a chamfer or fillet can pick from.
    candidates: Vec<[[f64; 3]; 2]>,
}

impl Draw {
    /// Tools that collect a chain of points.
    fn chain(self) -> bool {
        matches!(
            self,
            Draw::Line | Draw::Arc | Draw::Spline | Draw::OpenSpline
        )
    }
}

impl Edit {
    /// Lines and tangent arcs share one chain; any other switch starts again.
    fn switch(&mut self, tool: Draw) {
        let keep =
            matches!(self.tool, Draw::Line | Draw::Arc) && matches!(tool, Draw::Line | Draw::Arc);
        if !keep {
            self.pending.clear();
        }
        self.tool = tool;
    }
    fn push_chain(&mut self, p: [f64; 2]) {
        self.bulges.resize(self.pending.len(), 0.);
        if self.tool == Draw::Arc && !self.pending.is_empty() {
            let n = self.pending.len();
            self.bulges[n - 1] = model::curves::next_bulge(&self.pending, &self.bulges, p);
        }
        self.pending.push(p);
        self.bulges.push(0.);
    }
    fn close_chain(&mut self) {
        if !self.tool.chain() {
            return;
        }
        self.bulges.resize(self.pending.len(), 0.);
        let shape = if self.tool == Draw::Spline {
            Shape::Spline(self.pending.clone())
        } else if self.tool == Draw::OpenSpline {
            if self.pending.len() < 2 {
                return;
            }
            Shape::OpenSpline(self.pending.clone())
        } else if self.bulges.iter().any(|b| *b != 0.) {
            Shape::Arcs(
                self.pending
                    .iter()
                    .zip(&self.bulges)
                    .map(|(p, b)| [p[0], p[1], *b])
                    .collect(),
            )
        } else if self.pending.len() >= 3 {
            Shape::Poly(self.pending.clone())
        } else {
            return;
        };
        if shape.valid() {
            self.f.shapes.push(shape);
            self.pending.clear();
            self.bulges.clear();
        }
    }
}

#[derive(Clone, PartialEq)]
struct StudyCfg {
    cell: f64,
    youngs: f64,
    poisson: f64,
    fixed: usize,
    loaded: usize,
    force: [f64; 3],
}
impl Default for StudyCfg {
    fn default() -> Self {
        StudyCfg {
            cell: 5.,
            youngs: 210000.,
            poisson: 0.3,
            fixed: 4,
            loaded: 5,
            force: [0., 0., 1000.],
        }
    }
}
#[derive(Clone, PartialEq)]
struct CamCfg {
    tool: f64,
    stepover: f64,
    stepdown: f64,
    feed: f64,
    plunge: f64,
    clearance: f64,
}
impl Default for CamCfg {
    fn default() -> Self {
        CamCfg {
            tool: 6.,
            stepover: 3.,
            stepdown: 2.,
            feed: 600.,
            plunge: 200.,
            clearance: 5.,
        }
    }
}
#[derive(Default)]
struct SheetWindow {
    open: bool,
    key: u64,
    preview: drawing::Preview,
    picker: drawing::Picker,
}

struct App {
    rs: Option<RenderState>,
    canvas: Option<Canvas>,
    view: View,
    scene: Scene,
    scene_dirty: bool,
    fit_pending: bool,
    features: Vec<Feature>,
    design: model::Design,
    design_draft: Option<model::Design>,
    cache: Cache,
    errors: Vec<Option<String>>,
    body: Option<model::Part>,
    /// Flat faces of the body before the feature being edited: (index, body, faces).
    face_cache: Option<(usize, String, Vec<model::FlatFace>)>,
    tri: TriMesh,
    path: Option<PathBuf>,
    dirty: bool,
    undo: Vec<model::Snapshot>,
    redo: Vec<model::Snapshot>,
    edit: Option<Edit>,
    selected: Option<usize>,
    tab: Tab,
    style: MeshStyle,
    grid: f64,
    density: f64,
    material: String,
    drawing: drawing::Options,
    dim_window: SheetWindow,
    cursor_uv: Option<[f64; 2]>,
    status: String,
    title: String,
    mass_open: bool,
    help_open: bool,
    cost_open: bool,
    /// Hourly rate, setup minutes, quantity.
    cost_inputs: [f64; 3],
    cost_result: Option<Result<model::Cost, String>>,
    study_open: bool,
    cam_open: bool,
    mold_open: bool,
    study: StudyCfg,
    cam: CamCfg,
    mold_offset: f64,
    mold_margin: f64,
    mold_shrink: f64,
    study_result: Option<model::StudyOutcome>,
    study_error: Option<String>,
    cam_result: Option<String>,
    mold_error: Option<String>,
    viewer: Option<(std::process::Child, PathBuf)>,
    /// Number of features built when the tree is rolled back.
    rollback: Option<usize>,
    assembly: Option<Assembly>,
    sheets: Vec<(String, Vec<u8>)>,
    sheet: usize,
    zoom: f32,
    texture: Option<egui::TextureHandle>,
    round: f64,
    offset: f64,
    explode: f64,
    copy_step: [f64; 2],
    /// Agent requests from the control channel, and the folders they may use.
    render_background: automation::Background,
    control: Option<(
        std::sync::mpsc::Receiver<control::Request>,
        automation::Roots,
    )>,
}

fn app_icon() -> egui::IconData {
    let img = image::load_from_memory(include_bytes!("../assets/icon-256.png"))
        .expect("bundled icon")
        .into_rgba8();
    let (width, height) = img.dimensions();
    egui::IconData {
        rgba: img.into_raw(),
        width,
        height,
    }
}

/// One GPU device for offscreen renders, shared by MCP and the control channel.
fn offscreen_gpu() -> anyhow::Result<&'static (wgpu::Device, wgpu::Queue)> {
    static GPU: std::sync::OnceLock<Result<(wgpu::Device, wgpu::Queue), String>> =
        std::sync::OnceLock::new();
    GPU.get_or_init(|| {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let adapter =
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
                .map_err(|e| format!("no GPU adapter: {e}"))?;
        pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default()))
            .map_err(|e| format!("no GPU device: {e}"))
    })
    .as_ref()
    .map_err(|e| anyhow::anyhow!("{e}"))
}

/// Draw meshes offscreen at `w`×`h` with the given camera and background.
/// Checkbox list of flat faces; a pick is stored as a point inside the face.
fn face_picker(ui: &mut egui::Ui, rows: &[model::FlatFace], picks: &mut Vec<[f64; 3]>, many: bool) {
    if rows.is_empty() {
        ui.weak("The body has no flat faces with straight edges.");
        return;
    }
    egui::ScrollArea::vertical()
        .id_salt("face_picker")
        .max_height(150.)
        .show(ui, |ui| {
            for (i, f) in rows.iter().enumerate() {
                let on = picks
                    .iter()
                    .position(|p| (0..3).all(|k| (p[k] - f.point[k]).abs() < 1e-6));
                let mut checked = on.is_some();
                let label = format!(
                    "Face {i}: normal ({:.2}, {:.2}, {:.2}), {:.1} mm²",
                    f.normal[0], f.normal[1], f.normal[2], f.area
                );
                if ui.checkbox(&mut checked, label).changed() {
                    match on {
                        Some(k) => {
                            picks.remove(k);
                        }
                        None => {
                            if !many {
                                picks.clear();
                            }
                            picks.push(f.point);
                        }
                    }
                }
            }
        });
}

fn render_meshes(
    meshes: &[TriMesh],
    style: MeshStyle,
    view: &View,
    w: u32,
    h: u32,
    background: [f32; 4],
) -> anyhow::Result<image::RgbaImage> {
    let (device, queue) = offscreen_gpu()?;
    let scene = make_scene(meshes, style);
    let mut canvas = Canvas::new(device, queue, background);
    canvas.prepare(device, queue, &scene, view, (w, h));
    let pixels = canvas.snapshot(device, queue, view, w, h)?;
    image::RgbaImage::from_raw(w, h, pixels).ok_or_else(|| anyhow::anyhow!("bad image size"))
}

/// Desktop launch: the file to open, and the optional agent control channel.
struct Launch {
    file: Option<PathBuf>,
    control: Option<ControlLaunch>,
}

struct ControlLaunch {
    port: u16,
    token: String,
    token_file: PathBuf,
    roots: automation::Roots,
}

const GUI_USAGE: &str = "usage: rcadmodel [file] [--control <port> [--control-token-file <file>] [--automation-read-root <dir>]... [--automation-write-root <dir>]]";

fn launch_args() -> Result<Launch, String> {
    let mut file = None;
    let (mut port, mut token_file, mut read, mut write) = (None, None, vec![], None);
    let mut it = std::env::args_os().skip(1);
    while let Some(arg) = it.next() {
        let text = arg.to_string_lossy().into_owned();
        let (flag, inline) = match text.split_once('=') {
            Some((f, v)) if f.starts_with("--") => {
                (f.to_owned(), Some(std::ffi::OsString::from(v)))
            }
            _ => (text.clone(), None),
        };
        if !matches!(
            flag.as_str(),
            "--control"
                | "--control-token-file"
                | "--automation-read-root"
                | "--automation-write-root"
        ) {
            if file.is_some() {
                return Err(format!("only one file can be opened at launch: {text}"));
            }
            file = Some(std::path::absolute(&arg).unwrap_or_else(|_| PathBuf::from(&arg)));
            continue;
        }
        let value = match inline {
            Some(v) => v,
            None => it.next().ok_or(format!("{flag} needs a value"))?,
        };
        if value.is_empty() {
            return Err(format!("{flag} needs a non-empty value"));
        }
        match flag.as_str() {
            "--control" => {
                port = Some(
                    value
                        .to_str()
                        .and_then(|v| v.parse::<u16>().ok())
                        .ok_or("--control takes a port number")?,
                )
            }
            "--control-token-file" => token_file = Some(PathBuf::from(value)),
            "--automation-read-root" => read.push(PathBuf::from(value)),
            _ if write.is_some() => return Err("--automation-write-root may be given once".into()),
            _ => write = Some(PathBuf::from(value)),
        }
    }
    let Some(port) = port else {
        if token_file.is_some() || !read.is_empty() || write.is_some() {
            return Err(
                "--control-token-file and the automation roots need --control <port>".into(),
            );
        }
        return Ok(Launch {
            file,
            control: None,
        });
    };
    let roots = automation::Roots::new(&read, write.as_deref()).map_err(|e| format!("{e:#}"))?;
    let token_file = token_file.unwrap_or_else(control::default_token_file);
    let token = control::load_or_create_token(&token_file).map_err(|e| format!("{e:#}"))?;
    Ok(Launch {
        file,
        control: Some(ControlLaunch {
            port,
            token,
            token_file,
            roots,
        }),
    })
}

fn v(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

fn make_scene(meshes: &[TriMesh], style: MeshStyle) -> Scene {
    let mut cad = CadDocument::new();
    let colors = [
        (150, 164, 184),
        (196, 160, 120),
        (140, 180, 150),
        (180, 150, 185),
        (190, 185, 130),
        (130, 175, 195),
    ];
    for (i, tri) in meshes
        .iter()
        .enumerate()
        .filter(|(_, t)| !t.tris.is_empty())
    {
        let (r, g, b) = colors[i % colors.len()];
        let layer = format!("BODY{i}");
        cad.layers
            .add(Layer::with_color(&layer, Color::from_rgb(r, g, b)))
            .ok();
        let points = tri.points.iter().map(|p| v(*p)).collect();
        let tris: Vec<(usize, usize, usize)> =
            tri.tris.iter().map(|t| (t[0], t[1], t[2])).collect();
        let mut mesh = Mesh::from_triangles(points, &tris);
        mesh.common.layer = layer;
        cad.add_entity(EntityType::Mesh(mesh)).ok();
    }
    mesh::build(
        &cad,
        style,
        compile(&CadDocument::new(), &CompileOptions::default()),
    )
}

/// A saved part placed in an assembly: turned about one axis through the origin, then moved.
#[derive(Clone)]
struct Comp {
    variant: Option<std::sync::Arc<model::Snapshot>>,
    path: PathBuf,
    name: String,
    pos: [f64; 3],
    axis: usize,
    angle: f64,
    visible: bool,
    frame: Option<[[f64; 4]; 3]>,
    /// The part's own material density in g/cm³, used by the bill of materials.
    density: f64,
    /// Where the exploded view moves this component, in mm at 100 %.
    blast: [f64; 3],
    tri: TriMesh,
}
impl Comp {
    fn label(&self) -> String {
        self.variant.as_ref().map_or_else(
            || self.name.clone(),
            |v| format!("{} [{}]", self.name, v.1.active),
        )
    }
    fn select_variant(&mut self, active: &str) -> Result<(), String> {
        let source = self.variant.as_ref().ok_or("Part has no named variants.")?;
        if active.is_empty() {
            return Err("Choose a named configuration.".into());
        }
        let (mut features, mut design) = (**source).clone();
        design.active = active.into();
        design.apply(&mut features)?;
        let tri = model::mesh(&build_part(&features)?);
        self.tri = tri;
        self.variant = Some(std::sync::Arc::new((features, design)));
        Ok(())
    }
    fn load(path: &Path) -> Result<Comp, String> {
        Self::load_variant(path, None)
    }
    /// A subassembly: an assembly file used as one rigid component. Its parts are placed and
    /// mated as in that file, and its geometry is merged into one mesh. Its parts must lie in or
    /// below its own folder, so a read-root check on the file also covers what it pulls in, and
    /// an assembly cannot contain itself.
    fn load_assembly(path: &Path) -> Result<Comp, String> {
        thread_local! {
            static OPEN: std::cell::RefCell<Vec<PathBuf>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        let real = std::fs::canonicalize(path).map_err(|e| e.to_string())?;
        OPEN.with(|open| {
            let mut open = open.borrow_mut();
            if open.contains(&real) {
                return Err("An assembly cannot contain itself.".to_string());
            }
            if open.len() >= 6 {
                return Err("Subassemblies are nested too deeply (6 levels at most).".to_string());
            }
            open.push(real.clone());
            Ok(())
        })?;
        let result = (|| {
            let folder = real
                .parent()
                .ok_or("The subassembly has no folder.")?
                .to_path_buf();
            let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
            let (asm, _) = Assembly::from_text_checked(&text, path, |p| {
                std::fs::canonicalize(p).is_ok_and(|c| c.starts_with(&folder))
            })?;
            if asm.comps.is_empty() {
                return Err("The subassembly has no components.".to_string());
            }
            // One density that gives the right total mass for the merged mesh.
            let (mut mass, mut volume) = (0., 0.);
            for c in asm.comps.iter().filter(|c| c.visible) {
                let v = c.placed().volume().abs();
                (mass, volume) = (mass + v * c.density, volume + v);
            }
            Ok(Comp {
                variant: None,
                density: if volume > 0. { mass / volume } else { 7.85 },
                path: path.to_path_buf(),
                name: path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default(),
                pos: [0.; 3],
                axis: 2,
                angle: 0.,
                visible: true,
                frame: None,
                blast: [0.; 3],
                tri: asm.merged(0.),
            })
        })();
        OPEN.with(|open| open.borrow_mut().pop());
        result
    }
    fn load_variant(path: &Path, variant: Option<&str>) -> Result<Comp, String> {
        let absolute = std::path::absolute(path).map_err(|e| e.to_string())?;
        let path = absolute.as_path();
        if import::ext(path) == "rcada" && variant.is_none() {
            return Self::load_assembly(path);
        }
        if variant.is_some() && import::ext(path) != "rcadm" {
            return Err("Configuration selection requires an RCAD part.".into());
        }
        if matches!(
            import::ext(path).as_str(),
            "sldprt" | "step" | "stp" | "sldasm"
        ) {
            let asm = import::geometry(path)?;
            if asm.comps.len() != 1 || !asm.missing.is_empty() {
                return Err("Expected one component".into());
            }
            return asm.comps.into_iter().next().ok_or("Empty part".into());
        }
        if import::ext(path) != "rcadm" {
            return Err("Expected a part.".into());
        }
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let (mut features, mut design) = model::Design::load(&text)?;
        if let Some(name) = variant {
            if design.source.is_empty() || name.is_empty() {
                return Err("Missing named configuration.".into());
            }
            design.active = name.into();
            design.apply(&mut features)?;
        }
        let body = build_part(&features)?;
        let density = design.density;
        Ok(Comp {
            variant: (!design.source.is_empty()).then(|| std::sync::Arc::new((features, design))),
            density,
            path: path.to_path_buf(),
            name: path
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default(),
            pos: [0.; 3],
            axis: 2,
            angle: 0.,
            visible: true,
            frame: None,
            blast: [0.; 3],
            tri: model::mesh(&body),
        })
    }
    fn local_offset(&self, mut p: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.angle.to_radians().sin_cos();
        let (a, b) = ((self.axis + 1) % 3, (self.axis + 2) % 3);

        if let Some(rows) = self.frame {
            p = rows.map(|[x, y, z, d]| x * p[0] + y * p[1] + z * p[2] + d);
        }
        let (x, y) = (p[a], p[b]);
        p[a] = x * c - y * s;
        p[b] = x * s + y * c;
        p
    }
    /// World direction of a local vector: the difference of two transformed points.
    fn local_dir(&self, v: [f64; 3]) -> [f64; 3] {
        let tip = std::array::from_fn(|k| v[k]);
        let p = self.local_offset([0.; 3]);
        let q = self.local_offset(tip);
        std::array::from_fn::<f64, 3, _>(|k| q[k] - p[k])
    }
    /// Every hole wall and round boss of this component at any angle.
    fn cylinders(&self) -> Vec<model::Cylinder> {
        model::cylinders(&self.tri)
    }
    /// The cylindrical axis of this component, if it has one.
    fn cylinder(&self) -> Option<([f64; 3], [f64; 3])> {
        model::cylinder_axis(&self.tri)
    }
    /// Rotation about a unit axis by angle radians, as a 3x3 matrix.
    fn rot3(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
        let (s, c) = angle.sin_cos();
        let [x, y, z] = axis;
        let (t, u, v) = (x * x, y * y, z * z);
        let (xy, xz, yz) = (x * y, x * z, y * z);
        [
            [
                t + (1. - t) * c,
                xy * (1. - c) - z * s,
                xz * (1. - c) + y * s,
            ],
            [
                xy * (1. - c) + z * s,
                u + (1. - u) * c,
                yz * (1. - c) - x * s,
            ],
            [
                xz * (1. - c) - y * s,
                yz * (1. - c) + x * s,
                v + (1. - v) * c,
            ],
        ]
    }
    fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
    }
    fn mat3_vec(m: &[[f64; 3]; 3], v: &[f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| (0..3).map(|k| m[i][k] * v[k]).sum())
    }
    fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }
    fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
        (0..3).map(|k| a[k] * b[k]).sum()
    }
    /// The orientation's linear part: rotation about axis by angle after the frame.
    fn orientation(&self) -> [[f64; 3]; 3] {
        let axis = match self.axis {
            1 => [0., 1., 0.],
            2 => [0., 0., 1.],
            _ => [1., 0., 0.],
        };
        let r = Comp::rot3(axis, self.angle.to_radians());
        let l = self
            .frame
            .map_or([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], |f| {
                [
                    [f[0][0], f[0][1], f[0][2]],
                    [f[1][0], f[1][1], f[1][2]],
                    [f[2][0], f[2][1], f[2][2]],
                ]
            });
        Comp::mat3_mul(&r, &l)
    }
    /// Fold a world rotation onto the component, keeping its place.
    fn rotate_world(&mut self, axis: [f64; 3], angle: f64) {
        let rw = Comp::rot3(axis, angle);
        let l = self.orientation();
        let nl = Comp::mat3_mul(&rw, &l);
        let t = self.frame.map_or([0.; 3], |f| [f[0][3], f[1][3], f[2][3]]);
        // The frame's own shift is turned by the old axis rotation and the new one, not by the frame.
        let axis_now = match self.axis {
            1 => [0., 1., 0.],
            2 => [0., 0., 1.],
            _ => [1., 0., 0.],
        };
        let turned = Comp::mat3_vec(&Comp::rot3(axis_now, self.angle.to_radians()), &t);
        let nt = Comp::mat3_vec(&rw, &turned);
        self.frame = Some([
            [nl[0][0], nl[0][1], nl[0][2], nt[0]],
            [nl[1][0], nl[1][1], nl[1][2], nt[1]],
            [nl[2][0], nl[2][1], nl[2][2], nt[2]],
        ]);
        self.axis = 2;
        self.angle = 0.;
    }
    /// Turn so that the local direction local points along target (world).
    fn align_to(&mut self, local: [f64; 3], target: [f64; 3]) {
        let current = self.local_dir(local);
        let c = Comp::dot3(current, target);
        if c > 0.9999 {
            return;
        }
        let axis = Comp::cross3(current, target);
        let len = Comp::dot3(axis, axis).sqrt();
        if len < 1e-9 {
            let perp = if current[0].abs() < 0.9 {
                [1., 0., 0.]
            } else {
                [0., 1., 0.]
            };
            let a = Comp::cross3(current, perp);
            let n = Comp::dot3(a, a).sqrt();
            self.rotate_world([a[0] / n, a[1] / n, a[2] / n], std::f64::consts::PI);
        } else {
            self.rotate_world(
                [axis[0] / len, axis[1] / len, axis[2] / len],
                c.clamp(-1., 1.).acos(),
            );
        }
    }
    fn faces(&self) -> Vec<model::PlaneFace> {
        model::plane_faces(&self.tri)
    }
    fn placed(&self) -> TriMesh {
        let mut out = self.tri.clone();
        for p in &mut out.points {
            *p = self.local_offset(*p);
            for k in 0..3 {
                p[k] += self.pos[k];
            }
        }
        out
    }
}

#[derive(Default, Clone)]
struct Assembly {
    mates: Vec<mates::Mate>,
    anchors: [[f64; 3]; 3],
    face_pair: [usize; 2],
    /// Which cylinder of the child and of the parent a listed-cylinder concentric mate uses.
    cyl_pair: [usize; 2],
    mate_gap: f64,
    comps: Vec<Comp>,
    missing: Vec<String>,
    selected: Option<usize>,
    target: usize,
}

impl Assembly {
    /// Where the exploded view moves a component. With authored steps, `explode` is a percent
    /// of each step; without any, each visible component rises `explode` mm per position.
    fn explode_shift(&self, visible_index: usize, comp: &Comp, explode: f64) -> [f64; 3] {
        if self.comps.iter().any(|c| c.blast != [0.; 3]) {
            comp.blast.map(|v| v * explode / 100.)
        } else {
            [0., 0., explode * visible_index as f64]
        }
    }
    fn merged(&self, explode: f64) -> TriMesh {
        let mut merged = TriMesh::default();
        for (i, c) in self.comps.iter().filter(|c| c.visible).enumerate() {
            let mut mesh = c.placed();
            if explode != 0. {
                let shift = self.explode_shift(i, c, explode);
                for p in &mut mesh.points {
                    for k in 0..3 {
                        p[k] += shift[k];
                    }
                }
            }
            merged.append(mesh);
        }
        merged
    }
    fn to_text(&self) -> String {
        self.to_text_with(&|c| c.path.display().to_string())
    }
    /// The file text with each component written under the path that `name` gives it.
    fn to_text_with(&self, name: &dyn Fn(&Comp) -> String) -> String {
        let mut out = String::from(if self.comps.iter().any(|c| c.blast != [0.; 3]) {
            "RCADASSEMBLY 6\n"
        } else if self.mates.iter().any(mates::Mate::datum) {
            "RCADASSEMBLY 5\n"
        } else if self.comps.iter().any(|c| c.variant.is_some()) {
            "RCADASSEMBLY 4\n"
        } else if !self.mates.is_empty() {
            "RCADASSEMBLY 3\n"
        } else if self.comps.iter().any(|c| c.frame.is_some()) {
            "RCADASSEMBLY 2\n"
        } else {
            "RCADASSEMBLY 1\n"
        });
        for c in &self.comps {
            out += &format!(
                "C\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
                name(c),
                c.pos[0],
                c.pos[1],
                c.pos[2],
                c.axis,
                c.angle,
                c.visible as u8
            );
            if let Some(v) = &c.variant {
                out.pop();
                out.push_str("\tconfig=");
                out.push_str(&v.1.active);
                out.push('\n');
            }
            if let Some(rows) = c.frame {
                out.pop();
                out.push('\t');
                out.push_str(
                    &rows
                        .iter()
                        .flatten()
                        .map(ToString::to_string)
                        .collect::<Vec<_>>()
                        .join(","),
                );
                out.push('\n');
            }
            if c.blast != [0.; 3] {
                out.pop();
                out += &format!("\tblast={},{},{}\n", c.blast[0], c.blast[1], c.blast[2]);
            }
        }
        for m in &self.mates {
            out += &format!("M\t{}\t{}\t{}\t{}\n", m.child, m.parent, m.mode(), m.gap);
            if m.datum() {
                out.pop();
                out.push('\t');
                if m.has_second_parent() {
                    out.push_str(&serde_json::json!(m.points).to_string());
                } else {
                    out.push_str(&serde_json::json!(m.points[..2]).to_string());
                }
                out.push('\n');
            }
        }
        out
    }
    /// Pack and Go: copy every component file into `dir` and write the assembly there as
    /// `assembly`, with each component named by its bare file name so the folder opens anywhere.
    /// A subassembly is written the same way, with its own parts copied beside it. Two different
    /// files that share a name get a number added. Nothing is written if any file is missing or
    /// would be replaced without `overwrite`. Returns the files written.
    fn pack(&self, dir: &Path, assembly: &str, overwrite: bool) -> Result<Vec<PathBuf>, String> {
        type Names = std::collections::HashMap<PathBuf, String>;
        /// Give every file under `asm`, subassemblies included, a name that is free in `dir`.
        fn plan(
            asm: &Assembly,
            names: &mut Names,
            taken: &mut std::collections::HashSet<String>,
            subs: &mut Vec<(PathBuf, Assembly)>,
        ) -> Result<(), String> {
            for c in &asm.comps {
                if names.contains_key(&c.path) {
                    continue;
                }
                if !c.path.is_file() {
                    return Err(format!("{} is not a file.", c.path.display()));
                }
                let file = c.path.file_name().ok_or("A component has no file name.")?;
                let (stem, ext) = (
                    Path::new(file)
                        .file_stem()
                        .unwrap_or_default()
                        .to_string_lossy()
                        .into_owned(),
                    Path::new(file)
                        .extension()
                        .map(|e| format!(".{}", e.to_string_lossy())),
                );
                let ext = ext.unwrap_or_default();
                let mut name = format!("{stem}{ext}");
                let mut n = 1;
                while !taken.insert(name.to_lowercase()) {
                    n += 1;
                    name = format!("{stem}_{n}{ext}");
                }
                names.insert(c.path.clone(), name);
                if import::ext(&c.path) == "rcada" {
                    let text = std::fs::read_to_string(&c.path).map_err(|e| e.to_string())?;
                    let (sub, _) = Assembly::from_text(&text, &c.path)?;
                    plan(&sub, names, taken, subs)?;
                    subs.push((c.path.clone(), sub));
                }
            }
            Ok(())
        }
        let mut names = Names::default();
        let mut taken = std::collections::HashSet::from([assembly.to_lowercase()]);
        let mut subs = vec![];
        plan(self, &mut names, &mut taken, &mut subs)?;
        let sources: Vec<(PathBuf, PathBuf)> = {
            let mut v: Vec<_> = names
                .iter()
                .filter(|(from, _)| import::ext(from) != "rcada")
                .map(|(from, name)| (from.clone(), dir.join(name)))
                .collect();
            v.sort();
            v
        };
        let mut outputs: Vec<PathBuf> = sources.iter().map(|(_, to)| to.clone()).collect();
        outputs.extend(subs.iter().map(|(from, _)| dir.join(&names[from])));
        let target = dir.join(assembly);
        outputs.push(target.clone());
        let same =
            |a: &Path, b: &Path| std::fs::canonicalize(a).ok() == std::fs::canonicalize(b).ok();
        for to in &outputs {
            let is_copy = sources.iter().any(|(from, t)| t == to && same(from, t));
            if to.exists() && !overwrite && !is_copy {
                return Err(format!("{} already exists.", to.display()));
            }
        }
        let mut written = vec![];
        for (from, to) in &sources {
            if !same(from, to) {
                std::fs::copy(from, to).map_err(|e| format!("{}: {e}", to.display()))?;
            }
            written.push(to.clone());
        }
        for (from, sub) in &subs {
            let to = dir.join(&names[from]);
            std::fs::write(&to, sub.to_text_with(&|c| names[&c.path].clone()))
                .map_err(|e| format!("{}: {e}", to.display()))?;
            written.push(to);
        }
        std::fs::write(&target, self.to_text_with(&|c| names[&c.path].clone()))
            .map_err(|e| format!("{}: {e}", target.display()))?;
        written.push(target);
        Ok(written)
    }
    /// The assembly, and a note for every component that could not be loaded.
    fn from_text(text: &str, file: &Path) -> Result<(Assembly, Vec<String>), String> {
        Self::from_text_checked(text, file, |_| true)
    }
    fn from_text_checked(
        text: &str,
        file: &Path,
        allowed: impl Fn(&Path) -> bool,
    ) -> Result<(Assembly, Vec<String>), String> {
        let mut lines = text.lines();
        let header = lines.next();
        if !matches!(
            header,
            Some(
                "RCADASSEMBLY 1"
                    | "RCADASSEMBLY 2"
                    | "RCADASSEMBLY 3"
                    | "RCADASSEMBLY 4"
                    | "RCADASSEMBLY 5"
                    | "RCADASSEMBLY 6"
            )
        ) {
            return Err("This is not an RCAD assembly file.".into());
        }
        let (mut asm, problems) = (Assembly::default(), vec![]);
        for line in lines.filter(|l| !l.trim().is_empty()) {
            let f: Vec<&str> = line.split('\t').collect();
            if matches!(
                header,
                Some("RCADASSEMBLY 3" | "RCADASSEMBLY 4" | "RCADASSEMBLY 5" | "RCADASSEMBLY 6")
            ) && f.first() == Some(&"M")
            {
                asm.mates.push(mates::Mate::parse(&f)?);
                continue;
            }
            let ["C", path, x, y, z, axis, angle, visible, ref rest @ ..] = f[..] else {
                return Err("The assembly file is damaged.".into());
            };
            let num = |s: &str| {
                s.parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| "The assembly file is damaged.".to_string())
            };
            let component = file.with_file_name(path);
            if !allowed(&component) {
                return Err("component is missing or outside the read roots".into());
            }
            let blast = rest.iter().find_map(|s| s.strip_prefix("blast="));
            let rest: Vec<&str> = rest
                .iter()
                .copied()
                .filter(|s| !s.starts_with("blast="))
                .collect();
            let rest = &rest[..];
            let variant = rest.first().and_then(|s| s.strip_prefix("config="));
            let rest = if variant.is_some() { &rest[1..] } else { rest };
            match Comp::load_variant(&component, variant) {
                Ok(mut c) => {
                    if let [matrix] = rest {
                        let m = matrix.split(',').map(num).collect::<Result<Vec<_>, _>>()?;
                        if m.len() != 12 {
                            return Err("Invalid component transform".into());
                        }
                        c.frame = Some(std::array::from_fn(|i| {
                            std::array::from_fn(|j| m[i * 4 + j])
                        }));
                    } else if !rest.is_empty() {
                        return Err("Unexpected assembly fields".into());
                    }
                    c.pos = [num(x)?, num(y)?, num(z)?];
                    c.axis = (num(axis)? as usize).min(2);
                    c.angle = num(angle)?;
                    c.visible = visible == "1";
                    if let Some(b) = blast {
                        let v = b.split(',').map(num).collect::<Result<Vec<_>, _>>()?;
                        c.blast = <[f64; 3]>::try_from(v)
                            .map_err(|_| "Invalid exploded-view step".to_string())?;
                    }
                    asm.comps.push(c);
                }
                Err(error) => return Err(format!("Missing or invalid component {path}: {error}.")),
            }
        }
        asm.solve_mates()?;
        Ok((asm, problems))
    }
    /// Pairs of components where one reaches inside the other.
    fn interference(&self) -> String {
        let placed: Vec<TriMesh> = self.comps.iter().map(Comp::placed).collect();
        let mut hits = vec![];
        for i in 0..placed.len() {
            for j in i + 1..placed.len() {
                let (Some((alo, ahi)), Some((blo, bhi))) = (placed[i].bounds(), placed[j].bounds())
                else {
                    continue;
                };
                if (0..3).any(|k| alo[k] > bhi[k] || blo[k] > ahi[k]) {
                    continue;
                }
                // ponytail: tests vertices and triangle centres only; add triangle-triangle tests to catch edge-only overlaps.
                let pokes = |a: &TriMesh, b: &TriMesh| {
                    let centres = a.tris.iter().map(|t| {
                        let [p, q, r] = t.map(|i| a.points[i]);
                        std::array::from_fn(|k| (p[k] + q[k] + r[k]) / 3.)
                    });
                    a.points.iter().copied().chain(centres).any(|p| {
                        let inward = b.bounds().is_some_and(|(lo, hi)| {
                            (0..3).all(|k| p[k] > lo[k] + 1e-6 && p[k] < hi[k] - 1e-6)
                        });
                        inward && b.contains(p) && !on_surface(b, p)
                    })
                };
                // The exact shared volume when both meshes are closed; the point test otherwise.
                let common = model::common_volume(&placed[i], &placed[j]);
                let hit = match common {
                    Some(v) => v > 1e-6,
                    None => pokes(&placed[i], &placed[j]) || pokes(&placed[j], &placed[i]),
                };
                if hit {
                    hits.push(format!(
                        "{}<{}> and {}<{}>{}",
                        self.comps[i].name,
                        i + 1,
                        self.comps[j].name,
                        j + 1,
                        common
                            .map(|v| format!(" ({v:.3} mm³ shared)"))
                            .unwrap_or_default()
                    ));
                }
            }
        }
        if hits.is_empty() {
            "No interference found.".into()
        } else {
            format!("Interference: {}.", hits.join("; "))
        }
    }
    /// Rotate the child in place about a world axis through its own position.
    fn rotate_about(&mut self, child: usize, axis: [f64; 3], degrees: f64) {
        let c = &mut self.comps[child];
        let l = c.orientation();
        let rw = Comp::rot3(axis, degrees.to_radians());
        let nl = Comp::mat3_mul(&rw, &l);
        c.frame = Some([
            [nl[0][0], nl[0][1], nl[0][2], 0.],
            [nl[1][0], nl[1][1], nl[1][2], 0.],
            [nl[2][0], nl[2][1], nl[2][2], 0.],
        ]);
        let _ = rw;
    }

    /// Angle mate: tilt the child so its face meets the parent face at the given angle,
    /// then hold the child's face point on the parent's face point.
    pub fn angle_mate(
        &mut self,
        child: usize,
        parent: usize,
        child_face: usize,
        parent_face: usize,
        degrees: f64,
    ) -> Result<(), String> {
        if child >= self.comps.len() || parent >= self.comps.len() || child == parent {
            return Err("Choose two different components.".into());
        }
        let before = self.comps[child].clone();
        let cf = self.comps[child]
            .faces()
            .get(child_face)
            .ok_or("Child face index is out of range.")?
            .clone();
        let pf = self.comps[parent]
            .faces()
            .get(parent_face)
            .ok_or("Parent face index is out of range.")?
            .clone();
        let world = |c: &Comp, f: &crate::model::PlaneFace| {
            let tip = std::array::from_fn(|k| f.point[k] + f.normal[k]);
            let (a, b) = (c.local_offset(f.point), c.local_offset(tip));
            std::array::from_fn::<f64, 3, _>(|k| b[k] - a[k])
        };
        let cn = world(&self.comps[child], &cf);
        let pn = world(&self.comps[parent], &pf);
        // Tilt the child normal to the parent normal, then a further signed angle
        // about the shared axis (the cross of the two normals, or Z when parallel).
        let mut spin = Comp::cross3(cn, pn);
        let spin_len = Comp::dot3(spin, spin).sqrt();
        if spin_len < 1e-9 {
            spin = [0., 0., 1.];
        } else {
            spin = std::array::from_fn(|k| spin[k] / spin_len);
        }
        let current = Comp::dot3(cn, pn).clamp(-1., 1.).acos().to_degrees();
        let delta = degrees - current;
        self.rotate_about(child, spin, delta);
        let done = self.mate_points(child, parent, "angle", 0., [cf.point, pf.point]);
        if done.is_err() {
            self.comps[child] = before;
        }
        done
    }

    /// Tangent mate: two flat faces touching at their centres, normals opposite.
    pub fn tangent_mate(
        &mut self,
        child: usize,
        parent: usize,
        child_face: usize,
        parent_face: usize,
    ) -> Result<(), String> {
        if child >= self.comps.len() || parent >= self.comps.len() || child == parent {
            return Err("Choose two different components.".into());
        }
        let before = self.comps[child].clone();
        let cf = self.comps[child]
            .faces()
            .get(child_face)
            .ok_or("Child face index is out of range.")?
            .clone();
        let pf = self.comps[parent]
            .faces()
            .get(parent_face)
            .ok_or("Parent face index is out of range.")?
            .clone();
        let world = |c: &Comp, f: &crate::model::PlaneFace| {
            let tip = std::array::from_fn(|k| f.point[k] + f.normal[k]);
            let (a, b) = (c.local_offset(f.point), c.local_offset(tip));
            std::array::from_fn::<f64, 3, _>(|k| b[k] - a[k])
        };
        let cn = world(&self.comps[child], &cf);
        let pn = world(&self.comps[parent], &pf);
        if Comp::dot3(cn, pn) > -0.999 {
            self.comps[child].align_to(cf.normal, pn.map(|x| -x));
        }
        let done = self.mate_points(child, parent, "tangent", 0., [cf.point, pf.point]);
        if done.is_err() {
            self.comps[child] = before;
        }
        done
    }
}

/// The point lies on a triangle of the mesh (touching faces are not interference).

fn on_surface(mesh: &TriMesh, p: [f64; 3]) -> bool {
    mesh.tris.iter().any(|t| {
        let [a, b, c] = t.map(|i| v(mesh.points[i]));
        let n = (b - a).cross(&(c - a));
        let len = n.length();
        if len < 1e-12 {
            return false;
        }
        let q = v(p);
        if ((q - a).dot(&n) / len).abs() > 1e-4 {
            return false;
        }
        let inside = |u: Vector3, w: Vector3| (w - u).cross(&(q - u)).dot(&n) >= -1e-6 * len;
        inside(a, b) && inside(b, c) && inside(c, a)
    })
}
fn unproject(view: &View, px: (f64, f64), size: (u32, u32)) -> Vector3 {
    let (right, up, _) = view.basis();
    let (w, h) = (size.0.max(1) as f64, size.1.max(1) as f64);
    let world_w = view.height * w / h;
    view.target
        + right * ((px.0 - w * 0.5) / w * world_w)
        + up * (-(px.1 - h * 0.5) / h * view.height)
}

/// Where the pointer ray meets the sketch plane, in sketch coordinates.
fn sketch_uv(view: &View, px: (f64, f64), size: (u32, u32), f: &Feature) -> Option<[f64; 2]> {
    let (u, w, n) = f.plane.axes();
    let (origin, ray, n) = (unproject(view, px, size), view.basis().2, v(n));
    let along = ray.dot(&n);
    if along.abs() < 1e-6 {
        return None;
    }
    let on_plane = n * f.offset;
    let hit = origin + ray * ((on_plane - origin).dot(&n) / along) - on_plane;
    Some([hit.dot(&v(u)), hit.dot(&v(w))])
}

fn stl_bytes(tri: &TriMesh) -> Vec<u8> {
    let mut out = vec![0u8; 80];
    out[..12].copy_from_slice(b"RCAD Modeler");
    out.extend((tri.tris.len() as u32).to_le_bytes());
    for t in &tri.tris {
        let [a, b, c] = t.map(|i| v(tri.points[i]));
        let n = (b - a).cross(&(c - a));
        let n = n * (1. / n.length().max(1e-300));
        for p in [n, a, b, c] {
            for x in [p.x, p.y, p.z] {
                out.extend((x as f32).to_le_bytes());
            }
        }
        out.extend([0u8; 2]);
    }
    out
}

fn companion() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let here = exe.parent()?;
    let project = if here.parent()?.ends_with("target") {
        here.parent()?.parent()?
    } else {
        here
    };
    let other = project.parent()?.join("rust-cad-viewer");
    [
        other.join("RCAD Viewer.exe"),
        here.join("RCAD Viewer.exe"),
        other.join("target/release/rcadview.exe"),
        here.join("rcadview.exe"),
    ]
    .into_iter()
    .find(|p| p.is_file())
}

fn num(x: f64) -> String {
    let s = format!("{x:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn mm(x: &mut f64) -> egui::DragValue<'_> {
    egui::DragValue::new(x).speed(0.25).suffix(" mm")
}

/// A copy of a sketch shape with every point moved by `m`. Circles stay circles.
fn mapped(shape: &Shape, m: impl Fn([f64; 2]) -> [f64; 2]) -> Shape {
    match shape {
        Shape::Circle { x, y, r } => {
            let c = m([*x, *y]);
            Shape::Circle {
                x: c[0],
                y: c[1],
                r: *r,
            }
        }
        Shape::Construction(a, b) => Shape::Construction(m(*a), m(*b)),
        Shape::Spline(p) => Shape::Spline(p.iter().map(|q| m(*q)).collect()),
        Shape::Open(p) => Shape::Open(p.iter().map(|q| m(*q)).collect()),
        Shape::OpenSpline(p) => Shape::OpenSpline(p.iter().map(|q| m(*q)).collect()),
        Shape::Conic { .. } => Shape::Open(shape.outline().into_iter().map(m).collect()),
        Shape::Arcs(v) => {
            // A mirror reverses the turn of every arc.
            let (o, x, y) = (m([0., 0.]), m([1., 0.]), m([0., 1.]));
            let det = (x[0] - o[0]) * (y[1] - o[1]) - (x[1] - o[1]) * (y[0] - o[0]);
            Shape::Arcs(
                v.iter()
                    .map(|q| {
                        let p = m([q[0], q[1]]);
                        [p[0], p[1], q[2] * det.signum()]
                    })
                    .collect(),
            )
        }
        other => Shape::Poly(other.outline().into_iter().map(m).collect()),
    }
}

/// Every edge of the other sketch shapes: closed outlines, and centre lines as single edges.
/// Curves are the polygon that the sketch already draws for them.
fn sketch_edges(shapes: &[Shape], skip: usize) -> Vec<([f64; 2], [f64; 2])> {
    shapes
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != skip)
        .flat_map(|(_, s)| s.edges())
        .collect()
}

/// Where the line a to b, extended without limit, meets each edge: the parameter t of the
/// point a + t (b - a), with t = 0 at a and t = 1 at b. Parallel edges never meet it.
fn line_hits(a: [f64; 2], b: [f64; 2], edges: &[([f64; 2], [f64; 2])]) -> Vec<f64> {
    let cross = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
    let d = [b[0] - a[0], b[1] - a[1]];
    edges
        .iter()
        .filter_map(|&(p, q)| {
            let e = [q[0] - p[0], q[1] - p[1]];
            let den = cross(d, e);
            if den.abs() < 1e-12 * d[0].hypot(d[1]) * e[0].hypot(e[1]) {
                return None;
            }
            let w = [p[0] - a[0], p[1] - a[1]];
            let (t, u) = (cross(w, e) / den, cross(w, d) / den);
            (-1e-9..=1. + 1e-9).contains(&u).then_some(t)
        })
        .collect()
}

/// Sketch trim of a centre line: the end `at_b` (or the start) is cut back to the nearest
/// edge that crosses the line. None when nothing crosses it.
fn trim_line(
    a: [f64; 2],
    b: [f64; 2],
    at_b: bool,
    edges: &[([f64; 2], [f64; 2])],
) -> Option<Shape> {
    let hits = line_hits(a, b, edges)
        .into_iter()
        .filter(|t| *t > 1e-6 && *t < 1. - 1e-6);
    let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    if at_b {
        hits.reduce(f64::max).map(|t| Shape::Construction(a, at(t)))
    } else {
        hits.reduce(f64::min).map(|t| Shape::Construction(at(t), b))
    }
}

/// Sketch extend of a centre line: the end `at_b` (or the start) grows along the line to the
/// first edge it reaches. None when it points away from everything.
fn extend_line(
    a: [f64; 2],
    b: [f64; 2],
    at_b: bool,
    edges: &[([f64; 2], [f64; 2])],
) -> Option<Shape> {
    let hits = line_hits(a, b, edges);
    let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    if at_b {
        hits.into_iter()
            .filter(|t| *t > 1. + 1e-6)
            .reduce(f64::min)
            .map(|t| Shape::Construction(a, at(t)))
    } else {
        hits.into_iter()
            .filter(|t| *t < -1e-6)
            .reduce(f64::max)
            .map(|t| Shape::Construction(at(t), b))
    }
}

/// A parabola or hyperbola branch whose axis runs from the vertex `a` toward the point `p`.
fn conic_through(a: [f64; 2], p: [f64; 2], hyper: bool) -> Option<Shape> {
    let (dx, dy) = (p[0] - a[0], p[1] - a[1]);
    let d = dx.hypot(dy);
    if d < 1e-9 {
        return None;
    }
    let angle = dy.atan2(dx).to_degrees();
    Some(Shape::Conic {
        x: a[0],
        y: a[1],
        a: d / 2.,
        b: d / 2.,
        // A parabola opens along its local Y, a hyperbola branch along its local X.
        rot: if hyper { angle } else { angle - 90. },
        span: if hyper { 1.2 } else { d },
        hyper,
    })
}

/// Sketch trim by click. `points` is the line the click landed on (a closed loop when `closed`).
/// The stretch of it between the two nearest crossings with `edges`, one on each side of the
/// click, is cut away. Returns the pieces that remain: one open chain for a closed loop, up to
/// two for an open line, and none when an open line has no crossing at all.
fn trim_at(
    points: &[[f64; 2]],
    closed: bool,
    click: [f64; 2],
    edges: &[([f64; 2], [f64; 2])],
) -> Option<Vec<Vec<[f64; 2]>>> {
    let n = points.len();
    let segs = if closed { n } else { n.checked_sub(1)? };
    if segs == 0 {
        return None;
    }
    let at = |k: usize| points[k % n];
    // Position along the line: the segment number plus the fraction of that segment.
    let pt = |s: f64| {
        let k = s.floor() as usize;
        let (p, q, u) = (at(k), at(k + 1), s - k as f64);
        [p[0] + (q[0] - p[0]) * u, p[1] + (q[1] - p[1]) * u]
    };
    let mut cuts = vec![];
    let (mut best, mut s_click) = (f64::MAX, 0.);
    for k in 0..segs {
        let (p, q) = (at(k), at(k + 1));
        let d = [q[0] - p[0], q[1] - p[1]];
        let len2 = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
        let u = (((click[0] - p[0]) * d[0] + (click[1] - p[1]) * d[1]) / len2).clamp(0., 1.);
        let gap = (p[0] + d[0] * u - click[0]).hypot(p[1] + d[1] * u - click[1]);
        if gap < best {
            (best, s_click) = (gap, k as f64 + u);
        }
        for &(e1, e2) in edges {
            let e = [e2[0] - e1[0], e2[1] - e1[1]];
            let den = d[0] * e[1] - d[1] * e[0];
            if den.abs() <= 1e-12 * d[0].hypot(d[1]) * e[0].hypot(e[1]) {
                continue;
            }
            let w = [e1[0] - p[0], e1[1] - p[1]];
            let u = (w[0] * e[1] - w[1] * e[0]) / den;
            let v = (w[0] * d[1] - w[1] * d[0]) / den;
            if (0. ..1.).contains(&u) && (-1e-9..=1. + 1e-9).contains(&v) {
                cuts.push(k as f64 + u);
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let before = cuts.iter().rev().find(|s| **s <= s_click).copied();
    let after = cuts.iter().find(|s| **s > s_click).copied();
    // The points of the line from position s0 to s1.
    let chain = |s0: f64, s1: f64| {
        let mut out = vec![pt(s0)];
        let mut k = s0.floor() as usize + 1;
        while (k as f64) < s1 - 1e-12 {
            out.push(at(k));
            k += 1;
        }
        out.push(pt(s1));
        out
    };
    let long = |c: &Vec<[f64; 2]>| c.windows(2).any(|w| w[0] != w[1]);
    if closed {
        if cuts.len() < 2 {
            return None;
        }
        let lo = before.unwrap_or(*cuts.last()? - n as f64);
        let hi = after.unwrap_or(cuts[0] + n as f64);
        return Some(vec![chain(hi, lo + n as f64)]);
    }
    let mut pieces = vec![];
    if let Some(lo) = before.filter(|lo| *lo > 1e-9) {
        pieces.push(chain(0., lo));
    }
    if let Some(hi) = after.filter(|hi| ((n - 1) as f64 - *hi) > 1e-9) {
        pieces.push(chain(hi, (n - 1) as f64));
    }
    if before.is_none() && after.is_none() {
        return Some(vec![]);
    }
    pieces.retain(long);
    Some(pieces)
}

/// Close every loop that the open sketch lines make end to end. Each loop replaces the lines it
/// used with one profile. Lines that do not close are left as they are.
fn join_open(shapes: &[Shape]) -> (Vec<Shape>, usize) {
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-5;
    let mut chains: Vec<(Vec<[f64; 2]>, Vec<usize>)> = shapes
        .iter()
        .enumerate()
        .filter(|(_, s)| s.open() && s.valid() && !matches!(s, Shape::Construction(..)))
        .map(|(i, s)| (s.outline(), vec![i]))
        .collect();
    let (mut used, mut loops) = (vec![], vec![]);
    while let Some((mut cur, mut from)) = chains.pop() {
        loop {
            let (s, e) = (cur[0], *cur.last().unwrap());
            if cur.len() >= 4 && near(s, e) {
                cur.pop();
                loops.push(cur);
                used.extend(from);
                break;
            }
            let hit = chains.iter().position(|(c, _)| {
                [c[0], *c.last().unwrap()]
                    .iter()
                    .any(|p| near(*p, e) || near(*p, s))
            });
            let Some(k) = hit else { break };
            let (mut c, ids) = chains.remove(k);
            from.extend(ids);
            if near(c[0], e) {
                cur.extend(c.into_iter().skip(1));
            } else if near(*c.last().unwrap(), e) {
                c.reverse();
                cur.extend(c.into_iter().skip(1));
            } else {
                if near(c[0], s) {
                    c.reverse();
                }
                c.extend(cur.drain(..).skip(1));
                cur = c;
            }
        }
    }
    let n = loops.len();
    let mut out: Vec<Shape> = shapes
        .iter()
        .enumerate()
        .filter(|(i, _)| !used.contains(i))
        .map(|(_, s)| s.clone())
        .collect();
    out.extend(loops.into_iter().map(Shape::Poly).filter(Shape::valid));
    (out, n)
}

/// Offset of a circle or a slot: both keep their centre line and change only the radius.
fn round_offset(shape: &Shape, d: f64) -> Option<Shape> {
    match shape {
        Shape::Circle { x, y, r } if r + d > 1e-6 => Some(Shape::Circle {
            x: *x,
            y: *y,
            r: r + d,
        }),
        Shape::Slot { x1, y1, x2, y2, r } if r + d > 1e-6 => Some(Shape::Slot {
            x1: *x1,
            y1: *y1,
            x2: *x2,
            y2: *y2,
            r: r + d,
        }),
        _ => None,
    }
}

/// Sketch fillet: every corner of a closed polygon replaced by a true arc of radius `r`.
fn rounded(outline: &[[f64; 2]], r: f64) -> Vec<[f64; 3]> {
    let n = outline.len();
    let mut out = vec![];
    for i in 0..n {
        let (prev, here, next) = (outline[(i + n - 1) % n], outline[i], outline[(i + 1) % n]);
        let (d1, d2) = (
            [prev[0] - here[0], prev[1] - here[1]],
            [next[0] - here[0], next[1] - here[1]],
        );
        let (l1, l2) = (d1[0].hypot(d1[1]), d2[0].hypot(d2[1]));
        let (u1, u2) = ([d1[0] / l1, d1[1] / l1], [d2[0] / l2, d2[1] / l2]);
        let half = (u1[0] * u2[0] + u1[1] * u2[1]).clamp(-1., 1.).acos() / 2.;
        let cut = (r / half.tan()).min(l1.min(l2) * 0.45);
        if r <= 0. || !cut.is_finite() || cut < 1e-9 || half.sin() < 1e-6 {
            out.push([here[0], here[1], 0.]);
            continue;
        }
        let turn = u1[1] * u2[0] - u1[0] * u2[1];
        let bulge = ((std::f64::consts::PI - 2. * half) / 4.).tan() * turn.signum();
        out.push([here[0] + u1[0] * cut, here[1] + u1[1] * cut, bulge]);
        out.push([here[0] + u2[0] * cut, here[1] + u2[1] * cut, 0.]);
    }
    out
}
fn big(ui: &mut egui::Ui, icon: &str, label: &str, enabled: bool, on: bool) -> bool {
    let text = egui::RichText::new(format!("{icon}\n{label}"));
    ui.add_enabled(
        enabled,
        egui::Button::new(text)
            .selected(on)
            .min_size(Vec2::new(86., 44.)),
    )
    .clicked()
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>, initial: Option<PathBuf>) -> Self {
        let mut fonts = egui::FontDefinitions::default();
        fonts.font_data.insert(
            "tools".into(),
            std::sync::Arc::new(egui::FontData::from_static(include_bytes!(
                "../assets/tools.ttf"
            ))),
        );
        fonts
            .families
            .entry(egui::FontFamily::Proportional)
            .or_default()
            .insert(0, "tools".into());
        cc.egui_ctx.set_fonts(fonts);
        let mut visuals = egui::Visuals::light();
        visuals.panel_fill = Color32::from_rgb(233, 237, 242);
        cc.egui_ctx.set_visuals(visuals);

        let rs = cc.wgpu_render_state.clone();
        let canvas = rs
            .as_ref()
            .map(|rs| Canvas::new(&rs.device, &rs.queue, [0.80, 0.85, 0.91, 1.0]));
        let mut view = View::default();
        view.look_along(v(ISO));
        let mut app = App {
            rs,
            canvas,
            view,
            scene: make_scene(&[], MeshStyle::ShadedEdges),
            scene_dirty: true,
            fit_pending: true,
            features: vec![], design:Default::default(),design_draft:None,
            cache: vec![],
            errors: vec![],
            body: None,
            tri: TriMesh::default(),
            path: None,
            dirty: false,
            undo: vec![],
            redo: vec![],
            edit: None,
            selected: None,
            tab: Tab::Features,
            render_background:automation::Background::Dark,
            style: MeshStyle::ShadedEdges,
            grid: 1.,
            density: 7.85,material:"Steel".into(),drawing:Default::default(),dim_window:Default::default(),
            cursor_uv: None,
            status: "Pick a feature on the Features tab to start: sketch a closed profile, then confirm.".into(),
            title: String::new(),
            mass_open: false,
            cost_open: false,
            cost_inputs: [60., 30., 1.],
            cost_result: None,
            study_open: false,
            cam_open: false,
            mold_open: false,
            study: StudyCfg::default(),
            cam: CamCfg::default(),
            mold_offset: 0.,
            mold_margin: 5.,
            mold_shrink: 0.02,
            study_result: None,
            study_error: None,
            cam_result: None,
            mold_error: None,
            help_open: false,
            viewer: None,
            rollback: None,
            assembly: None,sheets:vec![],sheet:0,zoom:1.,texture:None,
            round: 2.,
            offset: 2.,
            explode: 0.,
            face_cache: None,
            copy_step: [10., 0.],
            control: None,
        };
        if let Some(path) = initial {
            app.load(&path);
        }
        app
    }

    // ------------------------------------------------------------ agent control

    fn start_control(&mut self, ctx: &egui::Context, launch: Option<ControlLaunch>) {
        let Some(c) = launch else { return };
        let wake = ctx.clone();
        match control::start(c.port, c.token, move || wake.request_repaint()) {
            Ok((requests, port)) => {
                eprintln!(
                    "rcadmodel: agent control on 127.0.0.1:{port}; token file {}",
                    automation::shown(&c.token_file)
                );
                self.status = format!(
                    "Agent control on 127.0.0.1:{port}. Token file: {}",
                    automation::shown(&c.token_file)
                );
                self.control = Some((requests, c.roots));
            }
            Err(e) => self.status = format!("Agent control is off: {e:#}"),
        }
    }

    fn serve_control(&mut self, ctx: &egui::Context) {
        let Some((requests, _)) = &self.control else {
            return;
        };
        let pending: Vec<control::Request> = requests.try_iter().collect();
        for request in pending {
            let reply = self.control_request(&request.method, &request.params);
            request.reply.send(reply).ok();
            ctx.request_repaint();
        }
    }

    fn control_request(&mut self, method: &str, params: &serde_json::Value) -> control::Reply {
        let internal = |e: anyhow::Error| (-32000, format!("{e:#}"));
        match method {
            "ui.inspect" => Ok(self.ui_state()),
            "resource.read" => {
                let uri = params["uri"].as_str().unwrap_or_default();
                let mut m = self.take_model();
                let reply =
                    automation::read_resource(&m, uri).map_err(|e| (-32002, format!("{e:#}")));
                self.cache = std::mem::take(&mut m.cache);
                reply
            }
            "ui.screenshot" => self
                .tool_call("ui_screenshot", params)
                .map(|c| serde_json::json!({"content": c}))
                .map_err(internal),
            "tool.call" => {
                let name = params["name"].as_str().unwrap_or_default();
                let args = params
                    .get("arguments")
                    .cloned()
                    .unwrap_or(serde_json::json!({}));
                automation::validate(name, &args, true).map_err(|m| (-32602, m))?;
                Ok(match self.tool_call(name, &args) {
                    Ok(content) => serde_json::json!({"content": content}),
                    Err(e) => automation::failure(format!("{e:#}")),
                })
            }
            other => Err((-32601, format!("method not found: {other}"))),
        }
    }

    fn canvas_size(&self) -> (u32, u32) {
        self.canvas
            .as_ref()
            .map(|c| c.size())
            .filter(|(w, h)| *w > 1 && *h > 1)
            .unwrap_or(automation::FRAME)
    }

    /// The window's document as the agent tools see it. Its feature cache moves in, so
    /// tools don't rebuild what the window already built.
    fn take_model(&mut self) -> automation::Model {
        automation::Model {
            features: self.features.clone(),
            design: self.design.clone(),
            drawing: self.drawing.clone(),
            cache: std::mem::take(&mut self.cache),
            errors: self.errors.clone(),
            body: self.body.clone(),
            tri: self.tri.clone(),
            undo: self.undo.clone(),
            redo: self.redo.clone(),
            rollback: self.rollback,
            assembly: self.assembly.clone(),
            path: self.path.clone(),
            dirty: self.dirty,
            density: self.density,
            material: self.material.clone(),
            style: self.style,
            view: self.view.clone(),
            background: self.render_background,
            size: self.canvas_size(),
            refit: false,
        }
    }

    fn put_model(&mut self, m: automation::Model) {
        if m.refit {
            self.viewer = None;
        }
        if self.design != m.design || m.refit {
            self.design_draft = None;
        }
        self.design = m.design;
        self.features = m.features;
        self.cache = m.cache;
        self.undo = m.undo;
        self.redo = m.redo;
        self.rollback = m.rollback;
        self.assembly = m.assembly;
        self.path = m.path;
        self.dirty = m.dirty;
        self.density = m.density;
        self.material = m.material;
        self.drawing = m.drawing;
        self.render_background = m.background;
        self.style = m.style;
        self.view = m.view;
        self.selected = None;
        self.fit_pending = m.refit;
        self.rebuild();
    }

    fn ui_state(&mut self) -> serde_json::Value {
        let m = self.take_model();
        let document = automation::inspect(&m)["document"].clone();
        let selected = self
            .selected
            .and_then(|i| self.features.get(i))
            .map(|f| f.name.clone());
        let editing = self.edit.as_ref().map(|e| e.f.name.clone());
        self.cache = m.cache;
        serde_json::json!({
            "document": document,
            "status": self.status,
            "selected": selected,
            "editing": editing,
            "canvas": self.canvas_size(),
            "roots": self.control.as_ref().map(|(_, r)| r.describe()),
        })
    }

    /// Run an agent tool on the window's own document.
    fn tool_call(
        &mut self,
        name: &str,
        args: &serde_json::Value,
    ) -> anyhow::Result<Vec<serde_json::Value>> {
        match name {
            "ui_inspect" => automation::json_content(&self.ui_state()),
            "ui_screenshot" => {
                let side = automation::max_side(args)?;
                let mut m = self.take_model();
                let png = automation::preview(&m, side, 0.);
                self.cache = std::mem::take(&mut m.cache);
                Ok(vec![automation::image_content(&png?)])
            }
            _ => {
                anyhow::ensure!(
                    self.edit.is_none(),
                    "finish or cancel the open sketch in the window first"
                );
                anyhow::ensure!(
                    self.sheets.is_empty(),
                    "the window shows an embedded drawing image, which tools can't edit"
                );
                let roots = self
                    .control
                    .as_ref()
                    .map(|(_, r)| r.clone())
                    .unwrap_or_default();
                let mut m = self.take_model();
                let done = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    automation::call(&mut m, &roots, name, args)
                }));
                if matches!(&done, Ok(Ok(_)))
                    && !matches!(
                        name,
                        "doc_inspect"
                            | "edges_list"
                            | "assembly_check"
                            | "render_preview"
                            | "doc_export"
                            | "list_formats"
                    )
                {
                    self.put_model(m);
                    self.status = format!("Agent: {name}");
                } else {
                    self.cache = m.cache;
                }
                done.unwrap_or_else(|_| {
                    anyhow::bail!("RCAD Modeler could not process this request")
                })
            }
        }
    }

    // ---------------------------------------------------------------- model

    fn rebuild(&mut self) {
        self.face_cache = None;
        if self.assembly.is_some() {
            self.refresh_assembly();
            return;
        }
        let built = self.rollback.unwrap_or(usize::MAX).min(self.features.len());
        let (body, errors) = model::rebuild(&self.features[..built], &mut self.cache);
        self.tri = body.as_ref().map(model::mesh).unwrap_or_default();
        self.body = body;
        self.refresh_scene();
        if let Some(i) = errors.iter().position(|e| e.is_some()) {
            self.status = format!("{}: {}", self.features[i].name, errors[i].as_ref().unwrap());
        }
        self.errors = errors;
        // Live link: a viewer we started shows the new shape as soon as the file changes.
        let alive = self
            .viewer
            .as_mut()
            .is_some_and(|(child, _)| matches!(child.try_wait(), Ok(None)));
        if alive && self.body.is_some() {
            let path = self.viewer.as_ref().unwrap().1.clone();
            if let Err(e) = self.write_link(&path) {
                self.status = format!("Viewer link failed: {e}");
            }
        }
    }
    fn commit(&mut self, features: Vec<Feature>) {
        if let Err(e) = self.design.check_edits(&features) {
            self.status = e;
            return;
        }
        self.rollback = None;
        self.undo.push((
            std::mem::replace(&mut self.features, features),
            self.design.clone(),
        ));
        self.redo.clear();
        self.dirty = true;
        self.rebuild();
    }

    fn step_back(&mut self, redo: bool) {
        if self.edit.is_some() {
            return;
        }
        let (from, to) = if redo {
            (&mut self.redo, &mut self.undo)
        } else {
            (&mut self.undo, &mut self.redo)
        };
        if let Some((features, design)) = from.pop() {
            self.design_draft = None;
            self.rollback = None;
            to.push((
                std::mem::replace(&mut self.features, features),
                std::mem::replace(&mut self.design, design),
            ));
            self.dirty = true;
            self.selected = None;
            self.rebuild();
        }
    }

    fn start(&mut self, kind: Kind, cut: bool) {
        if self.edit.is_some() || self.assembly.is_some() || !self.sheets.is_empty() {
            return;
        }
        if self.rollback.take().is_some() {
            self.rebuild();
        }
        if self.body.is_none() && (cut || !kind.base()) {
            self.status =
                "Add a base feature first (Extruded, Revolved or Lofted Boss/Base).".into();
            return;
        }
        let probe = Feature::new(kind, cut, 0);
        let number = self
            .features
            .iter()
            .filter(|f| f.label() == probe.label())
            .count()
            + 1;
        let mut number = number;
        let mut f = Feature::new(kind, cut, number);
        while self.features.iter().any(|g| g.name == f.name) {
            number += 1;
            f = Feature::new(kind, cut, number);
        }
        if let Some(part) = &self.body {
            if !part.contains_key(&f.target)
                && let Some(name) = part.keys().next()
            {
                f.target = name.clone();
            }
            if kind == Kind::Body {
                f.other = part
                    .keys()
                    .find(|name| **name != f.target)
                    .cloned()
                    .unwrap_or_else(|| "Body2".into());
            }
        }
        let repeatable = |g: &&Feature| g.kind.sketched() || g.kind == Kind::Hole;
        let chosen = self.selected.and_then(|i| self.features.get(i));
        if let Some(last) = chosen.or(self.features.last()) {
            f.plane = last.plane;
        }
        if kind.repeats() {
            if kind != Kind::FillPattern {
                f.plane = Plane::Right;
            }
            f.source = chosen
                .filter(repeatable)
                .or(self.features.iter().rev().find(repeatable))
                .map(|g| g.name.clone())
                .unwrap_or_default();
        }
        if kind == Kind::SheetMetal {
            f.locations = vec![[0., 0., 0.], [40., 0., 0.], [40., 30., 0.]];
        }
        if kind == Kind::Rib {
            f.locations = vec![[10., 0., 0.], [10., 20., 0.]];
        }
        if kind == Kind::Member {
            f.locations = vec![[0., 0., 0.], [100., 0., 0.], [100., 60., 0.]];
            f.target = f.name.clone();
        }
        if kind == Kind::EdgeFlange {
            let base = self
                .features
                .iter()
                .rev()
                .find(|g| g.kind == Kind::SheetMetal);
            f.source = base.map(|g| g.name.clone()).unwrap_or_default();
            f.target = base.map_or(f.target.clone(), |g| g.target.clone());
        }
        let tool = if kind.sketched() {
            Draw::Line
        } else {
            Draw::Select
        };
        self.begin(Edit {
            index: None,
            f,
            tool,
            pending: vec![],
            bulges: vec![],
            picked: None,
            candidates: vec![],
        });
    }

    fn begin(&mut self, mut edit: Edit) {
        let kind = edit.f.kind;
        if matches!(kind, Kind::Chamfer | Kind::Fillet) {
            // Edges are picked on the body as it was before this feature.
            let before = match edit.index {
                Some(0) => None,
                Some(i) => self.cache.get(i - 1).and_then(|c| c.1.clone()),
                None => self.body.clone(),
            };
            edit.candidates = before
                .as_ref()
                .map(model::straight_edges)
                .unwrap_or_default();
            self.status = "Click the straight outside edges to trim (click again to remove), set the size, then confirm with OK.".into();
        } else if kind.sketched() {
            self.normal_to(edit.f.plane);
            self.tab = Tab::Sketch;
            self.status =
                "Sketch a closed profile, set the parameters on the left, then confirm with OK."
                    .into();
        } else if kind == Kind::Hole {
            self.normal_to(edit.f.plane);
            self.status = "Set Offset to the face height, click the hole position, set the sizes, then confirm with OK.".into();
        } else {
            self.status = "Set the values on the left, then confirm with OK.".into();
        }
        self.edit = Some(edit);
    }

    fn finish(&mut self, ok: bool) {
        let Some(mut edit) = self.edit.take() else {
            return;
        };
        let kind = edit.f.kind;
        if ok {
            if let Err(e) = edit.f.solve_sketch() {
                self.status = e;
                self.edit = Some(edit);
                return;
            }
            let missing = if edit.f.name.trim().is_empty()
                || self
                    .features
                    .iter()
                    .enumerate()
                    .any(|(i, g)| Some(i) != edit.index && g.name == edit.f.name)
            {
                Some("Choose a unique feature name.")
            } else if kind.sketched() && !edit.f.shapes.iter().any(|s| s.valid()) {
                Some("Draw at least one closed profile before confirming.")
            } else if matches!(kind, Kind::Chamfer | Kind::Fillet) && edit.f.edges.is_empty() {
                Some("Click at least one edge before confirming.")
            } else if kind.repeats() && edit.f.source.is_empty() {
                Some("Choose the feature to repeat before confirming.")
            } else {
                None
            };
            if let Some(missing) = missing {
                self.status = missing.into();
                self.edit = Some(edit);
                return;
            }
            let mut features = self.features.clone();
            let index = match edit.index {
                Some(i) => {
                    let old = features[i].name.clone();
                    for child in &mut features[i + 1..] {
                        if child.source == old {
                            child.source = edit.f.name.clone()
                        }
                    }
                    features[i] = edit.f;
                    i
                }
                None => {
                    features.push(edit.f);
                    features.len() - 1
                }
            };
            self.status = format!("{} rebuilt.", features[index].name);
            self.commit(features);
            self.selected = Some(index);
        } else {
            self.status = "Cancelled.".into();
        }
        self.tab = Tab::Features;
        if kind.sketched() || kind == Kind::Hole {
            self.view.look_along(v(ISO));
            self.fit_pending = true;
        }
    }
    fn normal_to(&mut self, plane: Plane) {
        self.view.look_along(v(plane.axes().2));
        self.fit_pending = true;
    }

    fn fit(&mut self, size: (u32, u32)) {
        let mut reach: f64 = 0.;
        let mut centre = Vector3::ZERO;
        if let Some((lo, hi)) = self.tri.bounds() {
            centre = (v(lo) + v(hi)) * 0.5;
            reach = (v(hi) - v(lo)).length();
        }
        if let Some(edit) = &self.edit {
            for p in edit.f.shapes.iter().flat_map(|s| s.outline()) {
                reach = reach.max((v(edit.f.point(edit.f.offset, p)) - centre).length() * 2.);
            }
        }
        let aspect = (size.0 as f64 / size.1.max(1) as f64).min(1.);
        self.view.target = centre;
        self.view.height = if reach > 1e-9 {
            reach * 1.35 / aspect
        } else {
            160.
        };
    }

    // ---------------------------------------------------------------- files

    fn discard_ok(&self) -> bool {
        (!self.dirty && self.edit.is_none())
            || rfd::MessageDialog::new()
                .set_title(APP_NAME)
                .set_description("This part has unsaved changes. Discard them?")
                .set_buttons(rfd::MessageButtons::YesNo)
                .show()
                == rfd::MessageDialogResult::Yes
    }

    fn reset(&mut self, features: Vec<Feature>, path: Option<PathBuf>) {
        self.viewer = None;
        self.features = features;
        self.design = Default::default();
        self.drawing = Default::default();
        self.design_draft = None;
        self.path = path;
        self.cache.clear();
        self.undo.clear();
        self.redo.clear();
        self.edit = None;
        self.assembly = None;
        self.sheets.clear();
        self.sheet = 0;
        self.zoom = 1.;
        self.texture = None;
        self.rollback = None;
        self.selected = None;
        self.dirty = false;
        self.tab = Tab::Features;
        self.rebuild();
        self.view.look_along(v(ISO));
        self.fit_pending = true;
    }

    fn load(&mut self, path: &Path) {
        if import::ext(path) == "rcadd" {
            let result = (|| -> Result<(), String> {
                let (source, options, density) = drawing::Options::read(path)?;
                if import::ext(&source) == "rcada" {
                    let text = std::fs::read_to_string(&source).map_err(|e| e.to_string())?;
                    let (asm, _) = Assembly::from_text(&text, &source)?;
                    self.reset(vec![], Some(source));
                    self.assembly = Some(asm);
                    self.refresh_assembly();
                } else {
                    let text = std::fs::read_to_string(&source).map_err(|e| e.to_string())?;
                    let (features, design) = model::Design::load(&text)?;
                    self.reset(features, Some(source));
                    self.design = design;
                }
                self.drawing = options;
                self.density = density;
                Ok(())
            })();
            self.status = match result {
                Ok(()) => {
                    "Linked drawing loaded. Make Drawing exports DXF. Save edits the source model."
                        .into()
                }
                Err(e) => e,
            };
            return;
        }
        if import::foreign(path) {
            let result = if import::ext(path) == "slddrw" {
                Err("Drawing sheet".to_string())
            } else {
                import::geometry(path)
            };
            match result {
                Ok(asm) => {
                    self.reset(vec![], Some(path.to_owned()));
                    self.assembly = Some(asm);
                    self.refresh_assembly();
                    self.status = format!(
                        "Reference geometry · {} triangles · verify configuration and dimensions. Save creates an RCAD assembly.",
                        self.tri.tris.len()
                    );
                }
                Err(error) => match import::previews(path) {
                    Ok(images) => {
                        self.reset(vec![], Some(path.to_owned()));
                        self.sheets = images;
                        self.status = format!("{error} · embedded image only");
                    }
                    Err(e) => self.status = format!("Could not load: {error} {e}"),
                },
            }
            return;
        }

        if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("rcada"))
        {
            return self.load_assembly(path);
        }
        match std::fs::read_to_string(path)
            .map_err(|e| e.to_string())
            .and_then(|t| model::Design::load(&t))
        {
            Ok((features, design)) => {
                self.status = format!("Opened {}", path.display());
                self.reset(features, Some(path.to_path_buf()));
                self.density = design.density;
                self.material = design.material.clone();
                self.design = design;
            }
            Err(error) => self.status = format!("Could not open {}: {error}", path.display()),
        }
    }

    fn open_dialog(&mut self) {
        if self.discard_ok()
            && let Some(path) = rfd::FileDialog::new()
                .add_filter(
                    "RCAD, SOLIDWORKS or STEP",
                    &[
                        "rcadm", "rcada", "rcadd", "sldprt", "sldasm", "slddrw", "step", "stp",
                    ],
                )
                .pick_file()
        {
            self.load(&path);
        }
    }

    fn save(&mut self, ask: bool) {
        if let Err(e) = self.complete() {
            self.status = e;
            return;
        }
        if self.edit.is_some() {
            self.status = "Confirm or cancel the sketch before saving.".into();
            return;
        }
        if !self.sheets.is_empty() {
            self.status = "Use Save PNG to save the embedded image.".into();
            return;
        }
        let ask = ask || self.path.as_deref().is_some_and(import::foreign);
        let asm = self.assembly.is_some();
        let path = match (&self.path, ask) {
            (Some(path), false) => path.clone(),
            _ => {
                let Some(path) = rfd::FileDialog::new()
                    .add_filter(
                        if asm { "RCAD assembly" } else { "RCAD model" },
                        &[if asm { "rcada" } else { "rcadm" }],
                    )
                    .set_file_name(format!(
                        "{}.{}",
                        self.part_name(),
                        if asm { "rcada" } else { "rcadm" }
                    ))
                    .save_file()
                else {
                    return;
                };
                path
            }
        };
        if import::ext(&path) != if asm { "rcada" } else { "rcadm" } {
            self.status = "Choose the matching RCAD extension.".into();
            return;
        }
        // The part file carries its material.
        self.design.material = self.material.clone();
        self.design.density = self.density;
        let text = match &self.assembly {
            Some(asm) => asm.to_text(),
            None => self.design.save(&self.features),
        };
        match std::fs::write(&path, text) {
            Ok(()) => {
                self.status = format!("Saved {}", path.display());
                self.path = Some(path);
                if let Some((_, link)) = &self.viewer
                    && let Err(e) = self.write_link(link)
                {
                    self.status = format!("Part saved, viewer link failed: {e}");
                }
                self.dirty = false;
            }
            Err(error) => self.status = format!("Could not save: {error}"),
        }
    }

    fn part_name(&self) -> String {
        self.path.as_ref().and_then(|p| p.file_stem()).map_or(
            if self.assembly.is_some() {
                "Assem1"
            } else {
                "Part1"
            }
            .to_string(),
            |s| s.to_string_lossy().into_owned(),
        )
    }

    fn write_step(&self, path: &Path) -> Result<(), String> {
        let body = self
            .body
            .as_ref()
            .ok_or("There is no body yet. Add a feature first.")?;
        let temp = path.with_extension("step.tmp");
        std::fs::write(&temp, model::step_text(body))
            .and_then(|()| std::fs::rename(&temp, path))
            .map_err(|e| e.to_string())
    }

    fn complete(&self) -> Result<(), String> {
        if self
            .assembly
            .as_ref()
            .is_some_and(|a| !a.missing.is_empty())
        {
            return Err("Incomplete assembly. Resolve missing components first.".into());
        }
        Ok(())
    }
    fn ready(&self) -> Result<(), String> {
        self.complete()?;
        if self.edit.is_some() || self.rollback.is_some() || self.errors.iter().any(Option::is_some)
        {
            return Err(
                "Finish editing, roll to end and fix feature errors before exporting.".into(),
            );
        }
        Ok(())
    }
    fn export(&mut self, stl: bool) {
        if let Err(e) = self.ready() {
            self.status = e;
            return;
        }
        if self.tri.tris.is_empty() || (!stl && self.body.is_none()) {
            self.status = "There is no body yet. Add a feature first.".into();
            return;
        }
        let (name, ext) = if stl {
            ("STL model", "stl")
        } else {
            ("STEP model", "step")
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, &[ext])
            .set_file_name(format!("{}.{ext}", self.part_name()))
            .save_file()
        else {
            return;
        };
        let done = if stl {
            std::fs::write(&path, stl_bytes(&self.tri)).map_err(|e| e.to_string())
        } else {
            self.write_step(&path)
        };
        self.status = match done {
            Ok(()) => format!("Exported {}", path.display()),
            Err(error) => format!("Could not export: {error}"),
        };
    }

    /// The viewer gets the exact display mesh as STL (its STEP reader cannot take joined bodies).
    /// Written under a temporary name first, so the viewer never reads half a file. A small
    /// note beside it says which model it came from, so the viewer can send it back for editing.
    fn write_link(&self, path: &Path) -> Result<(), String> {
        self.ready()?;
        if self.tri.tris.is_empty() {
            return Err("There is no body yet. Add a feature first.".into());
        }
        let temp = path.with_extension("stl.tmp");
        std::fs::write(&temp, stl_bytes(&self.tri))
            .and_then(|()| std::fs::rename(&temp, path))
            .map_err(|e| e.to_string())?;
        if let Some(source) = &self.path {
            std::fs::write(path.with_extension("source"), source.display().to_string())
                .map_err(|e| e.to_string())?;
        } else {
            let _ = std::fs::remove_file(path.with_extension("source"));
        }
        Ok(())
    }

    /// Writes a DXF sheet with front, top, right and isometric views and opens it in the viewer.
    fn drawing_controls(&mut self, ui: &mut egui::Ui) {
        ui.menu_button("Drawing options",|ui|{
            ui.checkbox(&mut self.drawing.hidden,"Include hidden edges");
            let mut enabled=self.drawing.section.is_some();
            if ui.checkbox(&mut enabled,"Hatched section A-A").changed(){
                self.drawing.section=enabled.then_some((2,0.5));
            }
            if let Some((axis,t))=&mut self.drawing.section{
                ui.horizontal(|ui|{
                    for (k,label) in ["X","Y","Z"].iter().enumerate(){ui.radio_value(axis,k,*label);}
                });
                ui.label("Position within model bounds");
                let mut percent=*t*100.;
                if ui.add(egui::Slider::new(&mut percent,0.1..=99.9).suffix("%")).changed(){*t=percent/100.;}
            }
            ui.separator();
            if ui.button("Dimension on the sheet…").clicked() {
                ui.close();
                self.dim_window.open = true;
            }
            drawing_sheet_editor(ui,&mut self.drawing);
            ui.separator();
            if ui.button("Export sheet-metal flat pattern…").clicked(){
                ui.close();
                self.status=match self.export_flat(){Ok(Some(path))=>format!("Flat pattern saved to {}.",path.display()),Ok(None)=>self.status.clone(),Err(e)=>e};
            }
            if ui.button("Save linked drawing…").clicked(){
                ui.close();
                self.status=match self.save_link(){Ok(Some(path))=>format!("Saved {}. Reopen to use current model geometry.",path.display()),Ok(None)=>self.status.clone(),Err(e)=>e};
            }
            ui.weak("Save beside the model. Open the .rcadd to load its source and drawing options, then choose Make Drawing for DXF.");
        });
    }
    fn save_link(&self) -> Result<Option<PathBuf>, String> {
        self.ready()?;
        if self.dirty {
            return Err("Save the model before linking a drawing.".into());
        }
        let source = self.path.as_ref().ok_or("Save the model first.")?;
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Linked RCAD drawing", &["rcadd"])
            .set_directory(source.parent().unwrap_or(Path::new(".")))
            .set_file_name(format!("{}.rcadd", self.part_name()))
            .save_file()
        else {
            return Ok(None);
        };
        let data = self.drawing.link(&path, source, self.density)?;
        automation::write_file(&path, data.as_bytes(), true).map_err(|e| e.to_string())?;
        Ok(Some(path))
    }
    fn export_flat(&self) -> Result<Option<PathBuf>, String> {
        let sheet = |i: &usize| self.features[*i].kind == Kind::SheetMetal;
        let i = self
            .selected
            .filter(sheet)
            .or((0..self.features.len()).find(|i| sheet(i) && !self.features[*i].suppressed))
            .ok_or("Add a Sheet Metal Base Flange first.")?;
        let f = &self.features[i];
        let flat = model::developed(&self.features, i)?;
        let Some(path) = rfd::FileDialog::new()
            .add_filter("DXF flat pattern", &["dxf"])
            .set_file_name(format!("{}-flat.dxf", self.part_name()))
            .save_file()
        else {
            return Ok(None);
        };
        std::fs::write(&path, model::flat_dxf(&flat, &f.name)).map_err(|e| e.to_string())?;
        Ok(Some(path))
    }
    /// The sheet as it will export; clicking corners and centres adds dimensions.
    fn sheet_window(&mut self, ctx: &egui::Context) {
        if !self.dim_window.open {
            return;
        }
        if self.tri.tris.is_empty() {
            self.dim_window.open = false;
            self.status = "There is no body yet. Add a feature first.".into();
            return;
        }
        let key = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            self.drawing.json().to_string().hash(&mut h);
            self.part_name().hash(&mut h);
            self.material.hash(&mut h);
            self.density.to_bits().hash(&mut h);
            for p in &self.tri.points {
                p.map(f64::to_bits).hash(&mut h);
            }
            self.tri.tris.hash(&mut h);
            h.finish()
        };
        if self.dim_window.key != key {
            self.dim_window.key = key;
            self.dim_window.preview = drawing::preview(
                &self.tri,
                &self.part_name(),
                self.density,
                &self.material,
                self.drawing.clone(),
            );
        }
        let mut open = true;
        egui::Window::new("Drawing sheet")
            .open(&mut open)
            .default_size([760., 560.])
            .show(ctx, |ui| {
                use drawing::Kind;
                ui.horizontal(|ui| {
                    for (kind, name) in [
                        (Kind::Linear, "Linear"),
                        (Kind::Radius, "Radius"),
                        (Kind::Diameter, "Diameter"),
                        (Kind::Angle, "Angle"),
                    ] {
                        if ui
                            .selectable_value(&mut self.dim_window.picker.kind, kind, name)
                            .clicked()
                        {
                            self.dim_window.picker.points.clear();
                        }
                    }
                    if ui.button("Remove last dimension").clicked() {
                        self.drawing.dimensions.pop();
                    }
                });
                let full = self.drawing.dimensions.len() >= 32;
                ui.label(if full {
                    "A sheet holds at most 32 dimensions."
                } else {
                    self.dim_window.picker.prompt()
                });
                let size = ui.available_size().max(egui::vec2(300., 200.));
                let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
                let preview = &self.dim_window.preview;
                let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
                for (_, l) in &preview.lines {
                    for (x, y) in [(l[0], l[1]), (l[2], l[3])] {
                        lo = [lo[0].min(x), lo[1].min(y)];
                        hi = [hi[0].max(x), hi[1].max(y)];
                    }
                }
                let scale = (rect.width() as f64 / (hi[0] - lo[0]).max(1.))
                    .min(rect.height() as f64 / (hi[1] - lo[1]).max(1.));
                let screen = |x: f64, y: f64| {
                    egui::pos2(
                        rect.left() + ((x - lo[0]) * scale) as f32,
                        rect.bottom() - ((y - lo[1]) * scale) as f32,
                    )
                };
                let painter = ui.painter_at(rect);
                let ink = ui.visuals().text_color();
                for (layer, l) in &preview.lines {
                    let color = match layer.as_str() {
                        "DIMENSIONS" => egui::Color32::from_rgb(60, 170, 90),
                        "HIDDEN" | "HATCH" => ink.gamma_multiply(0.4),
                        _ => ink,
                    };
                    painter.line_segment([screen(l[0], l[1]), screen(l[2], l[3])], (1., color));
                }
                for (at, height, text) in &preview.texts {
                    painter.text(
                        screen(at[0], at[1]),
                        egui::Align2::LEFT_BOTTOM,
                        text,
                        egui::FontId::proportional((height * scale).clamp(7., 28.) as f32),
                        ink,
                    );
                }
                // The snap point under the pointer, within 8 pixels.
                let near = response.hover_pos().filter(|_| !full).and_then(|pointer| {
                    preview
                        .snaps
                        .iter()
                        .map(|s| (screen(s.at[0], s.at[1]).distance(pointer), s))
                        .filter(|(d, _)| *d < 8.)
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .map(|(_, s)| s)
                });
                if let Some(snap) = near {
                    let at = screen(snap.at[0], snap.at[1]);
                    painter.circle_stroke(at, 5., (1.5, egui::Color32::ORANGE));
                    if response.clicked()
                        && let Some(d) = self.dim_window.picker.click(snap)
                    {
                        self.drawing.dimensions.push(d);
                    }
                }
            });
        if !open {
            self.dim_window.open = false;
            self.dim_window.picker.points.clear();
        }
    }

    fn make_drawing(&mut self) {
        if let Err(e) = self.ready() {
            self.status = e;
            return;
        }
        if self.tri.tris.is_empty() {
            self.status = "There is no body yet. Add a feature first.".into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("DXF drawing", &["dxf"])
            .add_filter("PDF drawing", &["pdf"])
            .set_file_name(format!("{}.dxf", self.part_name()))
            .save_file()
        else {
            return;
        };
        let text = drawing::dxf(
            &self.tri,
            &self.part_name(),
            self.density,
            &self.material,
            self.drawing.clone(),
        );
        if import::ext(&path) == "pdf" {
            self.status = match std::fs::write(&path, drawing::pdf(&text)) {
                Ok(()) => format!("Drawing saved to {}.", path.display()),
                Err(error) => format!("Could not save the drawing: {error}"),
            };
            return;
        }
        self.status = match std::fs::write(&path, text) {
            Ok(()) => {
                match companion().map(|exe| std::process::Command::new(exe).arg(&path).spawn()) {
                    Some(Ok(_)) => format!(
                        "Drawing saved to {} and opened in RCAD Viewer.",
                        path.display()
                    ),
                    _ => format!("Drawing saved to {}.", path.display()),
                }
            }
            Err(error) => format!("Could not save the drawing: {error}"),
        };
    }

    fn open_in_viewer(&mut self) {
        let dir = std::env::temp_dir()
            .join("rcad-modeler")
            .join(std::process::id().to_string());
        std::fs::create_dir_all(&dir).ok();
        let path = dir.join(format!("{}.stl", self.part_name()));
        if let Err(error) = self.write_link(&path) {
            self.status = error;
            return;
        }
        let alive = self
            .viewer
            .as_mut()
            .is_some_and(|(child, shown)| *shown == path && matches!(child.try_wait(), Ok(None)));
        if alive {
            self.status = "RCAD Viewer is linked and shows the current part.".into();
            return;
        }
        let Some(exe) = companion() else {
            self.status =
                "Could not find RCAD Viewer.exe in rust-cad-viewer or beside Modeler.".into();
            return;
        };
        self.status = match std::process::Command::new(exe).arg(&path).spawn() {
            Ok(child) => {
                self.viewer = Some((child, path));
                "Opened in RCAD Viewer. It follows every rebuild while it stays open.".into()
            }
            Err(error) => format!("Could not start RCAD Viewer: {error}"),
        };
    }

    // ------------------------------------------------------------- assembly

    fn refresh_scene(&mut self) {
        let meshes: Vec<TriMesh> = match &self.assembly {
            Some(asm) => asm
                .comps
                .iter()
                .filter(|c| c.visible)
                .map(Comp::placed)
                .collect(),
            None => vec![self.tri.clone()],
        };
        self.scene = make_scene(&meshes, self.style);
        self.scene_dirty = true;
    }

    /// In assembly mode the "part" mesh is every visible component merged, so fitting, mass
    /// properties, drawings, STL export and the viewer link all work on the whole assembly.
    fn refresh_assembly(&mut self) {
        let Some(asm) = &self.assembly else { return };
        self.tri = asm.merged(self.explode);
        self.body = None;
        self.refresh_scene();
        let alive = self
            .viewer
            .as_mut()
            .is_some_and(|(child, _)| matches!(child.try_wait(), Ok(None)));
        if alive && !self.tri.tris.is_empty() {
            let path = self.viewer.as_ref().unwrap().1.clone();
            if let Err(e) = self.write_link(&path) {
                self.status = format!("Viewer link failed: {e}");
            }
        }
    }

    fn new_assembly(&mut self) {
        if self.discard_ok() {
            self.reset(vec![], None);
            self.assembly = Some(Assembly::default());
            self.refresh_assembly();
            self.status =
                "Assembly mode: insert saved parts (.rcadm), then place them on the left.".into();
        }
    }

    fn pack_dialog(&mut self) {
        let Some(asm) = &self.assembly else { return };
        let Some(target) = rfd::FileDialog::new()
            .add_filter("RCAD assembly", &["rcada"])
            .set_file_name("assembly.rcada")
            .save_file()
        else {
            return;
        };
        let (Some(dir), Some(name)) = (target.parent(), target.file_name()) else {
            return;
        };
        self.status = match asm.pack(dir, &name.to_string_lossy(), true) {
            Ok(files) => format!("Packed {} files into {}.", files.len(), dir.display()),
            Err(e) => format!("Pack and Go failed: {e}"),
        };
    }

    fn insert_component(&mut self) {
        let Some(paths) = rfd::FileDialog::new()
            .add_filter(
                "RCAD part or assembly, SOLIDWORKS or STEP part",
                &["rcadm", "rcada", "sldprt", "step", "stp"],
            )
            .pick_files()
        else {
            return;
        };
        for path in paths {
            let this = self
                .path
                .as_ref()
                .and_then(|p| std::fs::canonicalize(p).ok());
            if this.is_some() && this == std::fs::canonicalize(&path).ok() {
                self.status = "An assembly cannot contain itself.".into();
                continue;
            }
            match Comp::load(&path) {
                Ok(comp) => {
                    if let Some(asm) = &mut self.assembly {
                        asm.comps.push(comp);
                        asm.selected = Some(asm.comps.len() - 1);
                    }
                    self.dirty = true;
                }
                Err(error) => self.status = format!("Could not insert {}: {error}", path.display()),
            }
        }
        self.refresh_assembly();
        self.fit_pending = true;
    }

    fn load_assembly(&mut self, path: &Path) {
        let text = match std::fs::read_to_string(path) {
            Ok(text) => text,
            Err(error) => {
                self.status = format!("Could not open {}: {error}", path.display());
                return;
            }
        };
        match Assembly::from_text(&text, path) {
            Ok((asm, problems)) => {
                self.reset(vec![], Some(path.to_path_buf()));
                self.assembly = Some(asm);
                self.refresh_assembly();
                self.status = if problems.is_empty() {
                    format!("Opened {}", path.display())
                } else {
                    problems.join(" ")
                };
            }
            Err(error) => self.status = format!("Could not open {}: {error}", path.display()),
        }
    }

    fn assembly_ribbon(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if big(ui, I_BOX, "Insert Components", true, false) {
                self.insert_component();
            }
            if big(ui, I_INFO, "Interference Check", true, false) {
                self.status = self
                    .assembly
                    .as_ref()
                    .map(Assembly::interference)
                    .unwrap_or_default();
            }
            if big(ui, I_INFO, "Mass Properties", true, self.mass_open) {
                self.mass_open = !self.mass_open;
            }
            if big(ui, I_SAVE, "Bill of Materials", true, false) {
                self.save_bom();
            }
            ui.separator();
            if big(ui, I_VIEW, "Simulation", true, self.study_open) {
                self.study_open = !self.study_open;
            }
            if big(ui, I_VIEW, "Manufacturing", true, self.cam_open) {
                self.cam_open = !self.cam_open;
            }
            if big(ui, I_BOX, "Mold", true, self.mold_open) {
                self.mold_open = !self.mold_open;
            }
            if big(ui, I_INFO, "Costing", true, self.cost_open) {
                self.cost_open = !self.cost_open;
            }
            ui.separator();
            if big(ui, I_VIEW, "Open in RCAD Viewer", true, false) {
                self.open_in_viewer();
            }
            self.drawing_controls(ui);
            if big(ui, I_PEN, "Make Drawing", true, false) {
                self.make_drawing();
            }
            if big(ui, I_SAVE, "Export STL", true, false) {
                self.export(true);
            }
            ui.separator();
            if big(ui, I_OPEN, "Close Assembly", true, false) && self.discard_ok() {
                self.reset(vec![], None);
            }
        });
        ui.label(egui::RichText::new("Assembly").strong());
    }

    fn save_bom(&mut self) {
        if let Err(e) = self.complete() {
            self.status = e;
            return;
        }
        let Some(asm) = &self.assembly else { return };
        let mut rows: std::collections::BTreeMap<String, (usize, f64, f64)> = Default::default();
        for c in &asm.comps {
            let row = rows
                .entry(c.label())
                .or_insert((0, c.tri.volume().abs(), c.density));
            row.0 += 1;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name("bom.csv")
            .save_file()
        else {
            return;
        };
        let mut csv = String::from("Item,Part,Qty,Volume each (mm3),Mass each (g)\n");
        for (i, (name, (qty, volume, density))) in rows.iter().enumerate() {
            csv += &format!(
                "{},\"{}\",{qty},{volume:.3},{:.3}\n",
                i + 1,
                name.replace('"', "\"\""),
                volume / 1000. * density
            );
        }
        self.status = match std::fs::write(&path, csv) {
            Ok(()) => format!("Saved {}", path.display()),
            Err(error) => format!("Could not save the bill of materials: {error}"),
        };
    }

    fn assembly_panel(&mut self, ui: &mut egui::Ui) {
        let Some(mut asm) = self.assembly.take() else {
            return;
        };
        ui.label(egui::RichText::new(format!("{I_VIEW}  {}", self.part_name())).strong());
        let explode_before = self.explode;
        let authored = asm.comps.iter().any(|c| c.blast != [0.; 3]);
        ui.horizontal(|ui| {
            ui.label("Explode");
            ui.add(
                egui::DragValue::new(&mut self.explode)
                    .speed(1.)
                    .range(0.0..=100000.)
                    .suffix(if authored { " %" } else { " mm" }),
            );
        });
        if self.explode != explode_before {
            self.refresh_assembly();
        }
        ui.separator();
        if !asm.missing.is_empty() {
            ui.colored_label(
                Color32::RED,
                format!("Incomplete · {} unresolved instances", asm.missing.len()),
            );
            ui.collapsing("Missing components", |ui| {
                for e in &asm.missing {
                    ui.label(e);
                }
            });
            ui.label("Put referenced parts beside the assembly and reopen it.");
        }
        let names: Vec<String> = asm.comps.iter().map(Comp::label).collect();
        let (mut changed, mut remove, mut copy, mut align) = (false, None, None, None);
        let (selected, mut target) = (asm.selected, asm.target.min(names.len().saturating_sub(1)));
        let mut pick = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            for (i, c) in asm.comps.iter_mut().enumerate() {
                ui.push_id(i, |ui| {
                    ui.horizontal(|ui| {
                        changed |= ui.checkbox(&mut c.visible, "").on_hover_text("Show or hide").changed();
                        if ui.selectable_label(selected == Some(i), format!("{I_BOX}  {}<{}>", names[i], i + 1)).clicked() {
                            pick = Some(i);
                        }
                        if ui.small_button("Copy").clicked() {
                            copy = Some(i);
                        }
                        if ui.small_button("×").on_hover_text("Remove").clicked() {
                            remove = Some(i);
                        }
                    });
                    if selected != Some(i) {
                        return;
                    }
                    ui.indent("place", |ui| {
                        if let Some(v)=&c.variant{
                            let mut selected=v.1.active.clone();
                            egui::ComboBox::from_id_salt("variant").selected_text(&selected).show_ui(ui,|ui|{
                                for name in v.1.names(){ui.selectable_value(&mut selected,name.clone(),name);}
                            });
                            if selected!=v.1.active {
                                match c.select_variant(&selected){Ok(())=>changed=true,Err(e)=>self.status=e}
                            }
                        }
                        ui.horizontal(|ui| {
                            for (axis, value) in ["X", "Y", "Z"].iter().zip(c.pos.iter_mut()) {
                                ui.label(*axis);
                                changed |= ui.add(mm(value)).changed();
                            }
                        });
                        changed |= ui.checkbox(&mut c.visible, "Visible").changed();
                        ui.horizontal(|ui| {
                            ui.label("Turn about");
                            for (k, axis) in ["X", "Y", "Z"].iter().enumerate() {
                                changed |= ui.radio_value(&mut c.axis, k, *axis).changed();
                            }
                            changed |= ui.add(egui::DragValue::new(&mut c.angle).speed(1.).suffix("°")).changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Mate to");
                            egui::ComboBox::from_id_salt("target").selected_text(names.get(target).cloned().unwrap_or_default()).show_ui(ui, |ui| {
                                for (k, name) in names.iter().enumerate() {
                                    ui.selectable_value(&mut target, k, format!("{name}<{}>", k + 1));
                                }
                            });
                        });
                        ui.horizontal(|ui| {
                            if ui.button("Coincident: sit on top").clicked() {
                                align = Some((i, 0));
                            }
                            if ui.button("Concentric: centre").clicked() {
                                align = Some((i, 1));
                            }
                        });
                        ui.weak("Seat and centre use bounds. Seat takes the signed gap below.");
                        ui.horizontal(|ui|{ui.label("Gap");ui.add(mm(&mut asm.mate_gap));});
                        ui.collapsing("Local datum points",|ui|{
                            ui.weak("Local XYZ in mm. Point matches all three coordinates. Distance matches one world axis plus the gap.");
                            for (label,p) in ["Child","Parent 1","Parent 2"].into_iter().zip(&mut asm.anchors){
                                ui.label(label);
                                ui.horizontal(|ui|{for x in p{ui.add(mm(x));}});
                            }
                            ui.horizontal_wrapped(|ui|{
                                for (j,text) in ["Point","X","Y","Z"].iter().enumerate(){
                                    if ui.button(*text).clicked(){align=Some((i,3+j));}
                                }
                            });
                            ui.horizontal(|ui|{
                                ui.label("Faces");
                                for (k,label) in ["child","parent"].iter().enumerate(){
                                    ui.label(*label);
                                    ui.add(egui::DragValue::new(&mut asm.face_pair[k]).range(0..=63));
                                }
                                if ui.button("Coincident faces").clicked(){align=Some((i,7));}
                            });
                            if ui.button("Concentric (cylinder axes)").clicked(){align=Some((i,8));}
                            ui.horizontal(|ui|{
                                ui.label("Holes and bosses");
                                for (k,label) in ["child","parent"].iter().enumerate(){
                                    ui.label(*label);
                                    ui.add(egui::DragValue::new(&mut asm.cyl_pair[k]).range(0..=63));
                                }
                                if ui.button("Concentric (listed)").on_hover_text("Align the numbered hole or boss of this part with the numbered one of the parent; doc_inspect lists the numbers").clicked(){align=Some((i,23));}
                            });
                            if ui.button("Angle").clicked(){align=Some((i,9));}
                            if ui.button("Tangent").clicked(){align=Some((i,10));}
                            if ui.button("Gear (ratio = Gap)").clicked(){align=Some((i,20));}
                            if ui.button("Width (midpoint of two parent points)").clicked(){align=Some((i,21));}
                            if ui.button("Path (follow a segment)").clicked(){align=Some((i,22));}
                            ui.weak("Width centers on the midpoint of the two parent points. Path keeps the child point on the segment between them.");
                            for (label, start) in [("Limit", 11), ("Slot", 14), ("Symmetric", 17)] {
                                ui.horizontal(|ui| {
                                    ui.label(label);
                                    for (axis, name) in ["X", "Y", "Z"].iter().enumerate() {
                                        if ui.button(*name).clicked() { align = Some((i, start + axis)); }
                                    }
                                });
                            }
                        });
                        for m in asm.mates.iter().filter(|m|m.child==i){
                            ui.label(format!("{} → {}<{}> · {} mm",m.mode(),names[m.parent],m.parent+1,m.gap));
                        }
                        ui.horizontal(|ui| {
                            ui.label("Explode step");
                            for v in &mut c.blast {
                                if ui.add(mm(v)).changed() {
                                    changed = true;
                                }
                            }
                        });
                        if ui.small_button("Release mates").clicked(){align=Some((i,2));}
                    });
                });
            }
            if names.is_empty() {
                ui.weak("No components yet. Use Insert Components.");
            }
        });
        asm.target = target;
        if let Some(i) = pick {
            asm.selected = Some(i);
        }
        if let Some((i, how)) = align {
            let mode = [
                "seat",
                "center",
                "clear",
                "point",
                "distance_x",
                "distance_y",
                "distance_z",
                "face",
                "concentric",
                "angle",
                "tangent",
                "limit_x",
                "limit_y",
                "limit_z",
                "slot_x",
                "slot_y",
                "slot_z",
                "symmetric_x",
                "symmetric_y",
                "symmetric_z",
                "gear",
                "width",
                "path",
                "concentric",
            ][how];
            let gap = if how == 0 || how >= 4 {
                asm.mate_gap
            } else {
                0.
            };
            let result = if how == 8 {
                asm.concentric_mate(i, target)
            } else if how == 9 {
                asm.angle_mate(i, target, asm.face_pair[0], asm.face_pair[1], asm.mate_gap)
            } else if how == 10 {
                asm.tangent_mate(i, target, asm.face_pair[0], asm.face_pair[1])
            } else if how == 23 {
                asm.concentric_mate_with(i, target, Some(asm.cyl_pair[0]), Some(asm.cyl_pair[1]))
            } else if how == 21 {
                asm.width_mate(i, target, asm.anchors[0], asm.anchors[1], asm.anchors[2])
            } else if how == 22 {
                asm.path_mate(i, target, asm.anchors[0], asm.anchors[1], asm.anchors[2])
            } else if how == 7 {
                asm.face_mate(i, target, asm.face_pair[0], asm.face_pair[1], asm.mate_gap)
            } else if how < 3 || how == 20 {
                asm.set_mate(i, target, mode, gap)
            } else {
                asm.mate_points(i, target, mode, gap, [asm.anchors[0], asm.anchors[1]])
            };
            match result {
                Ok(()) => changed = true,
                Err(e) => self.status = e,
            }
        }
        if let Some(i) = copy {
            let mut c = asm.comps[i].clone();
            c.pos[0] += c.tri.bounds().map_or(10., |(lo, hi)| (hi[0] - lo[0]) * 1.2);
            asm.comps.push(c);
            changed = true;
        }
        if let Some(i) = remove {
            asm.remove_component(i);
            changed = true;
        }
        if changed && let Err(e) = asm.solve_mates() {
            self.status = e;
        }
        self.assembly = Some(asm);
        if changed {
            self.dirty = true;
            self.refresh_assembly();
        }
    }

    // ------------------------------------------------------------------- ui

    fn menu(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        egui::MenuBar::new().ui(ui, |ui| {
            ui.label(egui::RichText::new("RCAD").strong().size(17.).color(BLUE));
            ui.separator();
            ui.menu_button("File", |ui| {
                if ui.button("New    Ctrl+N").clicked() {
                    ui.close();
                    if self.discard_ok() {
                        self.reset(vec![], None);
                    }
                }
                if ui.button("New Assembly").clicked() {
                    ui.close();
                    self.new_assembly();
                }
                if ui.button("Open…    Ctrl+O").clicked() {
                    ui.close();
                    self.open_dialog();
                }
                if ui.button("Save    Ctrl+S").clicked() {
                    ui.close();
                    self.save(false);
                }
                if ui.button("Save As…").clicked() {
                    ui.close();
                    self.save(true);
                }
                ui.separator();
                if self.assembly.is_some()
                    && ui
                        .button("Pack and Go…")
                        .on_hover_text("Copy the assembly and every part it uses into one folder")
                        .clicked()
                {
                    ui.close();
                    self.pack_dialog();
                }
                if ui.button("Export STEP…").clicked() {
                    ui.close();
                    self.export(false);
                }
                if ui.button("Export STL…").clicked() {
                    ui.close();
                    self.export(true);
                }
                if ui.button("Open in RCAD Viewer").clicked() {
                    ui.close();
                    self.open_in_viewer();
                }
                ui.separator();
                if ui.button("Exit").clicked() {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.menu_button("Edit", |ui| {
                if ui
                    .add_enabled(!self.undo.is_empty(), egui::Button::new("Undo    Ctrl+Z"))
                    .clicked()
                {
                    ui.close();
                    self.step_back(false);
                }
                if ui
                    .add_enabled(!self.redo.is_empty(), egui::Button::new("Redo    Ctrl+Y"))
                    .clicked()
                {
                    ui.close();
                    self.step_back(true);
                }
                if ui.button("Rebuild    Ctrl+B").clicked() {
                    ui.close();
                    self.cache.clear();
                    self.rebuild();
                }
            });
            ui.menu_button("View", |ui| {
                for (label, dir) in VIEWS {
                    if ui.button(*label).clicked() {
                        ui.close();
                        self.view.look_along(v(*dir));
                        self.fit_pending = true;
                    }
                }
                ui.separator();
                for style in MeshStyle::ALL {
                    if ui.radio(self.style == style, style.label()).clicked() {
                        ui.close();
                        self.set_style(style);
                    }
                }
            });
            ui.menu_button("Insert", |ui| {
                for (label, kind, cut) in [
                    ("Extruded Boss/Base", Kind::Extrude, false),
                    ("Revolved Boss/Base", Kind::Revolve, false),
                    ("Extruded Cut", Kind::Extrude, true),
                    ("Revolved Cut", Kind::Revolve, true),
                ] {
                    if ui
                        .add_enabled(self.edit.is_none(), egui::Button::new(label))
                        .clicked()
                    {
                        ui.close();
                        self.start(kind, cut);
                    }
                }
            });
            ui.menu_button("Tools", |ui| {
                if ui.button("Mass Properties").clicked() {
                    ui.close();
                    self.mass_open = true;
                }
                ui.horizontal(|ui| {
                    ui.label("Sketch snap grid");
                    ui.add(
                        egui::DragValue::new(&mut self.grid)
                            .speed(0.1)
                            .range(0.0..=100.0)
                            .suffix(" mm"),
                    );
                });
            });
            ui.menu_button("Help", |ui| {
                if ui.button("Quick start").clicked() {
                    ui.close();
                    self.help_open = true;
                }
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button(format!("{I_SAVE}  Save")).clicked() {
                    self.save(false);
                }
                if ui.button(format!("{I_OPEN}  Open…")).clicked() {
                    self.open_dialog();
                }
            });
        });
    }

    fn set_style(&mut self, style: MeshStyle) {
        self.style = style;
        self.refresh_scene();
    }

    fn ribbon(&mut self, ui: &mut egui::Ui) {
        if self.assembly.is_some() {
            return self.assembly_ribbon(ui);
        }
        let editing = self.edit.is_some();
        ui.horizontal_wrapped(|ui| match self.tab {
            Tab::Features => {
                for (icon, label, kind, cut, gap) in [
                    (I_BOX, "Extruded Boss/Base", Kind::Extrude, false, false),
                    (I_REV, "Revolved Boss/Base", Kind::Revolve, false, false),
                    (I_BOX,"Swept Boss/Base",Kind::Sweep,false,false),
                    (I_BOX, "Lofted Boss/Base", Kind::Loft, false, true),
                    (I_CUT, "Extruded Cut", Kind::Extrude, true, false),
                    (I_CUT, "Revolved Cut", Kind::Revolve, true, false),
                    (I_CUT,"Swept Cut",Kind::Sweep,true,false),
                    (I_CUT, "Lofted Cut", Kind::Loft, true, false),
                    (I_CUT, "Hole Wizard", Kind::Hole, true, true),
                    (I_PEN, "Fillet", Kind::Fillet, false, false),
                    (I_PEN, "Chamfer", Kind::Chamfer, false, true),
                    (I_VIEW, "Linear Pattern", Kind::LinearPattern, false, false),
                    (I_VIEW, "Circular Pattern", Kind::CircularPattern, false, false),
                    (I_VIEW, "Mirror", Kind::Mirror, false, true),
                    (I_VIEW,"Table Pattern",Kind::TablePattern,false,false),
                    (I_VIEW,"Curve Pattern",Kind::CurvePattern,false,false),
                    (I_VIEW,"Fill Pattern",Kind::FillPattern,false,true),
                    (I_BOX,"Shell",Kind::Shell,false,false),
                    (I_BOX,"Draft",Kind::Draft,false,true),
                    (I_BOX, "Sheet Metal Base Flange", Kind::SheetMetal, false, true),
                    (I_BOX, "Weldment Cut List", Kind::Weld, false, false),
                    (I_BOX, "Sheet Metal Edge Flange", Kind::EdgeFlange, false, false),
                    (I_BOX, "Rib", Kind::Rib, false, false),
                    (I_BOX, "Dome", Kind::Dome, false, false),
                    (I_VIEW, "Sketch Driven Pattern", Kind::SketchPattern, false, false),
                    (I_VIEW, "Variable Pattern", Kind::VariablePattern, false, false),
                    (I_BOX, "Insert Part", Kind::InsertPart, false, false),
                    (I_BOX, "Move Face", Kind::MoveFace, false, false),
                    (I_BOX, "Thicken", Kind::Thicken, false, false),
                    (I_FIT, "Heal Edges", Kind::Heal, false, false),
                    (I_BOX, "Structural Member", Kind::Member, false, false),
                    (I_FIT, "Scale", Kind::Scale, false, false),
                    (I_FIT, "Move Body", Kind::MoveBody, false, false), (I_BOX,"Bodies",Kind::Body,false,false),
                ] {
                    if big(ui, icon, label, !editing, false) {
                        self.start(kind, cut);
                    }
                    if gap {
                        ui.separator();
                    }
                }
            }
            Tab::Sketch => {
                let sketching = self.edit.as_ref().is_some_and(|e| e.f.kind.sketched());
                let tool = self.edit.as_ref().map(|e| e.tool);
                let mut pick = None;
                for (icon, label, draw) in [
                    (I_SEL, "Select", Draw::Select),
                    (I_PEN, "Line  (L)", Draw::Line),
                    ("(", "Tangent Arc  (A)", Draw::Arc),
                    ("~", "Spline  (S)", Draw::Spline),
                    ("|", "Centre line", Draw::Centerline),
                    ("^", "3-Point Arc", Draw::Arc3),
                    ("@", "Centre-Point Arc", Draw::ArcCenter),
                    ("[ ]", "Corner Rectangle  (R)", Draw::Rect),
                    ("( )", "Circle  (C)", Draw::Circle),
                    ("(=)", "Straight Slot", Draw::Slot),
                    ("<>", "Polygon", Draw::Ngon),
                    ("(_)", "Ellipse", Draw::Ellipse),
                    ("~-", "Open Spline", Draw::OpenSpline),
                    ("U", "Parabola", Draw::Parabola),
                    (")(", "Hyperbola", Draw::Hyperbola),
                    ("><", "Trim  (click a line)", Draw::Trim),
                ] {
                    if big(ui, icon, label, sketching, tool == Some(draw)) {
                        pick = Some(draw);
                    }
                }
                if let (Some(draw), Some(edit)) = (pick, &mut self.edit) {
                    edit.switch(draw);
                }
                ui.separator();
                if big(ui, "OK", "Exit Sketch", sketching, false) {
                    self.finish(true);
                }
                if !sketching {
                    ui.weak("Start a sketched feature on the Features tab, or double-click one in the tree, to open its sketch.");
                }
            }
            Tab::Evaluate => {
                if big(ui, I_INFO, "Mass Properties", true, self.mass_open) {
                    self.mass_open = !self.mass_open;
                }
                if big(ui, I_VIEW, "Open in RCAD Viewer", true, false) {
                    self.open_in_viewer();
                }
                self.drawing_controls(ui);
            if big(ui, I_PEN, "Make Drawing", true, false) {
                    self.make_drawing();
                }
                ui.separator();
                if big(ui, I_SAVE, "Export STEP", true, false) {
                    self.export(false);
                }
                if big(ui, I_SAVE, "Export STL", true, false) {
                    self.export(true);
                }
            }
        });
        ui.horizontal(|ui| {
            for (tab, label) in [
                (Tab::Features, "Features"),
                (Tab::Sketch, "Sketch"),
                (Tab::Evaluate, "Evaluate"),
            ] {
                ui.selectable_value(&mut self.tab, tab, label);
            }
        });
    }

    fn design_panel(&mut self, ui: &mut egui::Ui) {
        let mut next = None;
        if let Some(mut draft) = self.design_draft.take() {
            ui.strong("Equations and configurations");
            ui.weak("One assignment per line. Feature names match the tree. Dimensions use mm and degrees.");
            ui.add(
                egui::TextEdit::multiline(&mut draft.source)
                    .code_editor()
                    .desired_rows(10)
                    .desired_width(f32::INFINITY)
                    .hint_text("t = 8\nBase.amount = t\n[Thick]\nt = 16\n[Thin]\nt = 4"),
            );
            let names = draft.names();
            if !names.contains(&draft.active) {
                draft.active = names.first().cloned().unwrap_or_default();
            }
            egui::ComboBox::from_id_salt("draft_variant")
                .selected_text(&draft.active)
                .show_ui(ui, |ui| {
                    for n in names {
                        ui.selectable_value(&mut draft.active, n.clone(), n);
                    }
                });
            let mut cancel = false;
            ui.horizontal(|ui| {
                if ui.button("Apply").clicked() {
                    next = Some(draft.clone())
                }
                cancel = ui.button("Cancel").clicked();
            });
            if !cancel {
                self.design_draft = Some(draft);
            }
        } else {
            if !self.design.source.is_empty() {
                let mut chosen = self.design.clone();
                egui::ComboBox::from_id_salt("current_variant")
                    .selected_text(&chosen.active)
                    .show_ui(ui, |ui| {
                        for n in self.design.names() {
                            ui.selectable_value(&mut chosen.active, n.clone(), n);
                        }
                    });
                if chosen != self.design {
                    next = Some(chosen);
                }
            }
            if ui.button("Equations & configurations…").clicked() {
                self.design_draft = Some(self.design.clone());
            }
        }
        if let Some(d) = next {
            let mut model = self.take_model();
            match model.configure(d) {
                Ok(()) => {
                    self.put_model(model);
                    self.design_draft = None;
                    self.status = "Design rebuilt.".into();
                }
                Err(e) => {
                    self.cache = model.cache;
                    self.status = e.to_string();
                    ui.colored_label(Color32::RED, &self.status);
                }
            }
        }
    }
    fn tree(&mut self, ui: &mut egui::Ui) {
        self.design_panel(ui);
        ui.label(egui::RichText::new(format!("{I_BOX}  {}", self.part_name())).strong());
        if let Some(part) = &self.body {
            ui.collapsing(format!("Solid bodies ({})", part.len()), |ui| {
                for name in part.keys() {
                    ui.label(name);
                }
            });
        }
        ui.indent("origin", |ui| {
            for plane in Plane::ALL {
                if ui
                    .selectable_label(false, plane.label())
                    .on_hover_text("Look normal to this plane")
                    .clicked()
                {
                    self.normal_to(plane);
                }
            }
            ui.weak("Origin");
        });
        ui.separator();
        enum Act {
            Edit(usize),
            Suppress(usize),
            Restore(usize),
            Delete(usize),
            Swap(usize, usize),
            Roll(Option<usize>),
        }
        let mut act = None;
        let built = self.rollback.unwrap_or(usize::MAX);
        let count = self.features.len();
        for (i, f) in self.features.iter().enumerate() {
            if i == built {
                ui.colored_label(BLUE, "──── rollback bar ────");
            }
            let error = self.errors.get(i).cloned().flatten();
            let icon = match f.kind {
                Kind::Chamfer | Kind::Fillet => I_PEN,
                k if k.repeats() => I_VIEW,
                Kind::Scale | Kind::MoveBody => I_FIT,
                _ if f.cut => I_CUT,
                Kind::Revolve => I_REV,
                _ => I_BOX,
            };
            let mut text = egui::RichText::new(format!(
                "{icon}  {}{}",
                f.name,
                if error.is_some() { "  (error)" } else { "" }
            ));
            if f.suppressed || i >= built {
                text = text.weak().italics();
            }
            if error.is_some() {
                text = text.color(Color32::from_rgb(200, 40, 40));
            }
            let mut response = ui.selectable_label(self.selected == Some(i), text);
            if let Some(error) = &error {
                response = response.on_hover_text(error);
            }
            if response.clicked() {
                self.selected = Some(i);
            }
            if response.double_clicked() {
                act = Some(Act::Edit(i));
            }
            response.context_menu(|ui| {
                let mut item = |ui: &mut egui::Ui, label: &str, on: bool, what: Act| {
                    if ui.add_enabled(on, egui::Button::new(label)).clicked() {
                        act = Some(what);
                        ui.close();
                    }
                };
                item(ui, "Edit Feature", true, Act::Edit(i));
                item(
                    ui,
                    if f.suppressed {
                        "Unsuppress"
                    } else {
                        "Suppress"
                    },
                    true,
                    Act::Suppress(i),
                );
                item(
                    ui,
                    "Unsuppress with Dependents",
                    self.features[i + 1..]
                        .iter()
                        .any(|child| child.kind.repeats() && child.source == f.name),
                    Act::Restore(i),
                );
                item(ui, "Move Up", i > 0, Act::Swap(i, i.saturating_sub(1)));
                item(ui, "Move Down", i + 1 < count, Act::Swap(i, i + 1));
                item(ui, "Roll Back to Here", true, Act::Roll(Some(i + 1)));
                item(ui, "Roll to End", built < count, Act::Roll(None));
                item(ui, "Delete", true, Act::Delete(i));
            });
        }
        if self.features.is_empty() {
            ui.weak("No features yet.");
        }
        match act {
            Some(Act::Edit(i)) => {
                let f = self.features[i].clone();
                self.begin(Edit {
                    index: Some(i),
                    f,
                    tool: Draw::Select,
                    pending: vec![],
                    bulges: vec![],
                    picked: None,
                    candidates: vec![],
                });
            }
            Some(Act::Restore(i)) => {
                let mut features = self.features.clone();
                model::restore_dependents(&mut features, i);
                self.commit(features);
            }
            Some(Act::Suppress(i)) => {
                let mut features = self.features.clone();
                features[i].suppressed = !features[i].suppressed;
                self.commit(features);
            }
            Some(Act::Swap(i, j)) => {
                let mut features = self.features.clone();
                features.swap(i, j);
                self.selected = Some(j);
                self.commit(features);
            }
            Some(Act::Roll(to)) => {
                self.rollback = to.filter(|n| *n < count);
                self.rebuild();
            }
            Some(Act::Delete(i)) => self.delete(i),
            None => {}
        }
    }
    fn delete(&mut self, i: usize) {
        let mut features = self.features.clone();
        features.remove(i);
        self.selected = None;
        self.commit(features);
    }

    /// Replaces the tree while a feature is open, like a property page.
    fn properties(&mut self, ui: &mut egui::Ui) {
        let Some(mut edit) = self.edit.take() else {
            return;
        };
        let mut done = None;
        let mut plane = edit.f.plane;
        let kind = edit.f.kind;
        let earlier = edit.index.unwrap_or(self.features.len());
        let sources: Vec<String> = self.features[..earlier]
            .iter()
            .filter(|g| g.kind.sketched() || g.kind == Kind::Hole)
            .map(|g| g.name.clone())
            .collect();
        let sketches: Vec<String> = self.features[..earlier]
            .iter()
            .filter(|g| g.kind.sketched())
            .map(|g| g.name.clone())
            .collect();
        if matches!(
            edit.f.kind,
            Kind::Shell | Kind::Draft | Kind::MoveFace | Kind::Thicken
        ) && self
            .face_cache
            .as_ref()
            .is_none_or(|c| c.0 != earlier || c.1 != edit.f.target)
        {
            let (part, _) = model::rebuild(&self.features[..earlier], &mut vec![]);
            let faces = part
                .map(|p| model::face_list(&p, Some(&edit.f.target)))
                .unwrap_or_default();
            self.face_cache = Some((earlier, edit.f.target.clone(), faces));
        }
        let face_rows: Vec<model::FlatFace> = self
            .face_cache
            .as_ref()
            .map(|c| c.2.clone())
            .unwrap_or_default();
        ui.horizontal(|ui| {
            ui.heading(edit.f.label());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button(egui::RichText::new("Cancel").color(Color32::from_rgb(200, 40, 40)))
                    .clicked()
                {
                    done = Some(false);
                }
                if ui
                    .button(egui::RichText::new("OK").color(GREEN).strong())
                    .clicked()
                {
                    done = Some(true);
                }
            });
        });
        ui.separator();
        let field = |ui: &mut egui::Ui, label: &str, value: &mut f64| {
            ui.horizontal(|ui| {
                ui.label(label);
                ui.add(mm(value));
            });
        };
        let xyz = |ui: &mut egui::Ui, label: &str, values: &mut [f64]| {
            ui.horizontal(|ui| {
                ui.label(label);
                for (axis, value) in ["X", "Y", "Z"].iter().zip(values.iter_mut()) {
                    ui.label(*axis);
                    ui.add(mm(value));
                }
            });
        };
        let axis_pick = |ui: &mut egui::Ui, value: &mut f64| {
            ui.horizontal(|ui| {
                ui.label("Axis");
                for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                    if ui.radio(value.round() as usize == i, *name).clicked() {
                        *value = i as f64;
                    }
                }
            });
        };
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut edit.f.name);
            });
            if kind.base() && !edit.f.cut {ui.checkbox(&mut edit.f.new_body,"Start a separate body");}
            ui.horizontal(|ui|{ui.label("Body");ui.text_edit_singleline(&mut edit.f.target);});
            if let Some(part)=&self.body {ui.weak(format!("Available: {}",part.keys().cloned().collect::<Vec<_>>().join(", ")));}
            ui.add_space(6.);
            if kind.sketched() || matches!(kind, Kind::Hole | Kind::Mirror | Kind::SheetMetal) {
                ui.strong(if kind == Kind::Mirror { "Mirror Plane" } else { "Sketch Plane" });
                for p in Plane::ALL {
                    ui.radio_value(&mut plane, p, p.label());
                }
                ui.horizontal(|ui| {
                    ui.label("Offset");
                    ui.add(mm(&mut edit.f.offset)).on_hover_text("Distance of the plane from the origin. Use it to work on a face.");
                });
                ui.add_space(6.);
            }
            match kind {
                Kind::Body=>{
                    ui.strong("Body operation");
                    egui::ComboBox::from_id_salt("body_operation").selected_text(&edit.f.operation).show_ui(ui,|ui|{
                        for op in model::OPS {ui.selectable_value(&mut edit.f.operation,op.into(),op);}
                    });
                    let op=edit.f.operation.as_str();
                    if !matches!(op,"delete"|"keep"){
                        ui.label(if matches!(op,"split"|"copy"){"New body name"}else{"Tool body (consumed)"});
                        ui.text_edit_singleline(&mut edit.f.other);
                    }
                    if matches!(op,"union"|"subtract"|"intersect"){
                        let mut facets=edit.f.p[5]!=0.;
                        if ui.checkbox(&mut facets,"Use faceted Boolean").changed(){
                            edit.f.p[5]=if facets{0.05}else{0.};
                        }
                        if facets{
                            ui.weak("Curved faces become planar facets, including in STEP.");
                            ui.horizontal(|ui|{
                                ui.label("Chord tolerance");
                                ui.add(egui::DragValue::new(&mut edit.f.p[5]).speed(0.001).range(0.001..=1.).suffix(" mm"));
                            });
                        }
                    }
                    if op=="split" {
                        for p in Plane::ALL{ui.radio_value(&mut plane,p,p.label());}
                        field(ui,"Plane offset",&mut edit.f.offset);
                    }
                    if op=="copy"{
                        xyz(ui,"Translate",&mut edit.f.p[..3]);
                        axis_pick(ui,&mut edit.f.p[3]);
                        field(ui,"Angle (degrees)",&mut edit.f.p[4]);
                    }
                }
                Kind::Member => {
                    ui.strong("Structural member");
                    ui.weak("One mitred body per path segment, named after the body field. Nodes are XYZ in mm.");
                    egui::ComboBox::from_id_salt("member_profile")
                        .selected_text(model::PROFILES[(edit.f.p[0] as usize).min(3)])
                        .show_ui(ui, |ui| {
                            for (i, name) in model::PROFILES.iter().enumerate() {
                                ui.selectable_value(&mut edit.f.p[0], i as f64, *name);
                            }
                        });
                    let round = edit.f.p[0] == 1. || edit.f.p[0] == 3.;
                    field(ui, if round { "Diameter" } else { "Width" }, &mut edit.f.p[1]);
                    if !round {
                        field(ui, "Height", &mut edit.f.p[2]);
                    }
                    if edit.f.p[0] < 2. {
                        field(ui, "Wall", &mut edit.f.p[3]);
                    }
                    field(ui, "Roll (degrees)", &mut edit.f.p[5]);
                    let mut closed = edit.f.p[4] != 0.;
                    ui.checkbox(&mut closed, "Closed loop");
                    edit.f.p[4] = f64::from(u8::from(closed));
                    let mut remove = None;
                    let many = edit.f.locations.len() > 2;
                    for (i, row) in edit.f.locations.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(format!("{}", i + 1));
                            for x in row {
                                ui.add(mm(x));
                            }
                            if many && ui.small_button("×").clicked() {
                                remove = Some(i);
                            }
                        });
                    }
                    if let Some(i) = remove {
                        edit.f.locations.remove(i);
                    }
                    if edit.f.locations.len() < 64 && ui.button("Add node").clicked() {
                        let mut next = edit.f.locations.last().copied().unwrap_or_default();
                        next[2] += 50.;
                        edit.f.locations.push(next);
                    }
                    match edit.f.member_plan() {
                        Ok(plan) => {
                            ui.label(edit.f.member_label());
                            for row in model::member_cut_list(std::slice::from_ref(&edit.f)) {
                                ui.weak(format!("{} × {:.1} mm", row.qty, row.length));
                            }
                            ui.weak(format!("{} bodies", plan.len()));
                        }
                        Err(e) => {
                            ui.colored_label(Color32::RED, e);
                        }
                    }
                }
                Kind::VariablePattern => {
                    ui.strong("Variable pattern");
                    ui.weak("Scaled copies of the source at typed offsets.");
                    egui::ComboBox::from_id_salt("var_src").selected_text(edit.f.source.clone()).show_ui(ui, |ui| {
                        for name in &sources {
                            ui.selectable_value(&mut edit.f.source, name.clone(), name.clone());
                        }
                    });
                    field(ui, "Scale", &mut edit.f.p[0]);
                    if let Some(l) = edit.f.locations.first_mut() {
                        xyz(ui, "First offset", l);
                    }
                    ui.weak("More offsets are editable over MCP (locations).");
                }
                Kind::SketchPattern => {
                    ui.strong("Sketch-driven pattern");
                    ui.weak("Repeat a feature at the vertices of another sketch.");
                    egui::ComboBox::from_id_salt("skp_src").selected_text(edit.f.source.clone()).show_ui(ui, |ui| {
                        for name in &sources {
                            ui.selectable_value(&mut edit.f.source, name.clone(), name.clone());
                        }
                    });
                    egui::ComboBox::from_id_salt("skp_sk").selected_text(edit.f.other.clone()).show_ui(ui, |ui| {
                        for name in &sketches {
                            ui.selectable_value(&mut edit.f.other, name.clone(), name.clone());
                        }
                    });
                }
                Kind::Dome => {
                    ui.strong("Dome");
                    ui.weak("A spherical cap revolved onto the top face of the body.");
                    field(ui, "Height", &mut edit.f.p[0]);
                }
                Kind::Rib => {
                    ui.strong("Rib (thin wall)");
                    ui.weak("Draw a two-point line, then set the depth and wall thickness. Put the sketch plane inside the part: a wall that starts flush on a face cannot be merged.");
                    ui.checkbox(&mut edit.f.mid, "Centre the wall on the sketch plane");
                    ui.checkbox(&mut edit.f.reverse, "Reverse");
                    let mut remove = None;
                    let n = edit.f.locations.len();
                    for (i, row) in edit.f.locations.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(if i == 0 { "Start" } else { "End" });
                            for x in &mut row[..2] {
                                ui.add(mm(x));
                            }
                            if n > 2 && ui.small_button("×").clicked() {
                                remove = Some(i);
                            }
                        });
                    }
                    if let Some(i) = remove {
                        edit.f.locations.remove(i);
                    }
                    if edit.f.locations.len() < 2 && ui.button("Add point").clicked() {
                        edit.f.locations.push([0., 0., 0.]);
                    }
                    field(ui, "Depth (in sketch plane)", &mut edit.f.p[0]);
                    field(ui, "Wall thickness (normal)", &mut edit.f.amount);
                    let mut side = edit.f.p[4] != 0.;
                    ui.checkbox(&mut side, "Extend the other side");
                    edit.f.p[4] = f64::from(u8::from(side));
                }
                Kind::EdgeFlange => {
                    ui.strong("Sheet-metal edge flange");
                    ui.weak("Adds a bent leg to one end of a base flange profile, across its full width. Uses the base thickness, radius and K-factor.");
                    egui::ComboBox::from_id_salt("edge_base").selected_text(edit.f.source.clone()).show_ui(ui, |ui| {
                        for g in self.features.iter().filter(|g| g.kind == Kind::SheetMetal) {
                            ui.selectable_value(&mut edit.f.source, g.name.clone(), g.name.clone());
                        }
                    });
                    if edit.f.source.is_empty() {
                        ui.weak("Choose the base flange first.");
                    }
                    field(ui, "Height (to the sharp corner)", &mut edit.f.amount);
                    field(ui, "Bend angle (degrees, + is left)", &mut edit.f.p[1]);
                    ui.horizontal(|ui| {
                        ui.label("At profile");
                        ui.radio_value(&mut edit.f.p[2], 0., "End");
                        ui.radio_value(&mut edit.f.p[2], 1., "Start");
                    });
                    let mut all = self.features.clone();
                    let at = match edit.index {
                        Some(i) => {
                            all[i] = edit.f.clone();
                            i
                        }
                        None => {
                            all.push(edit.f.clone());
                            all.len() - 1
                        }
                    };
                    match model::developed(&all, at) {
                        Ok(blank) => {
                            ui.label(format!("Developed length {:.3} mm · {} bends", blank.length, blank.bends.len()));
                        }
                        Err(e) => {
                            ui.colored_label(Color32::RED, e);
                        }
                    }
                }
                Kind::Weld => {
                    ui.strong("Weldment cut list");
                    ui.weak("Groups the straight structural edges of the body by length and direction. Does not change geometry.");
                    ui.horizontal(|ui| {
                        ui.label("Profile");
                        ui.text_edit_singleline(&mut edit.f.other).on_hover_text("Section label, e.g. 40 x 40 x 3 SHS");
                    });
                    let members = model::cut_list(&self.tri);
                    if members.is_empty() {
                        ui.weak("No straight structural edges found.");
                    } else {
                        for m in &members {
                            ui.label(format!("{} × {:.1} mm  ({:.1} mm total)", m.count, m.length, m.total));
                        }
                    }
                }
                Kind::SheetMetal => {
                    ui.strong("Base flange profile (U, V in mm)");
                    ui.weak("Open path seen along the sketch normal. Each interior point becomes a bend.");
                    let mut remove = None;
                    let many = edit.f.locations.len() > 2;
                    for (i, row) in edit.f.locations.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(format!("{}", i + 1));
                            for x in &mut row[..2] {
                                ui.add(mm(x));
                            }
                            if many && ui.small_button("×").clicked() {
                                remove = Some(i);
                            }
                        });
                    }
                    if let Some(i) = remove {
                        edit.f.locations.remove(i);
                    }
                    if edit.f.locations.len() < 64 && ui.button("Add leg").clicked() {
                        let n = edit.f.locations.len();
                        let (a, b) = (edit.f.locations[n - 2], edit.f.locations[n - 1]);
                        // Turn left by 90 degrees, same length as the last leg.
                        edit.f.locations.push([b[0] - (b[1] - a[1]), b[1] + (b[0] - a[0]), 0.]);
                    }
                    field(ui, "Width", &mut edit.f.amount);
                    ui.checkbox(&mut edit.f.mid, "Mid plane");
                    ui.checkbox(&mut edit.f.reverse, "Reverse width direction");
                    field(ui, "Thickness", &mut edit.f.p[0]);
                    field(ui, "Inside bend radius", &mut edit.f.p[1]);
                    ui.horizontal(|ui| {
                        ui.label("K-factor");
                        ui.add(egui::DragValue::new(&mut edit.f.p[2]).speed(0.01).range(0.01..=1.));
                    });
                    let mut flip = edit.f.p[4] != 0.;
                    ui.checkbox(&mut flip, "Thickness on the other side");
                    edit.f.p[4] = f64::from(u8::from(flip));
                    let mut flat = edit.f.p[3] != 0.;
                    ui.checkbox(&mut flat, "Flatten (show the blank)");
                    edit.f.p[3] = f64::from(u8::from(flat));
                    match edit.f.flat() {
                        Ok(blank) => {
                            ui.label(format!("Developed length {:.3} mm · {} bends", blank.length, blank.bends.len()));
                            for b in &blank.bends {
                                ui.weak(format!("{} {:.1}° at {:.3} mm · allowance {:.3}", if b.angle > 0. { "Up" } else { "Down" }, b.angle.abs(), b.position, b.allowance));
                            }
                        }
                        Err(e) => {
                            ui.colored_label(Color32::RED, e);
                        }
                    }
                }                Kind::Extrude => {
                    ui.strong("Direction 1");
                    ui.horizontal(|ui| {
                        ui.label("Depth");
                        ui.add(mm(&mut edit.f.amount).range(0.01..=1e6));
                    });
                    ui.radio_value(&mut edit.f.mid, false, "Blind");
                    ui.radio_value(&mut edit.f.mid, true, "Mid Plane");
                    ui.add_enabled(!edit.f.mid, egui::Checkbox::new(&mut edit.f.reverse, "Reverse direction"));
                }
                Kind::Revolve => {
                    ui.strong("Revolve Parameters");
                    ui.horizontal(|ui| {
                        ui.label("Angle");
                        ui.add(egui::DragValue::new(&mut edit.f.amount).speed(1.).range(1.0..=360.0).suffix("°"));
                    });
                    ui.radio_value(&mut edit.f.axis_v, true, "About the vertical sketch axis");
                    ui.radio_value(&mut edit.f.axis_v, false, "About the horizontal sketch axis");
                    ui.weak("Keep the profile on one side of the axis.");
                }
                Kind::InsertPart => {
                    ui.strong("Insert Part");
                    ui.weak("Adds the bodies of a saved .rcadm part, or an .stl mesh rebuilt as flat faces, as a derived body you can keep modelling on. It follows the file when this part is reopened.");
                    ui.horizontal(|ui| {
                        ui.text_edit_singleline(&mut edit.f.source);
                        if ui.button("Browse…").clicked()
                            && let Some(p) = rfd::FileDialog::new().add_filter("Part or mesh", &["rcadm", "stl"]).pick_file()
                        {
                            edit.f.source = p.to_string_lossy().into_owned();
                        }
                    });
                    ui.label("Body name");
                    ui.text_edit_singleline(&mut edit.f.target);
                    xyz(ui, "Translate", &mut edit.f.p[..3]);
                }
                Kind::MoveFace => {
                    ui.strong("Move Face");
                    ui.weak("Push one flat face out (+) or in (-) along its normal.");
                    field(ui, "Distance", &mut edit.f.amount);
                    face_picker(ui, &face_rows, &mut edit.f.locations, false);
                }
                Kind::Thicken => {
                    ui.strong("Thicken");
                    ui.weak("Make a new body from one flat face.");
                    field(ui, "Thickness", &mut edit.f.amount);
                    ui.checkbox(&mut edit.f.reverse, "Into the body");
                    ui.checkbox(&mut edit.f.mid, "Both sides");
                    ui.label("New body name");
                    ui.text_edit_singleline(&mut edit.f.other);
                    face_picker(ui, &face_rows, &mut edit.f.locations, false);
                }
                Kind::Heal => {
                    ui.strong("Heal Edges");
                    ui.weak("Merges coplanar faces and collinear edges of a flat-faced body.");
                }
                Kind::Shell|Kind::Draft=>{
                    ui.strong(if kind==Kind::Shell{"Faces to leave open"}else{"Faces to draft"});
                    face_picker(ui, &face_rows, &mut edit.f.locations, true);
                    if !edit.f.locations.is_empty() {
                        if kind==Kind::Shell{field(ui,"Wall thickness",&mut edit.f.amount);}else{
                            ui.label("Neutral plane");
                            for p in Plane::ALL{ui.radio_value(&mut plane,p,p.label());}
                            field(ui,"Neutral plane offset",&mut edit.f.offset);
                            ui.label("Draft angle (+ leans inward along the plane normal)");
                            ui.add(egui::DragValue::new(&mut edit.f.amount).speed(0.1).range(-80.0..=80.).suffix("°"));
                        }
                        } else {
                    ui.weak("With no face picked, the whole base extrusion is used:");
                    ui.strong("Single-profile base extrusion");
                    if kind==Kind::Shell{field(ui,"Wall thickness",&mut edit.f.amount);}else{
                        ui.label("Draft per side (+ narrows)");
                        ui.add(egui::DragValue::new(&mut edit.f.amount).speed(0.1).range(-88.0..=88.).suffix("°"));
                    }
                    ui.checkbox(&mut edit.f.reverse,"Use lower end instead of upper");
}
                }
                Kind::Sweep=>{
                    if edit.f.locations.is_empty(){
                    ui.strong("Straight path · fixed profile");
                    field(ui,"Normal height",&mut edit.f.amount);
                    field(ui,"Horizontal travel",&mut edit.f.p[1]);
                    field(ui,"Vertical travel",&mut edit.f.p[2]);
                    ui.checkbox(&mut edit.f.reverse,"Reverse normal");
                    if ui.button("Use 3D path").clicked(){
                        let n=edit.f.plane.axes().2;
                        let h=if edit.f.reverse{-edit.f.amount}else{edit.f.amount};
                        edit.f.locations.push(n.map(|v|v*h));
                    }
                    }else{
                        ui.strong("Sweep path · XYZ offsets");
                        ui.weak("Start normal to the sketch. Points are relative to the profile center.");
                        let mut remove=None;
                        for (i,row) in edit.f.locations.iter_mut().enumerate(){
                            ui.horizontal(|ui|{
                                ui.label(format!("{}",i+1));
                                for x in row{ui.add(mm(x));}
                                if ui.small_button("×").clicked(){remove=Some(i);}
                            });
                        }
                        if let Some(i)=remove{edit.f.locations.remove(i);}
                        if edit.f.locations.len()<64 && ui.button("Extend path").clicked(){
                            let end=edit.f.locations.last().copied().unwrap_or_default();
                            let prev=edit.f.locations.iter().rev().nth(1).copied().unwrap_or_default();
                            edit.f.locations.push(std::array::from_fn(|k|2.*end[k]-prev[k]));
                        }
                        ui.horizontal(|ui|{ui.label("Subdivisions");ui.add(egui::DragValue::new(&mut edit.f.p[3]).range(0.0..=16.).fixed_decimals(0).speed(1.));});
                        edit.f.p[3]=edit.f.p[3].round();
                        ui.weak("0–1: straight segments. 2–16: cubic path.");
                        field(ui,"Twist (degrees)",&mut edit.f.p[4]);
                        if ui.button("Use straight travel").clicked(){edit.f.locations.clear();}
                        if edit.f.locations.is_empty(){edit.f.p[3]=0.;edit.f.p[4]=0.;}
                    }
                }
                Kind::Loft => {
                    ui.strong("Loft sections");
                    ui.horizontal(|ui| {
                        ui.label("Height");
                        ui.add(mm(&mut edit.f.amount).range(0.01..=1e6));
                    });
                    if edit.f.shapes.len()<2{
                    ui.horizontal(|ui| {
                        ui.label("End scale");
                        ui.add(egui::DragValue::new(&mut edit.f.p[0]).speed(0.01).range(0.02..=20.0));
                    });
                    field(ui, "End shift, horizontal", &mut edit.f.p[1]);
                    field(ui, "End shift, vertical", &mut edit.f.p[2]);
                    ui.weak("Add a second shape to loft between independent profiles.");
                    }else{ui.weak(format!("{} profiles, equally spaced in drawing order. Each shape is a section.",edit.f.shapes.len()));}
                    ui.checkbox(&mut edit.f.reverse, "Reverse direction");
                }
                Kind::Hole => {
                    ui.strong("Hole Type");
                    for (i, name) in ["Simple", "Counterbore", "Countersink (90°)", "Tapped", "Far-side counterbore"].iter().enumerate() {
                        if ui.radio(edit.f.p[3].round() as usize == i, *name).clicked() {
                            edit.f.p[3] = i as f64;
                        }
                    }
                    ui.strong("Position (click in the view)");
                    field(ui, "Horizontal", &mut edit.f.p[0]);
                    field(ui, "Vertical", &mut edit.f.p[1]);
                    ui.strong("Size");
                    ui.horizontal(|ui| {
                        ui.label("Screw size");
                        egui::ComboBox::from_id_salt("iso_size").selected_text("Pick a size").show_ui(ui, |ui| {
                            for size in model::screw_sizes() {
                                if ui.selectable_label(false, size).clicked() {
                                    let _ = model::hole_standard(&mut edit.f.p, size, 1);
                                }
                            }
                        });
                    });
                    if let Some(note) = model::thread_note(&edit.f.p) {
                        ui.weak(format!("Thread {note}; the diameter is the tap drill."));
                    }
                    field(ui, "Diameter", &mut edit.f.p[2]);
                    field(ui, "Depth", &mut edit.f.amount);
                    if matches!(edit.f.p[3].round() as usize, 1 | 2 | 4) {
                        field(ui, "Head diameter", &mut edit.f.p[4]);
                    }
                    if matches!(edit.f.p[3].round() as usize, 1 | 4) {
                        field(ui, "Counterbore depth", &mut edit.f.p[5]);
                    }
                    ui.checkbox(&mut edit.f.reverse, "Drill along the plane normal instead of against it");
                }
                Kind::Chamfer | Kind::Fillet => {
                    field(ui, if kind == Kind::Chamfer { "Distance" } else { "Radius" }, &mut edit.f.amount);
                    ui.label(format!("{} edge(s) picked", edit.f.edges.len()));
                    if ui.button("Clear picked edges").clicked() {
                        edit.f.edges.clear();
                    }
                    ui.weak("Works on straight edges between flat faces. A fillet whose ends meet square faces becomes one true cylindrical face, on outside and inside edges; other outside edges are rounded with 32 strips. Pick edges that do not meet at a corner in one feature.");
                }
                Kind::LinearPattern | Kind::CircularPattern | Kind::Mirror | Kind::TablePattern | Kind::CurvePattern | Kind::FillPattern => {
                    ui.strong("Feature to repeat");
                    egui::ComboBox::from_id_salt("source").selected_text(edit.f.source.clone()).show_ui(ui, |ui| {
                        for name in &sources {
                            ui.selectable_value(&mut edit.f.source, name.clone(), name);
                        }
                    });
                    if sources.is_empty() {
                        ui.weak("There is no earlier extrude, revolve, loft or hole to repeat.");
                    }
                    if matches!(kind,Kind::TablePattern|Kind::CurvePattern){
                        ui.weak(if kind==Kind::TablePattern{"XYZ offsets from seed (mm)"}else{"Path vertices from seed (mm). Fixed orientation, equal spacing."});
                        let mut remove=None;
                        for (i,row) in edit.f.locations.iter_mut().enumerate(){
                            ui.horizontal(|ui|{
                                ui.label(format!("{}",i+1));
                                for x in row {ui.add(mm(x));}
                                if ui.small_button("×").clicked(){remove=Some(i);}
                            });
                        }
                        if let Some(i)=remove {edit.f.locations.remove(i);}
                        if edit.f.locations.len()<199 && ui.button("Add point").clicked(){
                            let mut next=edit.f.locations.last().copied().unwrap_or_default();
                            next[0]+=20.; edit.f.locations.push(next);
                        }
                    }
                    if kind==Kind::FillPattern{
                        ui.weak("Rectangular grid from seed (mm)");
                        for plane in Plane::ALL {ui.selectable_value(&mut edit.f.plane,plane,plane.label());}
                        for (i,label) in ["Width","Height","U pitch","V pitch"].iter().enumerate(){field(ui,label,&mut edit.f.p[i]);}
                    }
                    if matches!(kind,Kind::LinearPattern|Kind::CircularPattern|Kind::CurvePattern) {
                        let mut count = edit.f.count as u32;
                        ui.horizontal(|ui| {
                            ui.label("Instances");
                            ui.add(egui::DragValue::new(&mut count).range(2..=200));
                        });
                        edit.f.count = count as usize;
                    }
                    if kind == Kind::LinearPattern {
                        xyz(ui, "Spacing", &mut edit.f.p[..3]);
                    }
                    if kind == Kind::CircularPattern {
                        xyz(ui, "Axis point", &mut edit.f.p[..3]);
                        axis_pick(ui, &mut edit.f.p[3]);
                        ui.horizontal(|ui| {
                            ui.label("Total angle");
                            ui.add(egui::DragValue::new(&mut edit.f.p[4]).speed(1.).range(-360.0..=360.0).suffix("°"));
                        });
                    }
                }
                Kind::Scale => {
                    ui.horizontal(|ui| {
                        ui.label("Scale factor (about the origin)");
                        ui.add(egui::DragValue::new(&mut edit.f.p[0]).speed(0.01).range(0.001..=1000.0));
                    });
                }
                Kind::MoveBody => {
                    xyz(ui, "Translate", &mut edit.f.p[..3]);
                    axis_pick(ui, &mut edit.f.p[3]);
                    ui.horizontal(|ui| {
                        ui.label("Rotate (about the origin)");
                        ui.add(egui::DragValue::new(&mut edit.f.p[4]).speed(1.).suffix("°"));
                    });
                }
            }
            if !kind.sketched() {
                return;
            }
            ui.add_space(6.);
            ui.strong("Sketch Entities");
            enum Op {
                Remove,
                Round,
                Arcs,
                Offset,
                Trim(bool),
                Extend(bool),
                MirrorH,
                MirrorV,
                Copy,
            }
            let mut op = None;
            for (i, shape) in edit.f.shapes.iter_mut().enumerate() {
                ui.push_id(i, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        if ui.selectable_label(edit.picked == Some(i), format!("{i} · {}",shape.name())).clicked() {
                            edit.picked = Some(i);
                        }
                        for (label, what, tip) in [
                            ("×", Op::Remove, "Delete"),
                            ("Round", Op::Round, "Sketch fillet: round every corner with a true arc of the radius below"),
                            ("Arcs", Op::Arcs, "Turn straight lines into an arc profile, then type a bulge on any segment"),
                            ("Offset", Op::Offset, "Add a parallel copy at the distance below (negative shrinks)"),
                            ("Mirror ↔", Op::MirrorH, "Add a copy mirrored about the vertical sketch axis"),
                            ("Mirror ↕", Op::MirrorV, "Add a copy mirrored about the horizontal sketch axis"),
                            ("Copy", Op::Copy, "Add a copy moved by the step below"),
                        ] {
                            if ui.small_button(label).on_hover_text(tip).clicked() {
                                op = Some((i, what));
                            }
                        }
                        if matches!(shape, Shape::Construction(..)) {
                            for (label, what, tip) in [
                                ("Trim A", Op::Trim(false), "Cut the start back to the nearest sketch edge that crosses this line"),
                                ("Trim B", Op::Trim(true), "Cut the end back to the nearest sketch edge that crosses this line"),
                                ("Extend A", Op::Extend(false), "Grow the start along the line to the first sketch edge"),
                                ("Extend B", Op::Extend(true), "Grow the end along the line to the first sketch edge"),
                            ] {
                                if ui.small_button(label).on_hover_text(tip).clicked() {
                                    op = Some((i, what));
                                }
                            }
                        }
                        ui.end_row();
                        if let Shape::Ngon { n, .. } = shape {
                            let mut sides = *n as u32;
                            ui.label("Sides");
                            ui.add(egui::DragValue::new(&mut sides).range(3..=64));
                            *n = sides as usize;
                        }
                        let fields: Vec<(&str, &mut f64)> = match shape {
                            Shape::Rect { x, y, w, h } => vec![("X", x), ("Y", y), ("W", w), ("H", h)],
                            Shape::Circle { x, y, r } => vec![("X", x), ("Y", y), ("R", r)],
                            Shape::Slot { x1, y1, x2, y2, r } => vec![("X1", x1), ("Y1", y1), ("X2", x2), ("Y2", y2), ("R", r)],
                            Shape::Ngon { x, y, r, rot, .. } => vec![("X", x), ("Y", y), ("R", r), ("Turn", rot)],
                            Shape::Ellipse { x, y, rx, ry } => vec![("X", x), ("Y", y), ("RX", rx), ("RY", ry)],
                            Shape::Conic { x, y, a, b, rot, span, .. } => vec![("X", x), ("Y", y), ("A", a), ("B", b), ("Turn", rot), ("Span", span)],
                            Shape::Poly(points) | Shape::Spline(points) | Shape::Open(points) | Shape::OpenSpline(points) => points
                                .iter_mut()
                                .flat_map(|p| {
                                    let [a, b] = p;
                                    [("X", a), ("Y", b)]
                                })
                                .collect(),
                            Shape::Construction(a, b) => {
                                let (ax, ay) = a.split_at_mut(1);
                                let (bx, by) = b.split_at_mut(1);
                                vec![("X1", &mut ax[0]), ("Y1", &mut ay[0]), ("X2", &mut bx[0]), ("Y2", &mut by[0])]
                            }
                            Shape::Arcs(points) => points
                                .iter_mut()
                                .flat_map(|p| {
                                    let [a, b, c] = p;
                                    [("X", a), ("Y", b), ("Bulge", c)]
                                })
                                .collect(),
                        };
                        for (label, value) in fields {
                            ui.label(label);
                            if label == "Bulge" {
                                ui.add(egui::DragValue::new(value).speed(0.01).range(-20.0..=20.0))
                                    .on_hover_text("Arc to the next point: tan(angle / 4). 0 is straight, 1 a semicircle, negative turns clockwise.");
                            } else {
                                ui.add(mm(value));
                            }
                        }
                    });
                });
            }
            match op {
                Some((i, Op::Remove)) => {
                    if !edit.f.relations.trim().is_empty(){self.status="Clear or revise sketch relations before removing a profile.".into();}else{edit.f.shapes.remove(i);}
                    edit.picked = None;
                }
                Some((i, what @ (Op::Round | Op::Arcs))) => {
                    let straight = matches!(edit.f.shapes[i], Shape::Rect { .. } | Shape::Poly(_) | Shape::Ngon { .. });
                    if !straight {
                        self.status = "This works on rectangles, polygons and line profiles.".into();
                    } else if !edit.f.relations.trim().is_empty() {
                        self.status = "Clear relations before changing vertex numbering.".into();
                    } else {
                        let outline = edit.f.shapes[i].outline();
                        edit.f.shapes[i] = Shape::Arcs(if matches!(what, Op::Round) {
                            rounded(&outline, self.round)
                        } else {
                            outline.iter().map(|p| [p[0], p[1], 0.]).collect()
                        });
                    }
                }
                Some((i, Op::Offset)) => {
                    if edit.f.relations.trim().is_empty()
                        && let Some(copy) = edit.f.shapes.get(i).and_then(|s| round_offset(s, self.offset))
                    {
                        edit.f.shapes.push(copy);
                    } else if edit.f.relations.trim().is_empty()
                        && let Some(shape) = edit.f.shapes.get(i)
                        && matches!(shape, Shape::Rect { .. } | Shape::Poly(_) | Shape::Ngon { .. } | Shape::Arcs(_))
                    {
                        if let Some(copy) = model::offset_polygon(&shape.outline(), self.offset) {
                            edit.f.shapes.push(Shape::Poly(copy));
                        } else {
                            self.status = "That offset would collapse or cross itself.".into();
                        }
                    } else {
                        self.status = "Offset works on a circle, slot, rectangle, polygon or arc profile without relations.".into();
                    }
                }
                Some((i, what @ (Op::Trim(_) | Op::Extend(_)))) => {
                    if let Some(Shape::Construction(a, b)) = edit.f.shapes.get(i).cloned() {
                        let edges = sketch_edges(&edit.f.shapes, i);
                        let result = match what {
                            Op::Trim(at_b) => trim_line(a, b, at_b, &edges),
                            Op::Extend(at_b) => extend_line(a, b, at_b, &edges),
                            _ => None,
                        };
                        if !edit.f.relations.trim().is_empty() {
                            self.status = "Clear relations before changing a centre line.".into();
                        } else if let Some(line) = result {
                            edit.f.shapes[i] = line;
                        } else {
                            self.status = "No sketch edge to trim or extend to.".into();
                        }
                    } else {
                        self.status = "Trim and extend work on centre lines.".into();
                    }
                }
                Some((i, Op::MirrorH)) => edit.f.shapes.push(mapped(&edit.f.shapes[i], |p| [-p[0], p[1]])),
                Some((i, Op::MirrorV)) => edit.f.shapes.push(mapped(&edit.f.shapes[i], |p| [p[0], -p[1]])),
                Some((i, Op::Copy)) => {
                    let step = self.copy_step;
                    edit.f.shapes.push(mapped(&edit.f.shapes[i], |p| [p[0] + step[0], p[1] + step[1]]));
                }
                None => {}
            }
            if edit.f.shapes.iter().any(|s| s.open() && !matches!(s, Shape::Construction(..)))
                && ui
                    .small_button("Join open lines")
                    .on_hover_text("Close every loop that the open lines make end to end into a profile")
                    .clicked()
            {
                if !edit.f.relations.trim().is_empty() {
                    self.status = "Clear relations before joining lines.".into();
                } else {
                    let (joined, n) = join_open(&edit.f.shapes);
                    if n == 0 {
                        self.status = "No open lines close a loop yet.".into();
                    } else {
                        edit.f.shapes = joined;
                        edit.picked = None;
                        self.status = format!("Joined {n} loop(s) into profiles.");
                    }
                }
            }
            if edit.f.shapes.is_empty() {
                ui.weak("Nothing drawn yet. Pick a tool on the Sketch tab and click in the view. A shape drawn inside another becomes a hole.");
            }
            ui.add_space(6.);
            if !edit.f.shapes.is_empty(){
                ui.strong("Sketch relations");
                ui.weak("Point = profile:vertex, starting at 0. On profile 0 just use the vertex number.");
                ui.add(egui::TextEdit::multiline(&mut edit.f.relations).desired_rows(3).desired_width(f32::INFINITY).hint_text("fix 0 0 0; h 0 1; distance 0 1 30"));
                ui.collapsing("Relation syntax",|ui|{
                    ui.label("x 0 5; y 1 12; dx 0 1 40; dy 1 2 10; h 0 1; v 1 2");
                    ui.label("parallel 0 1 2 3; perpendicular 0 1 1 2; equal 0 1 2 3; angle 0 1 1 2 90");
                    ui.label("coincident 0 1:0; midpoint 1:0 0 1; on 1:0 0 1; symmetric 0 1 2 3");
                    ui.label("tangent 1:0 0 1; concentric 1:0 2:0; touch 1:0 2:0; internal 1:0 2:0");
                });
                if ui.button("Solve and check").clicked(){
                    self.status=match edit.f.solve_relations(){
                        Ok(s)=>format!("{} free coordinates · {} redundant equations · residual {:.2e}",s.free,s.redundant,s.residual),
                        Err(e)=>e,
                    };
                }
            }
            field(ui, "Corner radius for Round", &mut self.round);
            ui.horizontal(|ui| {
                ui.label("Offset distance");
                ui.add(mm(&mut self.offset));
            });
            ui.horizontal(|ui| {
                ui.label("Copy step");
                ui.add(mm(&mut self.copy_step[0]));
                ui.add(mm(&mut self.copy_step[1]));
            });
            ui.horizontal(|ui| {
                ui.label("Snap grid");
                ui.add(egui::DragValue::new(&mut self.grid).speed(0.1).range(0.0..=100.0).suffix(" mm"));
            });
        });
        if plane != edit.f.plane {
            edit.f.plane = plane;
            if kind != Kind::Mirror {
                self.normal_to(plane);
            }
        }
        self.edit = Some(edit);
        if let Some(ok) = done {
            self.finish(ok);
        }
    }
    fn heads_up(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if ui
                .button(egui::RichText::new(I_FIT).size(18.))
                .on_hover_text("Zoom to Fit (F)")
                .clicked()
            {
                self.fit_pending = true;
            }
            ui.menu_button(format!("{I_BOX}  View Orientation"), |ui| {
                for (label, dir) in VIEWS {
                    if ui.button(*label).clicked() {
                        self.view.look_along(v(*dir));
                        self.fit_pending = true;
                        ui.close();
                    }
                }
                if let Some(plane) = self.edit.as_ref().map(|e| e.f.plane)
                    && ui.button("Normal To").clicked()
                {
                    self.normal_to(plane);
                    ui.close();
                }
            });
            let mut chosen = self.style;
            egui::ComboBox::from_id_salt("style")
                .selected_text(chosen.label())
                .show_ui(ui, |ui| {
                    for style in MeshStyle::ALL {
                        ui.selectable_value(&mut chosen, style, style.label());
                    }
                });
            if chosen != self.style {
                self.set_style(chosen);
            }
        });
    }

    fn viewport(&mut self, ui: &mut egui::Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        let ppp = ui.ctx().pixels_per_point();
        let size = (
            (rect.width() * ppp).round().max(1.) as u32,
            (rect.height() * ppp).round().max(1.) as u32,
        );
        let Some(rs) = self.rs.clone() else {
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "No GPU renderer is available on this machine.",
                egui::FontId::proportional(16.),
                Color32::RED,
            );
            return;
        };
        if self.fit_pending {
            self.fit_pending = false;
            self.fit(size);
        }
        self.interact(ui, rect, &response, size, ppp);
        if let Some(canvas) = self.canvas.as_mut() {
            canvas.resize(&rs, size.0, size.1);
            if std::mem::take(&mut self.scene_dirty) {
                canvas.prepare(&rs.device, &rs.queue, &self.scene, &self.view, size);
            }
            canvas.draw(&rs.device, &rs.queue, &self.view);
            if let Some(id) = canvas.texture_id() {
                ui.painter().image(
                    id,
                    rect,
                    Rect::from_min_max(Pos2::ZERO, Pos2::new(1., 1.)),
                    Color32::WHITE,
                );
            }
        }
        self.overlay(ui, rect, size, ppp);
    }

    fn interact(
        &mut self,
        ui: &egui::Ui,
        rect: Rect,
        response: &egui::Response,
        size: (u32, u32),
        ppp: f32,
    ) {
        let to_px = |pos: Pos2| {
            (
                ((pos.x - rect.min.x) * ppp) as f64,
                ((pos.y - rect.min.y) * ppp) as f64,
            )
        };
        if let Some(pos) = response.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            let factor = ((scroll as f64) * 0.0025).exp() / pinch as f64;
            if (factor - 1.).abs() > 1e-6 {
                let before = unproject(&self.view, to_px(pos), size);
                self.view.height = (self.view.height * factor).clamp(1e-6, 1e9);
                self.view.target =
                    self.view.target + (before - unproject(&self.view, to_px(pos), size));
            }
        }
        let delta = response.drag_delta() * ppp;
        let (ctrl, shift) = ui.input(|i| (i.modifiers.ctrl, i.modifiers.shift));
        let middle = response.dragged_by(PointerButton::Middle);
        let primary = response.dragged_by(PointerButton::Primary);
        let sketching = self
            .edit
            .as_ref()
            .is_some_and(|e| e.f.kind.sketched() || e.f.kind == Kind::Hole);
        if delta != Vec2::ZERO {
            if middle && shift {
                self.view.height =
                    (self.view.height * (delta.y as f64 * 0.008).exp()).clamp(1e-6, 1e9);
            } else if (middle && ctrl) || response.dragged_by(PointerButton::Secondary) {
                let (right, up, _) = self.view.basis();
                let scale = self.view.height / size.1 as f64;
                self.view.target = self.view.target - right * (delta.x as f64 * scale)
                    + up * (delta.y as f64 * scale);
            } else if middle || (primary && !sketching) {
                self.view
                    .orbit(-(delta.x as f64) * 0.008, -(delta.y as f64) * 0.008);
            }
        }

        let Some(edit) = &mut self.edit else {
            self.cursor_uv = None;
            return;
        };
        let view = self.view.clone();
        let screen = |p: [f64; 3]| {
            let s = view.project(v(p), size.0, size.1);
            (s.x, s.y)
        };
        let reach = |c: (f64, f64), a: (f64, f64), b: (f64, f64)| {
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let t = (((c.0 - a.0) * dx + (c.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-9))
                .clamp(0., 1.);
            (a.0 + dx * t - c.0).hypot(a.1 + dy * t - c.1)
        };
        let clicked = response
            .clicked_by(PointerButton::Primary)
            .then(|| response.interact_pointer_pos())
            .flatten();
        if matches!(edit.f.kind, Kind::Chamfer | Kind::Fillet) {
            self.cursor_uv = None;
            if let Some(pos) = clicked {
                let c = to_px(pos);
                let best = edit
                    .candidates
                    .iter()
                    .map(|e| (reach(c, screen(e[0]), screen(e[1])), *e))
                    .filter(|(d, _)| *d < 9. * ppp as f64)
                    .min_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((_, e)) = best {
                    match edit.f.edges.iter().position(|x| *x == e) {
                        Some(i) => drop(edit.f.edges.remove(i)),
                        None => edit.f.edges.push(e),
                    }
                }
            }
            return;
        }
        if !sketching {
            self.cursor_uv = None;
            return;
        }
        // Snap to the grid, then to points that already exist.
        let grid = self.grid;
        let snap = |edit: &Edit, pos: Pos2| -> Option<[f64; 2]> {
            let mut p = sketch_uv(&view, to_px(pos), size, &edit.f)?;
            if grid > 0. {
                p = p.map(|x| (x / grid).round() * grid);
            }
            let cursor = to_px(pos);
            let known = edit.f.shapes.iter().flat_map(|s| match s {
                Shape::Circle { x, y, .. }
                | Shape::Ngon { x, y, .. }
                | Shape::Ellipse { x, y, .. } => vec![[*x, *y]],
                Shape::Slot { x1, y1, x2, y2, .. } => vec![[*x1, *y1], [*x2, *y2]],
                other => other.outline(),
            });
            let near = known
                .chain(edit.pending.first().copied())
                .chain([[0., 0.]])
                .find(|q| {
                    let s = screen(edit.f.point(edit.f.offset, *q));
                    (s.0 - cursor.0).hypot(s.1 - cursor.1) < 9. * ppp as f64
                });
            Some(near.unwrap_or(p))
        };
        self.cursor_uv = response.hover_pos().and_then(|pos| snap(edit, pos));
        if response.hovered() {
            ui.ctx()
                .set_cursor_icon(if edit.tool == Draw::Select && edit.f.kind != Kind::Hole {
                    egui::CursorIcon::Default
                } else {
                    egui::CursorIcon::Crosshair
                });
        }
        if edit.f.kind == Kind::Hole {
            if let Some(p) = clicked.and_then(|pos| snap(edit, pos)) {
                (edit.f.p[0], edit.f.p[1]) = (p[0], p[1]);
            }
            return;
        }
        if response.double_clicked_by(PointerButton::Primary) {
            edit.close_chain();
        } else if let Some(pos) = clicked
            && let Some(p) = snap(edit, pos)
        {
            let first = edit.pending.first().copied();
            if edit.tool != Draw::Select
                && !edit.tool.chain()
                && edit.tool != Draw::Arc3
                && first.is_some()
            {
                edit.pending.clear();
            }
            let span = first.map(|a| (p[0] - a[0], p[1] - a[1], (p[0] - a[0]).hypot(p[1] - a[1])));
            match (edit.tool, first.zip(span)) {
                (Draw::Select, _) => {
                    let cursor = to_px(pos);
                    edit.picked = edit.f.shapes.iter().position(|s| {
                        s.edges().iter().any(|(a, b)| {
                            let a = screen(edit.f.point(edit.f.offset, *a));
                            let b = screen(edit.f.point(edit.f.offset, *b));
                            reach(cursor, a, b) < 7. * ppp as f64
                        })
                    });
                }
                (Draw::Trim, _) => {
                    let cursor = to_px(pos);
                    let hit = edit
                        .f
                        .shapes
                        .iter()
                        .enumerate()
                        .filter_map(|(i, s)| {
                            s.edges()
                                .iter()
                                .map(|(a, b)| {
                                    let a = screen(edit.f.point(edit.f.offset, *a));
                                    let b = screen(edit.f.point(edit.f.offset, *b));
                                    reach(cursor, a, b)
                                })
                                .reduce(f64::min)
                                .filter(|d| *d < 7. * ppp as f64)
                                .map(|d| (i, d))
                        })
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|h| h.0);
                    self.status = match hit {
                        None => "Click a line of the sketch to trim it.".into(),
                        Some(_) if !edit.f.relations.trim().is_empty() => {
                            "Clear relations before trimming.".into()
                        }
                        Some(i) => {
                            let shape = &edit.f.shapes[i];
                            let edges = sketch_edges(&edit.f.shapes, i);
                            match trim_at(&shape.outline(), !shape.open(), p, &edges) {
                                Some(pieces) => {
                                    edit.f.shapes.remove(i);
                                    for (k, piece) in pieces.into_iter().enumerate() {
                                        edit.f.shapes.insert(i + k, Shape::Open(piece));
                                    }
                                    edit.picked = None;
                                    "Trimmed. Join open lines turns a closed loop of pieces back into a profile.".into()
                                }
                                None => "That line needs to cross other lines to be trimmed (a closed profile, twice).".into(),
                            }
                        }
                    };
                }
                (Draw::Line | Draw::Arc | Draw::Spline | Draw::OpenSpline, _) => {
                    if first == Some(p) && edit.pending.len() >= 2 {
                        edit.close_chain();
                    } else if edit.pending.last() != Some(&p) {
                        edit.push_chain(p);
                    }
                }
                (Draw::Arc3, _) => {
                    if edit.pending.last() != Some(&p) {
                        edit.pending.push(p);
                        if edit.pending.len() == 3 {
                            let (a, b, c) = (edit.pending[0], edit.pending[1], edit.pending[2]);
                            if let Some(bulge) = model::bulge_three(a, b, c) {
                                edit.f
                                    .shapes
                                    .push(Shape::Arcs(vec![[a[0], a[1], bulge], [b[0], b[1], 0.]]));
                            } else {
                                self.status = "Those three points are collinear.".into();
                            }
                            edit.pending.clear();
                        }
                    }
                }
                (Draw::ArcCenter, _) => {
                    if edit.pending.last() != Some(&p) {
                        edit.pending.push(p);
                        if edit.pending.len() == 3 {
                            let (cx, cy) = (edit.pending[0][0], edit.pending[0][1]);
                            let (sx, sy) = (edit.pending[1][0], edit.pending[1][1]);
                            let (ex, ey) = (edit.pending[2][0], edit.pending[2][1]);
                            let r = (sx - cx).hypot(sy - cy);
                            let a0 = (sy - cy).atan2(sx - cx).to_degrees();
                            let a1 = (ey - cy).atan2(ex - cx).to_degrees();
                            if r > 1e-6 {
                                edit.f
                                    .shapes
                                    .push(Shape::Arcs(model::arc_segment(cx, cy, r, a0, a1)));
                            } else {
                                self.status = "The arc radius is zero.".into();
                            }
                            edit.pending.clear();
                        }
                    }
                }
                (_, None) => edit.pending.push(p),
                (_, Some((_, (_, _, d)))) if d == 0. => {}
                (Draw::Centerline, Some((a, (dx, dy, _)))) => {
                    edit.f
                        .shapes
                        .push(Shape::Construction(a, [a[0] + dx, a[1] + dy]));
                    edit.pending.clear();
                }
                (Draw::Rect, Some((a, (dx, dy, _)))) => {
                    if dx != 0. && dy != 0. {
                        edit.f.shapes.push(Shape::Rect {
                            x: a[0],
                            y: a[1],
                            w: dx,
                            h: dy,
                        });
                    }
                }
                (Draw::Parabola | Draw::Hyperbola, Some((a, _))) => {
                    if let Some(conic) = conic_through(a, p, edit.tool == Draw::Hyperbola) {
                        edit.f.shapes.push(conic);
                    }
                    edit.pending.clear();
                }
                (Draw::Circle, Some((a, (_, _, d)))) => edit.f.shapes.push(Shape::Circle {
                    x: a[0],
                    y: a[1],
                    r: d,
                }),
                (Draw::Slot, Some((a, (_, _, d)))) => edit.f.shapes.push(Shape::Slot {
                    x1: a[0],
                    y1: a[1],
                    x2: p[0],
                    y2: p[1],
                    r: (d / 4.).max(0.5),
                }),
                (Draw::Ngon, Some((a, (dx, dy, d)))) => edit.f.shapes.push(Shape::Ngon {
                    x: a[0],
                    y: a[1],
                    r: d,
                    n: 6,
                    rot: dy.atan2(dx).to_degrees(),
                }),
                (Draw::Ellipse, Some((a, (dx, dy, _)))) => {
                    if dx != 0. && dy != 0. {
                        edit.f.shapes.push(Shape::Ellipse {
                            x: a[0],
                            y: a[1],
                            rx: dx.abs(),
                            ry: dy.abs(),
                        });
                    }
                }
            }
        }
    }

    fn overlay(&self, ui: &egui::Ui, rect: Rect, size: (u32, u32), ppp: f32) {
        let painter = ui.painter_at(rect);
        let to_screen = |p: Vector3| {
            let s = self.view.project(p, size.0, size.1);
            Pos2::new(rect.min.x + s.x as f32 / ppp, rect.min.y + s.y as f32 / ppp)
        };
        let (right, up, _) = self.view.basis();
        // Orientation triad.
        let corner = rect.left_bottom() + Vec2::new(60., -60.);
        for (label, axis, color) in [
            ("X", Vector3::UNIT_X, Color32::from_rgb(215, 50, 45)),
            ("Y", Vector3::UNIT_Y, Color32::from_rgb(40, 150, 70)),
            ("Z", Vector3::UNIT_Z, Color32::from_rgb(40, 100, 230)),
        ] {
            let dir = Vec2::new(right.dot(&axis) as f32, -up.dot(&axis) as f32);
            if dir.length() > 0.1 {
                painter.arrow(corner, dir * 36., Stroke::new(2., color));
                painter.text(
                    corner + dir * 46.,
                    egui::Align2::CENTER_CENTER,
                    label,
                    egui::FontId::proportional(14.),
                    color,
                );
            }
        }
        painter.circle_filled(to_screen(Vector3::ZERO), 3., BLUE);

        let ring = |f: &Feature, offset: f64, points: &[[f64; 2]], stroke: Stroke| {
            let mut line: Vec<Pos2> = points
                .iter()
                .map(|p| to_screen(v(f.point(offset, *p))))
                .collect();
            line.extend(line.first().copied());
            painter.add(egui::Shape::line(line, stroke));
        };
        let outline = |f: &Feature, offset: f64, shape: &Shape, stroke: Stroke| {
            ring(f, offset, &shape.outline(), stroke)
        };
        let edge_lines = |edges: &[[[f64; 3]; 2]], stroke: Stroke| {
            for e in edges {
                painter.line_segment([to_screen(v(e[0])), to_screen(v(e[1]))], stroke);
            }
        };
        let hole_rings = |f: &Feature, stroke: Stroke| {
            outline(
                f,
                f.offset,
                &Shape::Circle {
                    x: f.p[0],
                    y: f.p[1],
                    r: f.p[2] / 2.,
                },
                stroke,
            );
            if f.p[3].round() as usize > 0 {
                outline(
                    f,
                    f.offset,
                    &Shape::Circle {
                        x: f.p[0],
                        y: f.p[1],
                        r: f.p[4] / 2.,
                    },
                    stroke,
                );
            }
        };
        let Some(edit) = &self.edit else {
            if let Some(f) = self.selected.and_then(|i| self.features.get(i)) {
                let stroke = Stroke::new(2., ORANGE);
                for shape in &f.shapes {
                    outline(f, f.offset, shape, stroke);
                }
                if f.kind == Kind::Hole {
                    hole_rings(f, stroke);
                }
                edge_lines(&f.edges, stroke);
            }
            return;
        };
        let f = &edit.f;
        let title = |text: String| {
            painter.text(
                rect.left_top() + Vec2::new(12., 10.),
                egui::Align2::LEFT_TOP,
                text,
                egui::FontId::proportional(14.),
                BLUE,
            );
        };
        if matches!(f.kind, Kind::Chamfer | Kind::Fillet) {
            edge_lines(&edit.candidates, Stroke::new(1.5, BLUE));
            edge_lines(&f.edges, Stroke::new(4., ORANGE));
            title(format!("Editing {}  ·  click edges", f.name));
            return;
        }
        if f.kind == Kind::SheetMetal
            && let Ok(blank) = f.flat()
        {
            let (a, b) = f.span();
            for z in [a, b] {
                ring(f, z, &blank.outline, Stroke::new(1.5, GREEN));
            }
        }
        if !f.kind.sketched() && f.kind != Kind::Hole {
            title(format!("Editing {}", f.name));
            return;
        }
        let at = |p: [f64; 2]| to_screen(v(f.point(f.offset, p)));
        // Sketch axes through the sketch origin.
        let reach = self.view.height * 2.;
        painter.line_segment(
            [at([-reach, 0.]), at([reach, 0.])],
            Stroke::new(1., Color32::from_rgba_unmultiplied(215, 50, 45, 110)),
        );
        painter.line_segment(
            [at([0., -reach]), at([0., reach])],
            Stroke::new(1., Color32::from_rgba_unmultiplied(40, 150, 70, 110)),
        );
        title(format!("Editing {}  ·  {}", f.name, f.plane.label()));
        if f.kind == Kind::Hole {
            hole_rings(f, Stroke::new(2., ORANGE));
            painter.circle_filled(at([f.p[0], f.p[1]]), 3., ORANGE);
            return;
        }
        if f.kind == Kind::Revolve {
            let (a, b) = if f.axis_v {
                ([0., -reach], [0., reach])
            } else {
                ([-reach, 0.], [reach, 0.])
            };
            painter.add(egui::Shape::dashed_line(
                &[at(a), at(b)],
                Stroke::new(1.5, GREEN),
                10.,
                5.,
            ));
        } else if f.has_sections() {
            if let Ok(rings) = f.sections() {
                let thin = Stroke::new(1., GREEN);
                for (i, ring) in rings.iter().enumerate() {
                    let mut screen: Vec<_> = ring.iter().map(|p| to_screen(v(*p))).collect();
                    screen.push(screen[0]);
                    painter.add(egui::Shape::line(screen, thin));
                    if i > 0 {
                        for j in (0..ring.len()).step_by((ring.len() / 8).max(1)) {
                            painter.line_segment(
                                [to_screen(v(rings[i - 1][j])), to_screen(v(ring[j]))],
                                thin,
                            );
                        }
                    }
                }
            }
        } else {
            // Preview of where the solid starts and ends.
            let (start, end) = f.span();
            let (start, end) = if matches!(f.kind, Kind::Loft | Kind::Sweep) && f.reverse {
                (end, start)
            } else {
                (start, end)
            };
            let thin = Stroke::new(1., GREEN);
            for shape in f.shapes.iter().filter(|s| s.valid()) {
                let near = shape.outline();
                let mut far = near.clone();
                if matches!(f.kind, Kind::Loft | Kind::Sweep) {
                    let n = near.len() as f64;
                    let c = near
                        .iter()
                        .fold([0., 0.], |c, p| [c[0] + p[0] / n, c[1] + p[1] / n]);
                    far = near
                        .iter()
                        .map(|p| {
                            [
                                c[0] + (p[0] - c[0]) * f.p[0] + f.p[1],
                                c[1] + (p[1] - c[1]) * f.p[0] + f.p[2],
                            ]
                        })
                        .collect();
                }
                ring(f, start, &near, thin);
                ring(f, end, &far, thin);
                let step = (near.len() / 4).max(1);
                for i in (0..near.len()).step_by(if near.len() > 8 { step } else { 1 }) {
                    painter.line_segment(
                        [
                            to_screen(v(f.point(start, near[i]))),
                            to_screen(v(f.point(end, far[i]))),
                        ],
                        thin,
                    );
                }
            }
        }
        for (i, shape) in f.shapes.iter().enumerate() {
            let color = if edit.picked == Some(i) {
                ORANGE
            } else if shape.valid() {
                BLUE
            } else {
                Color32::RED
            };
            let (stroke, color) = match shape {
                _ if shape.open() => (
                    Stroke::new(1.5, Color32::from_rgb(120, 170, 210)),
                    Color32::from_rgb(120, 170, 210),
                ),
                _ => (Stroke::new(2., color), color),
            };
            if let Shape::Construction(a, b) = shape {
                painter.line_segment(
                    [at(*a), at(*b)],
                    Stroke::new(1.5, Color32::from_rgb(120, 170, 210)),
                );
            } else if shape.open() {
                let line: Vec<Pos2> = shape.outline().iter().map(|p| at(*p)).collect();
                painter.add(egui::Shape::line(line, stroke));
            } else {
                outline(f, f.offset, shape, stroke);
            }
            if edit.picked == Some(i) {
                let mark = |j: usize, p: [f64; 2]| {
                    let pos = at(p);
                    painter.circle_filled(pos, 3., ORANGE);
                    painter.text(
                        pos + Vec2::new(5., -5.),
                        egui::Align2::LEFT_BOTTOM,
                        format!("{i}:{j}"),
                        egui::FontId::monospace(11.),
                        ORANGE,
                    );
                };
                match shape {
                    Shape::Poly(p) | Shape::Spline(p) | Shape::Open(p) | Shape::OpenSpline(p) => {
                        for (j, &p) in p.iter().enumerate().take(128) {
                            mark(j, p);
                        }
                    }
                    Shape::Arcs(p) => {
                        for (j, q) in p.iter().enumerate().take(128) {
                            mark(j, [q[0], q[1]]);
                        }
                    }
                    Shape::Construction(a, b) => {
                        mark(0, *a);
                        mark(1, *b);
                    }
                    Shape::Rect { x, y, .. }
                    | Shape::Circle { x, y, .. }
                    | Shape::Ngon { x, y, .. }
                    | Shape::Conic { x, y, .. }
                    | Shape::Ellipse { x, y, .. } => mark(0, [*x, *y]),
                    Shape::Slot { x1, y1, x2, y2, .. } => {
                        mark(0, [*x1, *y1]);
                        mark(1, [*x2, *y2]);
                    }
                }
            }
            // Driving sizes, shown like sketch dimensions.
            let note = match shape {
                Shape::Rect { x, y, w, h } => Some((
                    [x + w / 2., y + h / 2.],
                    format!("{} × {}", num(w.abs()), num(h.abs())),
                )),
                Shape::Circle { x, y, r } => Some(([*x, *y], format!("Ø{}", num(r.abs() * 2.)))),
                Shape::Slot { x1, y1, x2, y2, r } => Some((
                    [(x1 + x2) / 2., (y1 + y2) / 2.],
                    format!("R{}", num(r.abs())),
                )),
                Shape::Ngon { x, y, r, n, .. } => {
                    Some(([*x, *y], format!("{n} sides, R{}", num(r.abs()))))
                }
                Shape::Ellipse { x, y, rx, ry } => Some((
                    [*x, *y],
                    format!("{} × {}", num(rx.abs() * 2.), num(ry.abs() * 2.)),
                )),
                Shape::Poly(_)
                | Shape::Arcs(_)
                | Shape::Spline(_)
                | Shape::Construction(..)
                | Shape::Open(_)
                | Shape::OpenSpline(_)
                | Shape::Conic { .. } => None,
            };
            if let Some((p, text)) = note {
                painter.text(
                    at(p),
                    egui::Align2::CENTER_CENTER,
                    text,
                    egui::FontId::proportional(12.),
                    color,
                );
            }
        }
        // The shape being drawn, with a rubber band to the cursor.
        if let Some(cursor) = self.cursor_uv {
            let stroke = Stroke::new(1.5, BLUE);
            if let Some(a) = edit.pending.first() {
                let (dx, dy) = (cursor[0] - a[0], cursor[1] - a[1]);
                let d = dx.hypot(dy);
                let ghost = match edit.tool {
                    Draw::Centerline => Some(Shape::Construction([0., 0.], [0., 0.])),
                    Draw::Rect => Some(Shape::Rect {
                        x: a[0],
                        y: a[1],
                        w: dx,
                        h: dy,
                    }),
                    Draw::Circle => Some(Shape::Circle {
                        x: a[0],
                        y: a[1],
                        r: d,
                    }),
                    Draw::Slot => Some(Shape::Slot {
                        x1: a[0],
                        y1: a[1],
                        x2: cursor[0],
                        y2: cursor[1],
                        r: (d / 4.).max(0.5),
                    }),
                    Draw::Ngon => Some(Shape::Ngon {
                        x: a[0],
                        y: a[1],
                        r: d,
                        n: 6,
                        rot: dy.atan2(dx).to_degrees(),
                    }),
                    Draw::Ellipse => Some(Shape::Ellipse {
                        x: a[0],
                        y: a[1],
                        rx: dx.abs(),
                        ry: dy.abs(),
                    }),
                    _ => None,
                };
                if matches!(edit.tool, Draw::Parabola | Draw::Hyperbola)
                    && let Some(c) = conic_through(*a, cursor, edit.tool == Draw::Hyperbola)
                {
                    let line: Vec<Pos2> = c.outline().iter().map(|p| at(*p)).collect();
                    painter.add(egui::Shape::line(line, stroke));
                }
                match ghost {
                    Some(shape) => outline(f, f.offset, &shape, stroke),
                    None if edit.tool.chain() => {
                        let mut pts = edit.pending.clone();
                        let mut bulges = edit.bulges.clone();
                        bulges.resize(pts.len(), 0.);
                        if edit.tool == Draw::Arc && !pts.is_empty() {
                            let n = pts.len();
                            bulges[n - 1] = model::curves::next_bulge(&pts, &bulges, cursor);
                        }
                        pts.push(cursor);
                        let line = if edit.tool == Draw::OpenSpline && pts.len() >= 3 {
                            model::curves::open_spline_outline(&pts)
                        } else if edit.tool == Draw::Spline && pts.len() >= 3 {
                            let mut o = model::curves::spline_outline(&pts);
                            o.extend(o.first().copied());
                            o
                        } else {
                            model::curves::chain_outline(&pts, &bulges)
                        };
                        let points: Vec<Pos2> = line.iter().map(|p| at(*p)).collect();
                        painter.add(egui::Shape::line(points, stroke));
                    }
                    None => {}
                }
            }
            if edit.tool != Draw::Select {
                painter.rect_stroke(
                    Rect::from_center_size(at(cursor), Vec2::splat(9.)),
                    0.,
                    Stroke::new(1.5, ORANGE),
                    egui::StrokeKind::Middle,
                );
            }
        }
        for p in &edit.pending {
            painter.circle_filled(at(*p), 3., BLUE);
        }
    }
    fn shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let pressed = |key| ctx.input(|i| i.key_pressed(key));
        if ctx.input(|i| i.modifiers.command) {
            if pressed(Key::N) && self.discard_ok() {
                self.reset(vec![], None);
            }
            if pressed(Key::O) {
                self.open_dialog();
            }
            if pressed(Key::S) {
                self.save(ctx.input(|i| i.modifiers.shift));
            }
            if pressed(Key::Z) {
                self.step_back(ctx.input(|i| i.modifiers.shift));
            }
            if pressed(Key::Y) {
                self.step_back(true);
            }
            if pressed(Key::B) {
                self.cache.clear();
                self.rebuild();
            }
            return;
        }
        if pressed(Key::F) {
            self.fit_pending = true;
        }
        if let Some(edit) = &mut self.edit {
            for (key, tool) in [
                (Key::L, Draw::Line),
                (Key::R, Draw::Rect),
                (Key::C, Draw::Circle),
                (Key::A, Draw::Arc),
                (Key::S, Draw::Spline),
            ] {
                if pressed(key) {
                    edit.switch(tool);
                }
            }
            if pressed(Key::Enter) {
                edit.close_chain();
            }
            if pressed(Key::Escape) {
                if edit.pending.is_empty() {
                    edit.tool = Draw::Select;
                }
                edit.pending.clear();
            }
            if pressed(Key::Delete)
                && let Some(i) = edit.picked.take()
            {
                if edit.f.relations.trim().is_empty() {
                    edit.f.shapes.remove(i);
                } else {
                    self.status = "Clear sketch relations before removing a profile.".into();
                }
            }
        } else if pressed(Key::Delete)
            && let Some(i) = self.selected
        {
            self.delete(i);
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let control_ctx = ui.ctx().clone();
        self.serve_control(&control_ctx);
        let ctx = ui.ctx().clone();
        self.shortcuts(&ctx);
        if let Some(file) =
            ctx.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()))
            && self.discard_ok()
        {
            self.load(&file);
        }
        if ctx.input(|i| i.viewport().close_requested()) && (self.dirty || self.edit.is_some()) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            if self.discard_ok() {
                self.dirty = false;
                self.edit = None;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
        let title = format!(
            "{}{} — {APP_NAME}",
            self.part_name(),
            if self.dirty { " *" } else { "" }
        );
        if title != self.title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title = title;
        }

        egui::Panel::top("menu").show(ui, |ui| self.menu(ui));
        egui::Panel::top("ribbon").show(ui, |ui| {
            ui.add_space(3.);
            self.ribbon(ui);
        });
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label("Units: mm, g");
                    ui.separator();
                    ui.label(if self.assembly.is_some() {
                        "Editing Assembly"
                    } else if self.edit.is_some() {
                        "Editing Sketch"
                    } else {
                        "Editing Part"
                    });
                    if let Some(p) = self.cursor_uv {
                        ui.separator();
                        ui.monospace(format!("{}, {}", num(p[0]), num(p[1])));
                    }
                });
            });
        });
        egui::Panel::left("manager")
            .resizable(true)
            .default_size(270.)
            .show(ui, |ui| {
                if self.assembly.is_some() {
                    self.assembly_panel(ui);
                } else if self.edit.is_some() {
                    self.properties(ui);
                } else {
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| self.tree(ui));
                }
            });
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ui, |ui| {
                let rect = ui.max_rect();
                if !self.sheets.is_empty() {
                    ui.horizontal_wrapped(|ui| {
                        ui.strong("Embedded image · read only");
                        for (i, (name, _)) in self.sheets.iter().enumerate() {
                            if ui.selectable_value(&mut self.sheet, i, name).changed() {
                                self.texture = None;
                            }
                        }
                        ui.add(egui::Slider::new(&mut self.zoom, 0.25..=6.).text("Zoom"));
                        if ui.button("Save PNG").clicked()
                            && let Some(p) = rfd::FileDialog::new()
                                .add_filter("PNG", &["png"])
                                .save_file()
                            && import::ext(&p) == "png"
                            && let Err(e) = std::fs::write(p, &self.sheets[self.sheet].1)
                        {
                            self.status = e.to_string();
                        }
                    });
                    if self.texture.is_none() {
                        let bytes = &self.sheets[self.sheet].1;
                        let mut reader = image::ImageReader::with_format(
                            std::io::Cursor::new(bytes),
                            image::ImageFormat::Png,
                        );
                        let mut limits = image::Limits::default();
                        limits.max_image_width = Some(8192);
                        limits.max_image_height = Some(8192);
                        limits.max_alloc = Some(128 << 20);
                        reader.limits(limits);
                        let Ok(image) = reader.decode() else {
                            ui.label("Invalid or oversized preview.");
                            return;
                        };
                        let rgba = image.into_rgba8();
                        let img = egui::ColorImage::from_rgba_unmultiplied(
                            [rgba.width() as usize, rgba.height() as usize],
                            &rgba,
                        );
                        self.texture = Some(ctx.load_texture("sheet", img, Default::default()));
                    }
                    let tex = self.texture.as_ref().unwrap();
                    let size = tex.resolution_vec2();
                    let fit = (ui.available_width() / size.x).min(ui.available_height() / size.y);
                    egui::ScrollArea::both().show(ui, |ui| {
                        ui.image((tex.id(), size * fit * self.zoom));
                    });
                    return;
                }
                self.viewport(ui);
                egui::Area::new(egui::Id::unique("heads_up"))
                    .movable(false)
                    .pivot(egui::Align2::CENTER_TOP)
                    .fixed_pos(rect.center_top() + Vec2::new(0., 8.))
                    .show(&ctx, |ui| {
                        egui::Frame::popup(ui.style())
                            .inner_margin(5.)
                            .show(ui, |ui| self.heads_up(ui));
                    });
                if self.edit.is_some() {
                    // Confirmation corner.
                    egui::Area::new(egui::Id::unique("confirm"))
                        .movable(false)
                        .pivot(egui::Align2::RIGHT_TOP)
                        .fixed_pos(rect.right_top() + Vec2::new(-12., 10.))
                        .show(&ctx, |ui| {
                            ui.horizontal(|ui| {
                                let ok = ui
                                    .button(
                                        egui::RichText::new("OK").size(20.).strong().color(GREEN),
                                    )
                                    .on_hover_text("Confirm the feature");
                                let cancel = ui
                                    .button(
                                        egui::RichText::new("Cancel")
                                            .size(20.)
                                            .color(Color32::from_rgb(200, 40, 40)),
                                    )
                                    .on_hover_text("Cancel");
                                if ok.clicked() {
                                    self.finish(true);
                                } else if cancel.clicked() {
                                    self.finish(false);
                                }
                            });
                        });
                }
            });

        self.sheet_window(&ctx);
        if self.mass_open {
            let mut open = true;
            egui::Window::new("Mass Properties").open(&mut open).resizable(false).show(&ctx, |ui| {
                let volume = self.tri.volume().abs();
                egui::Grid::new("mass").num_columns(2).show(ui, |ui| {
                    egui::ComboBox::from_id_salt("material").selected_text(&self.material).show_ui(ui, |ui| {
                        for (name, d) in model::MATERIALS {
                            if ui.selectable_value(&mut self.material, name.to_owned(), name).clicked() {
                                self.density = d;
                            }
                        }
                        ui.separator();
                        if ui.selectable_label(self.material == "Custom", "Custom").clicked() {
                            self.material = "Custom".into();
                        }
                    });
                    ui.end_row();
                    ui.label("Density");
                    ui.add(egui::DragValue::new(&mut self.density).speed(0.05).range(0.001..=30.0).suffix(" g/cm³"));
                    if self.density != (model::MATERIALS.iter().find(|(n, _)| *n == self.material).map_or(self.density, |(_, d)| *d)) {
                        self.material = "Custom".into();
                    }
                    ui.end_row();

                    ui.add(egui::DragValue::new(&mut self.density).speed(0.05).range(0.001..=30.0).suffix(" g/cm³"));
                    ui.end_row();
                    for (label, value) in [
                        ("Mass", format!("{} g", num(volume / 1000. * self.density))),
                        ("Volume", format!("{} mm³", num(volume))),
                        ("Surface area", format!("{} mm²", num(self.tri.area()))),
                    ] {
                        ui.label(label);
                        ui.label(value);
                        ui.end_row();
                    }
                    if let Some((lo, hi)) = self.tri.bounds() {
                        ui.label("Size");
                        ui.label(format!("{} × {} × {} mm", num(hi[0] - lo[0]), num(hi[1] - lo[1]), num(hi[2] - lo[2])));
                        ui.end_row();
                    }
                });
                ui.weak("Curved faces are measured from the display mesh, so they read slightly low.");
            });
            self.mass_open = open;
        }
        if self.study_open {
            let mut open = true;
            egui::Window::new("Simulation").open(&mut open).resizable(false).show(&ctx, |ui| {
                if self.tri.tris.is_empty() {
                    ui.weak("Build a part first.");
                } else {
                    ui.weak("Samples the body onto bricks that fill its bounding box: one box face is held, one is loaded. Bricks stair-step curved walls.");
                    egui::Grid::new("study").num_columns(2).show(ui, |ui| {
                        ui.label("Cell size"); ui.add(egui::DragValue::new(&mut self.study.cell).speed(0.1).range(0.1..=200.).suffix(" mm")); ui.end_row();
                        ui.label("Young modulus"); ui.add(egui::DragValue::new(&mut self.study.youngs).speed(100.).range(1.0..=1e7).suffix(" MPa")); ui.end_row();
                        ui.label("Poisson ratio"); ui.add(egui::DragValue::new(&mut self.study.poisson).speed(0.01).range(0.0..=0.49)); ui.end_row();
                        ui.label("Held face"); egui::ComboBox::from_id_salt("sfixed").selected_text(model::STUDY_FACES[self.study.fixed]).show_ui(ui, |ui| { for (i, f) in model::STUDY_FACES.iter().enumerate() { ui.selectable_value(&mut self.study.fixed, i, *f); } }); ui.end_row();
                        ui.label("Loaded face"); egui::ComboBox::from_id_salt("sloaded").selected_text(model::STUDY_FACES[self.study.loaded]).show_ui(ui, |ui| { for (i, f) in model::STUDY_FACES.iter().enumerate() { ui.selectable_value(&mut self.study.loaded, i, *f); } }); ui.end_row();
                        ui.label("Force"); ui.horizontal(|ui| { ui.add(egui::DragValue::new(&mut self.study.force[0]).speed(1.)); ui.add(egui::DragValue::new(&mut self.study.force[1]).speed(1.)); ui.add(egui::DragValue::new(&mut self.study.force[2]).speed(1.)); }); ui.end_row();
                    });
                    if ui.button("Run study").clicked() {
                        let study = model::Study { cell: self.study.cell, youngs: self.study.youngs, poisson: self.study.poisson, fixed: self.study.fixed, loaded: self.study.loaded, force: self.study.force };
                        match model::study_solve(&self.tri, &study) {
                            Ok(out) => { self.study_result = Some(out); self.study_error = None; }
                            Err(e) => { self.study_error = Some(e); self.study_result = None; }
                        }
                    }
                    if let Some(e) = &self.study_error { ui.colored_label(egui::Color32::RED, e); }
                    if let Some(o) = &self.study_result {
                        ui.label(format!("{} elements, max displacement {:.3} mm, max von Mises {:.1} MPa", o.elements, o.max_displacement, o.max_von_mises));
                        ui.weak(format!("{} iterations, residual {:.1e}", o.iterations, o.residual));
                    }
                }
            });
            self.study_open = open;
        }
        if self.cam_open {
            let mut open = true;
            egui::Window::new("Manufacturing").open(&mut open).resizable(false).show(&ctx, |ui| {
                if self.tri.tris.is_empty() {
                    ui.weak("Build a part first.");
                } else {
                    ui.weak("3-axis raster from the top with a flat end mill. The stock is the bounding box.");
                    egui::Grid::new("cam").num_columns(2).show(ui, |ui| {
                        ui.label("Tool diameter"); ui.add(egui::DragValue::new(&mut self.cam.tool).speed(0.1).range(0.1..=100.).suffix(" mm")); ui.end_row();
                        ui.label("Stepover"); ui.add(egui::DragValue::new(&mut self.cam.stepover).speed(0.1).range(0.01..=100.).suffix(" mm")); ui.end_row();
                        ui.label("Stepdown"); ui.add(egui::DragValue::new(&mut self.cam.stepdown).speed(0.1).range(0.01..=1000.).suffix(" mm")); ui.end_row();
                        ui.label("Feed"); ui.add(egui::DragValue::new(&mut self.cam.feed).speed(10.).range(1.0..=100000.).suffix(" mm/min")); ui.end_row();
                        ui.label("Plunge"); ui.add(egui::DragValue::new(&mut self.cam.plunge).speed(10.).range(1.0..=100000.).suffix(" mm/min")); ui.end_row();
                        ui.label("Clearance"); ui.add(egui::DragValue::new(&mut self.cam.clearance).speed(0.1).range(0.1..=1000.).suffix(" mm")); ui.end_row();
                    });
                    if ui.button("Generate G-code").clicked() {
                        let job = model::CamJob { tool: self.cam.tool, stepover: self.cam.stepover, stepdown: self.cam.stepdown, feed: self.cam.feed, plunge: self.cam.plunge, clearance: self.cam.clearance };
                        self.cam_result = match model::mill(&self.tri, &job) {
                            Ok(p) => Some(format!("cut {:.0} mm, rapid {:.0} mm, {} levels, ~{:.1} min", p.cut_mm, p.rapid_mm, p.levels, p.minutes)),
                            Err(e) => Some(e)
                        };
                    }
                    if let Some(r) = &self.cam_result { ui.label(r); }
                    if ui.button("Save G-code").clicked() {
                        if let Some(path) = rfd::FileDialog::new().add_filter("G-code", &["nc", "tap"]).set_file_name("part.nc").save_file() {
                            let job = model::CamJob { tool: self.cam.tool, stepover: self.cam.stepover, stepdown: self.cam.stepdown, feed: self.cam.feed, plunge: self.cam.plunge, clearance: self.cam.clearance };
                            if let Ok(p) = model::mill(&self.tri, &job) { let _ = std::fs::write(&path, p.gcode); }
                        }
                    }
                }
            });
            self.cam_open = open;
        }
        if self.mold_open {
            let mut open = true;
            egui::Window::new("Mold").open(&mut open).resizable(false).show(&ctx, |ui| {
                if self.body.is_none() {
                    ui.weak("Build a part first.");
                } else {
                    ui.weak("Cuts the part out of an oversized block and splits the cavity at a parting plane, writing block, core and cavity as STEP.");
                    egui::Grid::new("mold").num_columns(2).show(ui, |ui| {
                        ui.label("Parting plane offset"); ui.add(egui::DragValue::new(&mut self.mold_offset).speed(0.5).suffix(" mm")); ui.end_row();
                        ui.label("Margin"); ui.add(egui::DragValue::new(&mut self.mold_margin).speed(0.5).range(0.1..=1000.).suffix(" mm")); ui.end_row();
                        ui.label("Shrinkage"); ui.add(egui::DragValue::new(&mut self.mold_shrink).speed(0.001).range(0.0..=0.2).suffix("")); ui.end_row();
                    });
                    if ui.button("Write mold STEP files").clicked() {
                        if let Some(dir) = rfd::FileDialog::new().pick_folder() {
                            let part = self.body.as_ref().unwrap();
                            let parting = [0., 0., 1.];
                            match model::mold(part, parting, self.mold_offset, self.mold_margin, self.mold_shrink) {
                                Ok((block, core, cavity, _)) => {
                                    for (name, solid) in [("block", &block), ("core", &core), ("cavity", &cavity)] {
                                        let mut p: model::Part = Default::default();
                                        p.insert(name.to_string(), std::sync::Arc::new(solid.clone()));
                                        let _ = std::fs::write(dir.join(format!("mold-{name}.step")), model::step_text(&p));
                                    }
                                    self.mold_error = None;
                                }
                                Err(e) => self.mold_error = Some(e),
                            }
                        }
                    }
                    if let Some(e) = &self.mold_error { ui.colored_label(egui::Color32::RED, e); }
                }
            });
            self.mold_open = open;
        }
        if self.cost_open {
            let mut open = true;
            egui::Window::new("Costing and footprint").open(&mut open).resizable(false).show(&ctx, |ui| {
                if self.tri.tris.is_empty() {
                    ui.weak("Build a part first.");
                    return;
                }
                ui.weak("Machined from a block the size of the part. Prices and footprint factors are rough defaults for comparing designs, not quotations.");
                egui::Grid::new("cost").num_columns(2).show(ui, |ui| {
                    ui.label("Material"); ui.label(&self.material); ui.end_row();
                    ui.label("Machine rate"); ui.add(egui::DragValue::new(&mut self.cost_inputs[0]).speed(1.).range(0.0..=10000.).suffix(" /h")); ui.end_row();
                    ui.label("Setup"); ui.add(egui::DragValue::new(&mut self.cost_inputs[1]).speed(1.).range(0.0..=100000.).suffix(" min")); ui.end_row();
                    ui.label("Quantity"); ui.add(egui::DragValue::new(&mut self.cost_inputs[2]).speed(1.).range(1.0..=1e6)); ui.end_row();
                });
                if ui.button("Estimate").clicked() {
                    self.cost_result = Some(model::estimate(&self.tri, &self.material, self.density, None, self.cost_inputs[0], None, self.cost_inputs[1], self.cost_inputs[2].round().max(1.) as usize));
                }
                match &self.cost_result {
                    Some(Ok(c)) => {
                        egui::Grid::new("cost_out").num_columns(2).show(ui, |ui| {
                            for (label, value) in [
                                ("Stock", format!("{:.3} kg", c.stock_kg)),
                                ("Machining time", format!("{:.1} min", c.minutes)),
                                ("Material", format!("{:.2}", c.material)),
                                ("Machining", format!("{:.2}", c.machining)),
                                ("Setup share", format!("{:.2}", c.setup)),
                                ("Cost each", format!("{:.2}", c.unit)),
                                ("Total", format!("{:.2}", c.total)),
                                ("Carbon each", format!("{:.2} kg CO2e", c.co2_kg)),
                                ("Energy each", format!("{:.0} MJ", c.energy_mj)),
                            ] {
                                ui.label(label);
                                ui.label(value);
                                ui.end_row();
                            }
                        });
                    }
                    Some(Err(e)) => {
                        ui.colored_label(egui::Color32::RED, e);
                    }
                    None => {}
                }
            });
            self.cost_open = open;
        }
        if self.help_open {
            let mut open = true;
            egui::Window::new("Quick start").open(&mut open).resizable(false).show(&ctx, |ui| {
                for line in [
                    "1. Features tab: pick Extruded Boss/Base or Revolved Boss/Base.",
                    "2. Choose the sketch plane on the left. Offset moves it, for example onto a face.",
                    "3. Sketch tab: Line (click points, click the first point or press Enter to close), Rectangle or Circle (two clicks). A shape inside another is a hole.",
                    "4. Set depth or angle, then confirm with OK.",
                    "5. Double-click a feature in the tree to change it. Right-click to suppress or delete.",
                    "6. Evaluate tab: Open in RCAD Viewer. The viewer follows every rebuild.",
                    "",
                    "Mouse: drag rotates (middle button while sketching), Ctrl+middle or right drag pans, wheel zooms, F fits.",
                    "Limit: a boss or cut may start on a face, but must not share a side face with the body. Overlap it slightly instead.",
                ] {
                    ui.label(line);
                }
            });
            self.help_open = open;
        }
    }
}

fn main() -> eframe::Result {
    // `rcadmodel --export part.rcadm part.step` (or `.stl`) converts without opening a window.
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().is_some_and(|a| a == "--mcp") {
        let options = match mcp::parse(&args[1..]) {
            Ok(o) if o.help => {
                println!("{}", mcp::USAGE);
                return Ok(());
            }
            Ok(o) => o,
            Err(usage) => {
                eprintln!("error: {usage}\n{}", mcp::USAGE);
                std::process::exit(2);
            }
        };
        if let Err(error) = mcp::run(options) {
            eprintln!("error: {error:#}");
            std::process::exit(1);
        }
        return Ok(());
    }
    if let [flag, input, output] = &args[..]
        && flag == "--export"
    {
        // The output extension picks the format: .stl, .dxf (drawing sheet) or STEP. Assemblies (.rcada) have no STEP.
        let lower = output.to_lowercase();
        let name = Path::new(input)
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let done = (|| -> Result<(), String> {
            let path = Path::new(input);
            let linked;
            let (path, options, density) = if import::ext(path) == "rcadd" {
                if !lower.ends_with(".dxf") && !lower.ends_with(".pdf") {
                    return Err("Linked drawings export to DXF or PDF only.".into());
                }
                linked = drawing::Options::read(path)?;
                (linked.0.as_path(), linked.1, linked.2)
            } else {
                (path, Default::default(), 7.85)
            };
            if input.eq_ignore_ascii_case(output) {
                return Err("Choose a different output path.".into());
            }
            if lower.ends_with(".png") && import::foreign(path) {
                let sheets = import::previews(path)?;
                return std::fs::write(output, &sheets[0].1).map_err(|e| e.to_string());
            }
            if !matches!(
                import::ext(Path::new(output)).as_str(),
                "step" | "stp" | "stl" | "dxf" | "pdf" | "rcada"
            ) {
                return Err("Unsupported output format.".into());
            }
            let (tri, body) = if import::foreign(path) || import::ext(path) == "rcada" {
                let asm = if import::foreign(path) {
                    import::geometry(path)?
                } else {
                    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
                    Assembly::from_text(&text, path)?.0
                };
                if !asm.missing.is_empty() {
                    return Err(asm.missing.join("; "));
                }
                if lower.ends_with(".rcada") {
                    return std::fs::write(output, asm.to_text()).map_err(|e| e.to_string());
                }
                (asm.merged(0.), None)
            } else {
                let body = checked_part(path)?;
                (model::mesh(&body), Some(body))
            };
            if tri.tris.is_empty() {
                return Err("No visible geometry.".into());
            }
            if lower.ends_with(".rcada") {
                return Err("Expected an imported model or assembly.".into());
            }
            let bytes = if lower.ends_with(".stl") {
                stl_bytes(&tri)
            } else if lower.ends_with(".dxf") {
                drawing::dxf(&tri, &name, density, "Custom", options).into_bytes()
            } else if lower.ends_with(".pdf") {
                drawing::pdf(&drawing::dxf(&tri, &name, density, "Custom", options))
            } else {
                model::step_text(&body.ok_or("assemblies export as .stl or .dxf")?).into_bytes()
            };
            std::fs::write(output, bytes).map_err(|e| e.to_string())
        })();
        if let Err(error) = done {
            eprintln!("error: {error}");
            std::process::exit(1);
        }
        return Ok(());
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(APP_NAME)
            .with_icon(std::sync::Arc::new(app_icon()))
            .with_inner_size([1360., 860.])
            .with_min_inner_size([800., 520.]),
        ..Default::default()
    };
    let launch = match launch_args() {
        Ok(l) => l,
        Err(usage) => {
            rfd::MessageDialog::new()
                .set_title(APP_NAME)
                .set_level(rfd::MessageLevel::Error)
                .set_description(format!("{usage}\n\n{GUI_USAGE}"))
                .show();
            std::process::exit(2);
        }
    };
    eframe::run_native(
        APP_NAME,
        options,
        Box::new(move |cc| {
            let mut app = App::new(cc, launch.file);
            app.start_control(&cc.egui_ctx, launch.control);
            Ok(Box::new(app))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn concentric_mates_align_the_numbered_holes_of_two_plates() {
        let plate = || {
            let mut base = Feature::new(Kind::Extrude, false, 1);
            base.plane = Plane::Top;
            base.shapes = vec![Shape::Rect {
                x: 0.,
                y: 0.,
                w: 60.,
                h: 40.,
            }];
            base.amount = 20.;
            let mut holes = vec![base];
            for (n, (x, y)) in [(10., 10.), (40., 25.)].into_iter().enumerate() {
                let mut h = Feature::new(Kind::Hole, true, n + 1);
                h.plane = Plane::Top;
                h.offset = 20.;
                h.amount = 20.;
                h.p = [x, y, 6., 0., 0., 0.];
                holes.push(h);
            }
            let body = model::rebuild(&holes, &mut vec![]).0.unwrap();
            let mut c = cube(1.);
            c.tri = model::mesh(&body);
            c
        };
        let mut asm = Assembly {
            comps: vec![plate(), plate()],
            ..Default::default()
        };
        asm.comps[1].pos = [100., 100., 30.];
        let listed = asm.comps[0].cylinders();
        assert_eq!(listed.len(), 2, "{listed:?}");
        // The child's first hole (10, 10) goes onto the parent's second hole (40, 25).
        asm.concentric_mate_with(1, 0, Some(0), Some(1)).unwrap();
        assert!(
            (asm.comps[1].pos[0] - 30.).abs() < 1e-6 && (asm.comps[1].pos[1] - 15.).abs() < 1e-6
        );
        // It keeps its height along the hole axis.
        assert!((asm.comps[1].pos[2] - 30.).abs() < 1e-6);
        // The first hole onto the first moves it the other way.
        asm.concentric_mate_with(1, 0, Some(0), Some(0)).unwrap();
        assert!(asm.comps[1].pos[0].abs() < 1e-6 && asm.comps[1].pos[1].abs() < 1e-6);
        // A number that does not exist is refused and leaves the mate as it was.
        let before = asm.comps[1].pos;
        assert!(asm.concentric_mate_with(1, 0, Some(5), Some(0)).is_err());
        assert_eq!(asm.comps[1].pos, before);
        // The mate follows the parent when it moves.
        asm.comps[0].pos = [5., 6., 0.];
        asm.solve_mates().unwrap();
        assert!((asm.comps[1].pos[0] - 5.).abs() < 1e-6 && (asm.comps[1].pos[1] - 6.).abs() < 1e-6);
    }

    #[test]
    fn concentric_mates_find_and_align_angled_holes() {
        // A plate with two holes, then the same mesh tilted so no hole runs along a part axis.
        let mut base = Feature::new(Kind::Extrude, false, 1);
        base.plane = Plane::Top;
        base.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 60.,
            h: 40.,
        }];
        base.amount = 20.;
        let mut features = vec![base];
        for (n, (x, y)) in [(10., 10.), (40., 25.)].into_iter().enumerate() {
            let mut h = Feature::new(Kind::Hole, true, n + 1);
            h.plane = Plane::Top;
            h.offset = 20.;
            h.amount = 20.;
            h.p = [x, y, 6., 0., 0., 0.];
            features.push(h);
        }
        let body = model::rebuild(&features, &mut vec![]).0.unwrap();
        let mut plate = cube(1.);
        plate.tri = model::mesh(&body);
        let (s, c) = 0.5f64.sin_cos();
        // Turn about X, then about Y.
        let turn = |p: [f64; 3]| {
            let q = [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]];
            [c * q[0] + s * q[2], q[1], -s * q[0] + c * q[2]]
        };
        let mut tilted = plate.clone();
        for p in &mut tilted.tri.points {
            *p = turn(*p);
        }
        let found = tilted.cylinders();
        assert_eq!(found.len(), 2, "{found:?}");
        let want = turn([0., 0., 1.]);
        for h in &found {
            let along: f64 = (0..3).map(|k| h.axis[k] * want[k]).sum();
            assert!(
                along.abs() > 0.9999 && (h.radius - 3.).abs() < 0.05,
                "{h:?}"
            );
        }
        // Each listed point lies on the tilted line of one of the holes.
        for (x, y) in [(10., 10.), (40., 25.)] {
            let base = turn([x, y, 0.]);
            assert!(found.iter().any(|h| {
                let d: [f64; 3] = std::array::from_fn(|k| h.point[k] - base[k]);
                let along: f64 = (0..3).map(|k| d[k] * want[k]).sum();
                (0..3)
                    .map(|k| (d[k] - want[k] * along).powi(2))
                    .sum::<f64>()
                    < 1e-4
            }));
        }
        let mut asm = Assembly {
            comps: vec![tilted, plate],
            ..Default::default()
        };
        asm.comps[1].pos = [100., 100., 30.];
        asm.concentric_mate_with(1, 0, Some(0), Some(1)).unwrap();
        let (child, parent) = (&asm.comps[1], &asm.comps[0]);
        let (ch, ph) = (&child.cylinders()[0], &parent.cylinders()[1]);
        let (cd, pd) = (child.local_dir(ch.axis), parent.local_dir(ph.axis));
        let along: f64 = (0..3).map(|k| cd[k] * pd[k]).sum();
        assert!(along.abs() > 0.9999, "{cd:?} {pd:?}");
        let (co, po) = (child.local_offset(ch.point), parent.local_offset(ph.point));
        let d: [f64; 3] = std::array::from_fn(|k| child.pos[k] + co[k] - parent.pos[k] - po[k]);
        let t: f64 = (0..3).map(|k| d[k] * pd[k]).sum();
        let gap: f64 = (0..3).map(|k| (d[k] - pd[k] * t).powi(2)).sum();
        assert!(gap < 1e-6, "{gap}");
    }

    fn close_bounds(x: &TriMesh, y: &TriMesh) -> bool {
        let (bx, by) = (x.bounds().unwrap(), y.bounds().unwrap());
        (0..3).all(|k| (bx.0[k] - by.0[k]).abs() < 1e-6 && (bx.1[k] - by.1[k]).abs() < 1e-6)
    }

    /// A folder holding two parts and a subassembly made of both.
    fn subassembly_folder() -> (tempfile::TempDir, Assembly) {
        let dir = tempfile::tempdir().unwrap();
        for name in ["bracket", "flange"] {
            std::fs::copy(
                format!("samples/{name}.rcadm"),
                dir.path().join(format!("{name}.rcadm")),
            )
            .unwrap();
        }
        let mut sub = Assembly::default();
        for name in ["bracket", "flange"] {
            sub.comps
                .push(Comp::load(&dir.path().join(format!("{name}.rcadm"))).unwrap());
        }
        sub.comps[1].pos = [0., 0., 40.];
        std::fs::write(
            dir.path().join("sub.rcada"),
            sub.to_text_with(&|c| c.path.file_name().unwrap().to_string_lossy().into_owned()),
        )
        .unwrap();
        (dir, sub)
    }

    #[test]
    fn a_subassembly_is_one_rigid_component_with_the_mass_of_its_parts() {
        let (dir, sub) = subassembly_folder();
        let mut comp = Comp::load(&dir.path().join("sub.rcada")).unwrap();
        assert_eq!(comp.name, "sub");
        assert!(close_bounds(&comp.tri, &sub.merged(0.)));
        // Moving the subassembly moves all of it.
        comp.pos = [100., 0., 0.];
        let (lo, hi) = (
            sub.merged(0.).bounds().unwrap(),
            comp.placed().bounds().unwrap(),
        );
        assert!((hi.0[0] - lo.0[0] - 100.).abs() < 1e-6 && (hi.1[2] - lo.1[2]).abs() < 1e-6);
        // Volume times density is the sum over the parts.
        let parts: f64 = sub
            .comps
            .iter()
            .map(|c| c.tri.volume().abs() * c.density)
            .sum();
        assert!((comp.tri.volume().abs() * comp.density - parts).abs() < parts * 1e-6);
        // It nests: an assembly of the subassembly loads as a component of a third.
        let mut mid = Assembly::default();
        mid.comps.push(comp.clone());
        std::fs::write(
            dir.path().join("mid.rcada"),
            mid.to_text_with(&|c| c.path.file_name().unwrap().to_string_lossy().into_owned()),
        )
        .unwrap();
        let outer = Comp::load(&dir.path().join("mid.rcada")).unwrap();
        assert!(outer.tri.bounds().is_some() && outer.tri.volume().abs() > 0.);
    }

    #[test]
    fn an_assembly_cannot_contain_itself_or_reach_outside_its_folder() {
        let (dir, _) = subassembly_folder();
        let row = |name: &str| format!("RCADASSEMBLY 1\nC\t{name}\t0\t0\t0\t2\t0\t1\n");
        std::fs::write(dir.path().join("loop.rcada"), row("loop.rcada")).unwrap();
        let error = Comp::load(&dir.path().join("loop.rcada")).err().unwrap();
        assert!(error.contains("contain itself"), "{error}");
        // Two assemblies that contain each other.
        std::fs::write(dir.path().join("a.rcada"), row("b.rcada")).unwrap();
        std::fs::write(dir.path().join("b.rcada"), row("a.rcada")).unwrap();
        let error = Comp::load(&dir.path().join("a.rcada")).err().unwrap();
        assert!(error.contains("contain itself"), "{error}");
        // A part outside the subassembly's folder is refused.
        let inner = dir.path().join("inner");
        std::fs::create_dir(&inner).unwrap();
        std::fs::write(inner.join("escape.rcada"), row("../bracket.rcadm")).unwrap();
        let error = Comp::load(&inner.join("escape.rcada")).err().unwrap();
        assert!(error.contains("outside"), "{error}");
        // A subassembly with nothing in it is refused too.
        std::fs::write(dir.path().join("empty.rcada"), "RCADASSEMBLY 1\n").unwrap();
        assert!(Comp::load(&dir.path().join("empty.rcada")).is_err());
    }

    #[test]
    fn pack_and_go_carries_a_subassembly_and_its_parts() {
        let (dir, _) = subassembly_folder();
        let mut top = Assembly::default();
        top.comps
            .push(Comp::load(&dir.path().join("sub.rcada")).unwrap());
        top.comps
            .push(Comp::load(&dir.path().join("bracket.rcadm")).unwrap());
        top.comps[1].pos = [80., 0., 0.];
        let out = dir.path().join("pack");
        std::fs::create_dir(&out).unwrap();
        let files = top.pack(&out, "top.rcada", false).unwrap();
        let names: std::collections::BTreeSet<_> = files
            .iter()
            .map(|f| f.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(
            names.into_iter().collect::<Vec<_>>(),
            ["bracket.rcadm", "flange.rcadm", "sub.rcada", "top.rcada"]
        );
        for file in ["sub.rcada", "top.rcada"] {
            let text = std::fs::read_to_string(out.join(file)).unwrap();
            assert!(
                !text.contains(dir.path().to_str().unwrap()),
                "{file}: {text}"
            );
        }
        // The packed folder opens on its own.
        let text = std::fs::read_to_string(out.join("top.rcada")).unwrap();
        let back = Assembly::from_text(&text, &out.join("top.rcada"))
            .unwrap()
            .0;
        assert!(close_bounds(&back.merged(0.), &top.merged(0.)));
        // The packed subassembly opens by itself, too.
        assert!(Comp::load(&out.join("sub.rcada")).is_ok());
    }

    fn cube(size: f64) -> Comp {
        let mut f = Feature::new(Kind::Extrude, false, 1);
        f.plane = Plane::Top;
        f.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: size,
            h: size,
        }];
        f.amount = size;
        let body = model::rebuild(&[f], &mut vec![]).0.unwrap();
        Comp {
            variant: None,
            path: PathBuf::new(),
            name: "cube".into(),
            pos: [0.; 3],
            axis: 2,
            angle: 0.,
            visible: true,
            frame: None,
            density: 7.85,
            blast: [0.; 3],
            tri: model::mesh(&body),
        }
    }
    #[test]
    fn angle_and_tangent_mates_position_the_child() {
        let asm = || Assembly {
            comps: vec![cube(10.), cube(10.)],
            ..Assembly::default()
        };
        let mut a = asm();
        let top = |c: &Comp| c.faces().iter().position(|f| f.normal[2] > 0.9).unwrap();
        let (c, p) = (top(&a.comps[1]), top(&a.comps[0]));
        a.tangent_mate(1, 0, c, p).unwrap();
        assert!(a.comps[1].pos != [0., 0., 0.], "{:?}", a.comps[1].pos);
        let mut b = asm();
        let (c, p) = (top(&b.comps[1]), top(&b.comps[0]));
        b.angle_mate(1, 0, c, p, 45.).unwrap();
        assert!(
            b.comps[1].pos != [0., 0., 0.],
            "{:?} {}",
            b.comps[1].pos,
            b.comps[1].angle
        );
    }

    #[test]
    fn components_are_placed_and_checked_for_interference() {
        let mut turned = cube(10.);
        (turned.angle, turned.pos) = (90., [100., 0., 0.]);
        let (lo, hi) = turned.placed().bounds().unwrap();
        assert!(
            (lo[0] - 90.).abs() < 1e-9 && (hi[0] - 100.).abs() < 1e-9 && (hi[1] - 10.).abs() < 1e-9,
            "{lo:?} {hi:?}"
        );
        let mut asm = Assembly {
            comps: vec![cube(10.), cube(10.)],
            ..Default::default()
        };
        asm.comps[1].pos = [5., 5., 5.];
        assert!(asm.interference().starts_with("Interference"));
        asm.comps[1].pos = [10., 0., 0.];
        assert_eq!(asm.interference(), "No interference found.");
        asm.comps[1].pos = [30., 0., 0.];
        assert_eq!(asm.interference(), "No interference found.");
    }

    #[test]
    fn slot_and_limit_preserve_free_motion_and_stop_at_rotated_datums() {
        let mut asm = Assembly {
            comps: vec![cube(8.), cube(4.), cube(2.)],
            ..Default::default()
        };
        asm.comps[0].pos = [10., 20., 30.];
        asm.comps[0].angle = 90.;
        let points = [[1., 0., 0.], [0., 2., 0.]];
        asm.mate_points(1, 0, "slot_x", 3., points).unwrap();
        assert_eq!(asm.comps[1].pos, [4., 20., 30.]);
        asm.set_mate(2, 1, "limit_y", 5.).unwrap();
        assert_eq!(asm.comps[2].pos, [0., 15., 0.]);
        asm.comps[1].pos = [8., 2., 9.];
        asm.solve_mates().unwrap();
        assert_eq!(asm.comps[1].pos, [8., 20., 30.]);
        asm.comps[1].pos[0] = 90.;
        asm.solve_mates().unwrap();
        assert_eq!(asm.comps[1].pos[0], 10.);
        assert!(asm.set_mate(1, 0, "limit_z", 1.).is_err());
        assert!(asm.set_mate(1, 0, "slot_x", -1.).is_err());
        for row in asm.to_text().lines().filter(|r| r.starts_with("M\t")) {
            let mate = mates::Mate::parse(&row.split('\t').collect::<Vec<_>>()).unwrap();
            assert!(asm.mates.contains(&mate));
        }
    }

    #[test]
    fn symmetric_mate_mirrors_rotated_datums_across_a_plane() {
        let mut asm = Assembly {
            comps: vec![cube(8.), cube(4.)],
            ..Default::default()
        };
        asm.comps[0].pos = [10., 20., 30.];
        asm.comps[0].angle = 90.;
        let points = [[1., 0., 0.], [0., 2., 0.]];
        asm.mate_points(1, 0, "symmetric_x", 5., points).unwrap();
        let parent = asm.comps[0].local_offset(points[1]);
        let child = asm.comps[1].local_offset(points[0]);
        let p = asm.comps[0].pos;
        let c = asm.comps[1].pos;
        assert!(((c[0] + child[0]) - (10. - (p[0] + parent[0]))).abs() < 1e-9);
        assert!(((c[1] + child[1]) - (p[1] + parent[1])).abs() < 1e-9);
        assert!(((c[2] + child[2]) - (p[2] + parent[2])).abs() < 1e-9);
        asm.mate_points(1, 0, "symmetric_y", -2., points)
            .unwrap_err();
    }

    #[test]
    fn width_and_path_mates_center_and_follow() {
        let mut asm = Assembly {
            comps: vec![cube(8.), cube(4.)],
            ..Default::default()
        };
        asm.comps[0].pos = [10., 20., 30.];
        asm.width_mate(1, 0, [0., 0., 0.], [0., 0., 0.], [10., 0., 0.])
            .unwrap();
        assert_eq!(asm.comps[1].pos, [15., 20., 30.]);
        asm.mate_points(1, 0, "clear", 0., [[0.; 3]; 2]).unwrap();
        asm.comps[1].pos = [0., 0., 0.];
        asm.path_mate(1, 0, [0., 0., 0.], [0., 0., 0.], [10., 0., 0.])
            .unwrap();
        assert_eq!(asm.comps[1].pos, [10., 20., 30.]);
        asm.comps[1].pos = [13., 27., 30.];
        asm.solve_mates().unwrap();
        assert_eq!(asm.comps[1].pos, [13., 20., 30.]);
        assert!(
            asm.path_mate(1, 0, [0., 0., 0.], [1., 0., 0.], [1., 0., 0.])
                .is_err()
        );
        for row in asm.to_text().lines().filter(|r| r.starts_with("M\t")) {
            let mate = mates::Mate::parse(&row.split('\t').collect::<Vec<_>>()).unwrap();
            assert!(asm.mates.contains(&mate));
        }
    }

    #[test]
    fn gear_mates_turn_children_by_the_ratio_and_chain() {
        let mut asm = Assembly {
            comps: vec![cube(8.), cube(4.), cube(2.)],
            ..Default::default()
        };
        asm.comps[0].angle = 30.;
        asm.set_mate(1, 0, "gear", 2.).unwrap();
        asm.set_mate(2, 1, "gear", 0.5).unwrap();
        asm.solve_mates().unwrap();
        assert!((asm.comps[1].angle + 60.).abs() < 1e-9);
        assert!((asm.comps[2].angle - 30.).abs() < 1e-9);
        assert!(asm.set_mate(1, 0, "gear", 0.).is_err());
        let rows: Vec<_> = asm
            .to_text()
            .lines()
            .filter(|r| r.starts_with("M\t"))
            .map(String::from)
            .collect();
        for row in rows {
            let mate = mates::Mate::parse(&row.split('\t').collect::<Vec<_>>()).unwrap();
            assert!(asm.mates.contains(&mate));
        }
    }

    #[test]
    fn datum_mates_transform_both_references_and_reject_conflicts() {
        let mut asm = Assembly {
            comps: vec![cube(8.), cube(4.), cube(2.)],
            ..Default::default()
        };
        asm.comps[0].pos = [10., 20., 30.];
        asm.comps[0].angle = 90.;
        asm.comps[1].angle = 180.;
        let points = [[2., 0., 1.], [4., 1., 6.]];
        asm.mate_points(1, 0, "point", 0., points).unwrap();
        let check = |a: [f64; 3], b: [f64; 3]| {
            assert!(
                a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-8),
                "{a:?} {b:?}"
            )
        };
        check(asm.comps[1].pos, [11., 24., 35.]);
        asm.mate_points(2, 1, "distance_x", -3., [[0.; 3]; 2])
            .unwrap();
        asm.mate_points(2, 0, "distance_y", 2., points).unwrap();
        check(asm.comps[2].pos, [8., 26., 0.]);
        let before = asm.mates.clone();
        assert!(asm.set_mate(1, 2, "seat", 0.).is_err());
        assert!(asm.mate_points(0, 2, "distance_x", 0., points).is_err());
        assert_eq!(asm.mates, before);
        asm.comps[0].angle = 0.;
        asm.solve_mates().unwrap();
        check(asm.comps[1].pos, [16., 21., 35.]);
        check(asm.comps[2].pos, [13., 23., 0.]);
        let text = asm.to_text();
        let loaded: Vec<_> = text
            .lines()
            .filter(|l| l.starts_with("M\t"))
            .map(|l| mates::Mate::parse(&l.split('\t').collect::<Vec<_>>()).unwrap())
            .collect();
        assert_eq!(loaded, before);
    }

    fn round_bar(size: f64, length: f64) -> Comp {
        let mut tri = TriMesh::default();
        let sides = 32;
        for i in 0..sides {
            let t0 = std::f64::consts::TAU * i as f64 / sides as f64;
            let t1 = std::f64::consts::TAU * (i + 1) as f64 / sides as f64;
            let p = |t: f64, z: f64| [size / 2. * t.cos(), size / 2. * t.sin(), z];
            let (a, b, c, d) = (p(t0, 0.), p(t1, 0.), p(t1, length), p(t0, length));
            let k = tri.points.len();
            tri.points.extend([a, b, c, d]);
            tri.tris.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
        }
        Comp {
            variant: None,
            path: PathBuf::new(),
            name: "bar".into(),
            pos: [0.; 3],
            axis: 2,
            angle: 0.,
            visible: true,
            blast: [0.; 3],
            frame: None,
            density: 7.85,
            tri,
        }
    }
    #[test]
    fn concentric_mate_aligns_cylinder_axes() {
        let mut asm = Assembly {
            comps: vec![round_bar(12., 100.), round_bar(12., 100.)],
            ..Default::default()
        };
        asm.comps[0].pos = [30., 5., 0.];
        asm.comps[1].pos = [-4., 9., 40.];
        asm.concentric_mate(1, 0).unwrap();
        assert!(
            asm.comps[1]
                .pos
                .iter()
                .zip([30., 5., 40.])
                .all(|(a, b)| (a - b).abs() < 1e-6),
            "{:?}",
            asm.comps[1].pos
        );
        // The pin follows the bore when the parent moves, keeping its axial offset.
        asm.comps[0].pos = [0., -8., 10.];
        asm.solve_mates().unwrap();
        let p = asm.comps[1].pos;
        assert!(
            p[0].abs() < 1e-6 && (p[1] + 8.).abs() < 1e-6 && (p[2] - 50.).abs() < 1e-6,
            "{p:?}"
        );
        // A crosswise bar turns to line up with the bore, then centres on it.
        asm.comps[1].pos = [40., 60., 5.];
        asm.comps[1].axis = 0;
        asm.comps[1].angle = 90.;
        asm.mates.clear();
        asm.concentric_mate(1, 0).unwrap();
        let a = asm.comps[1].local_dir([0., 0., 1.]);
        assert!(
            a[0].abs() < 1e-6 && a[1].abs() < 1e-6 && (a[2].abs() - 1.).abs() < 1e-6,
            "{a:?}"
        );
        let p = asm.comps[1].pos;
        assert!(
            p[0].abs() < 1e-6 && (p[1] + 8.).abs() < 1e-6 && (p[2] - 5.).abs() < 1e-6,
            "{p:?}"
        );
        // A box has no cylinder.
        let mut flat = Assembly {
            comps: vec![round_bar(12., 100.), cube(10.)],
            ..Default::default()
        };
        assert!(flat.concentric_mate(1, 0).is_err());
    }
    #[test]
    fn face_mate_aligns_opposite_planar_faces() {
        let mut asm = Assembly {
            comps: vec![cube(10.), cube(10.)],
            ..Default::default()
        };
        let (child, parent) = (0, 1);
        let pick = |c: &Comp, n: [f64; 3]| {
            c.faces()
                .iter()
                .position(|f| f.normal.iter().zip(n).all(|(a, b)| (a - b).abs() < 1e-6))
                .expect("face")
        };
        let top = pick(&asm.comps[child], [0., 0., 1.]);
        let bottom = pick(&asm.comps[parent], [0., 0., -1.]);
        asm.face_mate(child, parent, top, bottom, 0.).unwrap();
        assert!(
            asm.comps[child]
                .pos
                .iter()
                .zip([0., 0., -10.])
                .all(|(a, b)| (a - b).abs() < 1e-6),
            "{:?}",
            asm.comps[child].pos
        );
        // A gap pushes the child up along the parent's outward (-Z) normal, i.e. down.
        asm.comps[child].pos = [0.; 3];
        asm.mates.clear();
        asm.face_mate(child, parent, top, bottom, 2.).unwrap();
        assert!(
            (asm.comps[child].pos[2] + 12.).abs() < 1e-6,
            "{:?}",
            asm.comps[child].pos
        );
        // The mate follows a parent that is moved and turned about Z, and survives a reload.
        asm.comps[parent].pos = [30., 5., 7.];
        asm.comps[parent].angle = 90.;
        asm.solve_mates().unwrap();
        let p = asm.comps[child].pos;
        assert!((p[2] - (7. - 12.)).abs() < 1e-6, "{p:?}");
        let (lo, hi) = asm.comps[child].placed().bounds().unwrap();
        let (plo, phi) = asm.comps[parent].placed().bounds().unwrap();
        for k in 0..2 {
            assert!(
                (lo[k] + hi[k] - plo[k] - phi[k]).abs() < 1e-6,
                "{lo:?} {hi:?} {plo:?} {phi:?}"
            );
        }
        let row = asm.to_text();
        assert!(row.starts_with("RCADASSEMBLY 5") && row.contains("\tface\t"));
        // A side face turns to face the bottom, then meets it.
        asm.mates.clear();
        asm.comps[child].axis = 2;
        asm.comps[child].angle = 0.;
        asm.comps[child].pos = [0.; 3];
        let side = pick(&asm.comps[child], [1., 0., 0.]);
        asm.face_mate(child, parent, side, bottom, 0.).unwrap();
        let n = asm.comps[child].local_dir([1., 0., 0.]);
        assert!(
            n.iter()
                .zip([0., 0., 1.])
                .all(|(a, b)| (a - b).abs() < 1e-6),
            "{n:?}"
        );
    }
    #[test]
    fn mates_follow_chains_and_reject_cycles() {
        let mut a = Assembly {
            comps: vec![cube(4.), cube(10.), cube(6.), cube(2.)],
            ..Default::default()
        };
        a.set_mate(3, 2, "seat", 2.).unwrap();
        a.set_mate(2, 1, "seat", 0.).unwrap();
        a.set_mate(2, 1, "center", 0.).unwrap();
        a.comps[1].pos = [10., 12., 7.];
        a.solve_mates().unwrap();
        assert_eq!(a.comps[2].pos, [12., 14., 17.]);
        assert_eq!(a.comps[3].pos[2], 25.);
        assert!(a.set_mate(1, 3, "seat", 0.).is_err());
        a.remove_component(0);
        a.solve_mates().unwrap();
        assert_eq!(a.mates.len(), 3);
        a.remove_component(1);
        assert!(a.mates.is_empty());
    }

    #[test]
    fn click_trim_and_join_make_the_outline_of_two_overlapping_profiles() {
        let circle = Shape::Circle {
            x: 0.,
            y: 0.,
            r: 5.,
        };
        let bar = Shape::Rect {
            x: 3.,
            y: -2.,
            w: 7.,
            h: 4.,
        };
        let mut shapes = vec![circle, bar];
        // Cut away the part of the circle inside the bar, then the part of the bar inside the circle.
        let edges = sketch_edges(&shapes, 0);
        let outside = trim_at(&shapes[0].outline(), true, [5., 0.], &edges).unwrap();
        assert_eq!(outside.len(), 1);
        let edges = sketch_edges(&shapes, 1);
        let rest = trim_at(&shapes[1].outline(), true, [3., 0.], &edges).unwrap();
        assert_eq!(rest.len(), 1);
        shapes = vec![
            Shape::Open(outside[0].clone()),
            Shape::Open(rest[0].clone()),
        ];
        // Two chains that meet at both ends make one closed profile.
        let (joined, loops) = join_open(&shapes);
        assert_eq!(loops, 1);
        assert_eq!(joined.len(), 1);
        let area = model::area_of(&joined[0]);
        assert!((96. ..100.).contains(&area), "{area}");
        // Chains that do not close are kept.
        let (kept, none) = join_open(&shapes[..1]);
        assert_eq!((kept.len(), none), (1, 0));
    }

    #[test]
    fn click_trim_splits_an_open_line_and_refuses_a_lone_profile() {
        let line = Shape::Open(vec![[0., 0.], [5., 0.], [10., 0.]]);
        let walls = [
            Shape::Construction([3., -1.], [3., 1.]),
            Shape::Construction([7., -1.], [7., 1.]),
        ];
        let shapes = [line.clone(), walls[0].clone(), walls[1].clone()];
        let edges = sketch_edges(&shapes, 0);
        // Between the walls: the line splits into two pieces.
        let pieces = trim_at(&line.outline(), false, [5., 0.], &edges).unwrap();
        assert_eq!(
            pieces,
            vec![vec![[0., 0.], [3., 0.]], vec![[7., 0.], [10., 0.]]]
        );
        // Before the first wall only the stretch up to it is cut away.
        let pieces = trim_at(&line.outline(), false, [1., 0.], &edges).unwrap();
        assert_eq!(pieces, vec![vec![[3., 0.], [5., 0.], [10., 0.]]]);
        // A line that nothing crosses is removed whole.
        let alone = trim_at(&line.outline(), false, [5., 0.], &[]).unwrap();
        assert!(alone.is_empty());
        // A closed profile crossed by nothing cannot be trimmed.
        let square = Shape::Rect {
            x: 0.,
            y: 0.,
            w: 2.,
            h: 2.,
        };
        assert!(trim_at(&square.outline(), true, [1., 0.], &[]).is_none());
    }

    #[test]
    fn conics_land_on_their_equations() {
        let parabola = conic_through([1., 2.], [1., 6.], false).unwrap();
        let outline = parabola.outline();
        // Vertex at the middle, symmetric about the axis, and each point on y = x^2 / 4f.
        assert_eq!(outline.len(), 49);
        let (mid, a) = (outline[24], 2.);
        assert!((mid[0] - 1.).abs() < 1e-9 && (mid[1] - 2.).abs() < 1e-9);
        for p in &outline {
            let (u, v) = (p[0] - 1., p[1] - 2.);
            // The axis points along +Y, so the local coordinates are (x, y).
            assert!((v - u * u / (4. * a)).abs() < 1e-9, "{p:?}");
        }
        let hyperbola = conic_through([0., 0.], [4., 0.], true).unwrap();
        let outline = hyperbola.outline();
        let (a, b) = (2., 2.);
        for p in &outline {
            assert!(
                (p[0] * p[0] / (a * a) - p[1] * p[1] / (b * b) - 1.).abs() < 1e-9,
                "{p:?}"
            );
        }
        assert!(outline[24][0] > 1.99 && outline[24][0] < 2.01);
        assert!(parabola.valid() && hyperbola.valid() && parabola.open());
    }

    #[test]
    fn centre_lines_trim_and_extend_to_the_nearest_edge() {
        let wall = Shape::Rect {
            x: 4.,
            y: -5.,
            w: 2.,
            h: 10.,
        };
        let line = Shape::Construction([0., 0.], [10., 0.]);
        let shapes = [line, wall];
        let edges = sketch_edges(&shapes, 0);
        // Both walls of the rectangle cross the line at x = 4 and x = 6.
        assert_eq!(
            trim_line([0., 0.], [10., 0.], false, &edges),
            Some(Shape::Construction([4., 0.], [10., 0.]))
        );
        assert_eq!(
            trim_line([0., 0.], [10., 0.], true, &edges),
            Some(Shape::Construction([0., 0.], [6., 0.]))
        );
        // A short line stops at the near wall, and the one pointing away finds nothing.
        assert_eq!(
            extend_line([0., 0.], [2., 0.], true, &edges),
            Some(Shape::Construction([0., 0.], [4., 0.]))
        );
        assert_eq!(
            extend_line([8., 0.], [10., 0.], false, &edges),
            Some(Shape::Construction([6., 0.], [10., 0.]))
        );
        assert_eq!(extend_line([8., 0.], [10., 0.], true, &edges), None);
        // Parallel to the walls and clear of the ends: nothing to meet.
        assert_eq!(trim_line([0., 8.], [10., 8.], true, &edges), None);
    }

    #[test]
    fn circle_and_slot_offsets_keep_the_centre_and_reject_collapse() {
        let circle = Shape::Circle {
            x: 3.,
            y: 1.,
            r: 2.,
        };
        assert_eq!(
            round_offset(&circle, 1.5),
            Some(Shape::Circle {
                x: 3.,
                y: 1.,
                r: 3.5
            })
        );
        assert_eq!(round_offset(&circle, -2.), None);
        let slot = Shape::Slot {
            x1: 0.,
            y1: 0.,
            x2: 10.,
            y2: 0.,
            r: 2.,
        };
        assert_eq!(
            round_offset(&slot, -1.),
            Some(Shape::Slot {
                x1: 0.,
                y1: 0.,
                x2: 10.,
                y2: 0.,
                r: 1.
            })
        );
        assert_eq!(round_offset(&slot, -2.5), None);
        let square = Shape::Rect {
            x: 0.,
            y: 0.,
            w: 4.,
            h: 4.,
        };
        assert_eq!(round_offset(&square, 1.), None);
    }

    #[test]
    fn sketch_fillet_rounds_every_corner() {
        let square = Shape::Rect {
            x: 0.,
            y: 0.,
            w: 10.,
            h: 10.,
        }
        .outline();
        let round = Shape::Arcs(rounded(&square, 2.));
        assert!(round.outline().len() > 16);
        assert!(
            (model::area_of(&round) - (100. - (4. - std::f64::consts::PI) * 4.)).abs() < 0.2,
            "{}",
            model::area_of(&round)
        );
        let mirrored = mapped(
            &Shape::Circle {
                x: 3.,
                y: 1.,
                r: 2.,
            },
            |p| [-p[0], p[1]],
        );
        assert_eq!(
            mirrored,
            Shape::Circle {
                x: -3.,
                y: 1.,
                r: 2.
            }
        );
    }
}

#[cfg(test)]
#[test]
fn exploded_steps_scale_with_the_percent_and_survive_a_save() {
    let mut asm = Assembly::default();
    for name in ["bracket", "flange"] {
        asm.comps
            .push(Comp::load(Path::new(&format!("samples/{name}.rcadm"))).unwrap());
    }
    // Without steps, components rise by index along Z.
    let plain = asm.merged(10.).bounds().unwrap();
    assert!(plain.1[2] > asm.merged(0.).bounds().unwrap().1[2]);
    asm.comps[1].blast = [30., 0., 0.];
    let rest = asm.merged(0.).bounds().unwrap();
    let half = asm.merged(50.).bounds().unwrap();
    let full = asm.merged(100.).bounds().unwrap();
    // The bracket stays; the flange slides along X by half, then all, of its step.
    let width = |b: ([f64; 3], [f64; 3])| b.1[0] - b.0[0];
    let (grow_half, grow_full) = (width(half) - width(rest), width(full) - width(rest));
    assert!(half.1[2] == rest.1[2] && full.1[2] == rest.1[2]);
    assert!(grow_half >= 0. && grow_half <= grow_full && grow_full <= 30. + 1e-9);
    assert!(grow_full > 0., "{grow_full}");
    let text = asm.to_text();
    assert!(text.starts_with("RCADASSEMBLY 6") && text.contains("blast=30,0,0"));
    let back = Assembly::from_text(&text, Path::new("sample.rcada"))
        .unwrap()
        .0;
    assert_eq!(back.comps[1].blast, [30., 0., 0.]);
    assert_eq!(back.comps[0].blast, [0.; 3]);
    let (x, y) = (
        back.merged(100.).bounds().unwrap(),
        asm.merged(100.).bounds().unwrap(),
    );
    for k in 0..3 {
        assert!(
            (x.0[k] - y.0[k]).abs() < 1e-6 && (x.1[k] - y.1[k]).abs() < 1e-6,
            "{x:?} {y:?}"
        );
    }
    assert!(
        Assembly::from_text(
            &text.replace("blast=30,0,0", "blast=1,2"),
            Path::new("sample.rcada")
        )
        .is_err()
    );
}

#[cfg(test)]
#[test]
fn pack_and_go_copies_parts_renames_clashes_and_reopens_elsewhere() {
    let scratch = tempfile::tempdir().unwrap();
    let (a, b, out) = (
        scratch.path().join("a"),
        scratch.path().join("b"),
        scratch.path().join("pack"),
    );
    for d in [&a, &b, &out] {
        std::fs::create_dir(d).unwrap();
    }
    // Two different parts that share a file name, in different folders.
    std::fs::copy("samples/flange.rcadm", a.join("part.rcadm")).unwrap();
    std::fs::copy("samples/bracket.rcadm", b.join("part.rcadm")).unwrap();
    let mut asm = Assembly::default();
    for path in [
        a.join("part.rcadm"),
        b.join("part.rcadm"),
        a.join("part.rcadm"),
    ] {
        asm.comps.push(Comp::load(&path).unwrap());
    }
    asm.comps[1].pos = [50., 0., 0.];
    let files = asm.pack(&out, "set.rcada", false).unwrap();
    assert_eq!(files.len(), 3, "{files:?}");
    assert!(out.join("part.rcadm").is_file() && out.join("part_2.rcadm").is_file());
    let text = std::fs::read_to_string(out.join("set.rcada")).unwrap();
    assert!(text.contains("C\tpart.rcadm\t") && text.contains("C\tpart_2.rcadm\t"));
    assert!(!text.contains(scratch.path().to_str().unwrap()));
    let back = Assembly::from_text(&text, &out.join("set.rcada"))
        .unwrap()
        .0;
    assert_eq!(back.comps.len(), 3);
    for (x, y) in back.comps.iter().zip(&asm.comps) {
        assert_eq!(x.pos, y.pos);
        let (bx, by) = (x.tri.bounds().unwrap(), y.tri.bounds().unwrap());
        for k in 0..3 {
            // Two loads of one file agree to rounding, not to the last bit.
            assert!(
                (bx.0[k] - by.0[k]).abs() < 1e-6 && (bx.1[k] - by.1[k]).abs() < 1e-6,
                "{bx:?} {by:?}"
            );
        }
    }
    // A second pack refuses to replace the files; with overwrite it succeeds.
    let again = asm.pack(&out, "set.rcada", false);
    assert!(again.is_err(), "{again:?}");
    assert!(asm.pack(&out, "set.rcada", true).is_ok());
    // A missing part writes nothing.
    std::fs::remove_file(a.join("part.rcadm")).unwrap();
    let empty = scratch.path().join("empty");
    std::fs::create_dir(&empty).unwrap();
    assert!(asm.pack(&empty, "x.rcada", false).is_err());
    assert_eq!(std::fs::read_dir(&empty).unwrap().count(), 0);
}

#[cfg(test)]
#[test]
fn native_reference_round_trip() {
    let mut asm = Assembly::default();
    let mut c = Comp::load(Path::new("samples/bracket.rcadm")).unwrap();
    c.frame = Some([[0., -1., 0., 25.], [1., 0., 0., -13.], [0., 0., 1., 9.]]);
    asm.comps.push(c);
    let text = asm.to_text();
    let restored = Assembly::from_text(&text, Path::new("sample.rcada"))
        .unwrap()
        .0;
    assert_eq!(asm.merged(0.).bounds(), restored.merged(0.).bounds());
    assert!(
        Assembly::from_text(
            &text.replace("bracket.rcadm", "missing.rcadm"),
            Path::new("sample.rcada")
        )
        .is_err()
    );
}

/// Scale, extra views, dimensions and notes of the drawing sheet.
fn drawing_sheet_editor(ui: &mut egui::Ui, o: &mut drawing::Options) {
    use drawing::{Dimension, ExtraView, Kind, Note};
    ui.horizontal(|ui| {
        ui.label("Scale");
        let mut s = if o.scale > 0. { o.scale } else { 1. };
        if ui
            .add(
                egui::DragValue::new(&mut s)
                    .range(0.01..=100.)
                    .speed(0.05)
                    .custom_formatter(|v, _| {
                        if v >= 1. {
                            format!("{}:1", v)
                        } else {
                            format!("1:{}", (1. / v * 100.).round() / 100.)
                        }
                    }),
            )
            .changed()
        {
            o.scale = if (s - 1.).abs() < 1e-9 { 0. } else { s };
        }
        ui.weak("2:1 = 2, 1:2 = 0.5");
    });
    ui.label("Extra views below the front view");
    ui.horizontal_wrapped(|ui| {
        for (name, dir) in [
            ("BACK", [0., 1., 0.]),
            ("LEFT", [-1., 0., 0.]),
            ("RIGHT", [1., 0., 0.]),
            ("BOTTOM", [0., 0., -1.]),
        ] {
            let at = o.views.iter().position(|v| v.label == name);
            if ui.selectable_label(at.is_some(), name).clicked() {
                match at {
                    Some(i) => {
                        o.views.remove(i);
                    }
                    None if o.views.len() < 8 => o.views.push(ExtraView {
                        label: name.into(),
                        dir,
                    }),
                    None => {}
                }
            }
        }
    });
    let views: Vec<String> = ["FRONT", "TOP", "RIGHT", "ISOMETRIC"]
        .iter()
        .map(|s| s.to_string())
        .chain(o.views.iter().map(|v| v.label.clone()))
        .collect();
    ui.collapsing(format!("Dimensions ({})", o.dimensions.len()), |ui| {
        let mut remove = None;
        for (i, d) in o.dimensions.iter_mut().enumerate() {
            ui.push_id(i, |ui| {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("kind")
                        .selected_text(match d.kind {
                            Kind::Linear => "Linear",
                            Kind::Radius => "Radius",
                            Kind::Diameter => "Diameter",
                            Kind::Angle => "Angle",
                        })
                        .width(80.)
                        .show_ui(ui, |ui| {
                            for (k, n) in [
                                (Kind::Linear, "Linear"),
                                (Kind::Radius, "Radius"),
                                (Kind::Diameter, "Diameter"),
                                (Kind::Angle, "Angle"),
                            ] {
                                ui.selectable_value(&mut d.kind, k, n);
                            }
                        });
                    egui::ComboBox::from_id_salt("view")
                        .selected_text(d.view.clone())
                        .width(90.)
                        .show_ui(ui, |ui| {
                            for v in &views {
                                ui.selectable_value(&mut d.view, v.clone(), v);
                            }
                        });
                    if ui.small_button("Delete").clicked() {
                        remove = Some(i);
                    }
                });
                if d.kind == Kind::Angle && d.vertex.is_none() {
                    d.vertex = Some([0.; 3]);
                }
                if d.kind != Kind::Angle {
                    d.vertex = None;
                }
                let (a, b, c) = match d.kind {
                    Kind::Linear => ("From", "To", ""),
                    Kind::Radius | Kind::Diameter => ("Centre", "On circle", ""),
                    Kind::Angle => ("Vertex", "Ray 1", "Ray 2"),
                };
                let _ = c;
                let point = |ui: &mut egui::Ui, label: &str, p: &mut [f64; 3]| {
                    ui.horizontal(|ui| {
                        ui.label(label);
                        for v in p.iter_mut() {
                            ui.add(egui::DragValue::new(v).speed(0.5));
                        }
                    });
                };
                if d.kind == Kind::Angle {
                    point(ui, a, d.vertex.as_mut().unwrap());
                    point(ui, b, &mut d.from);
                    point(ui, c, &mut d.to);
                } else {
                    point(ui, a, &mut d.from);
                    point(ui, b, &mut d.to);
                }
                ui.horizontal(|ui| {
                    let mut own = d.offset.is_some();
                    if ui
                        .checkbox(
                            &mut own,
                            if d.kind == Kind::Angle {
                                "Arc radius"
                            } else {
                                "Line offset"
                            },
                        )
                        .changed()
                    {
                        d.offset = own.then_some(10.);
                    }
                    if let Some(x) = &mut d.offset {
                        ui.add(egui::DragValue::new(x).speed(0.5));
                    }
                });
                ui.separator();
            });
        }
        if let Some(i) = remove {
            o.dimensions.remove(i);
        }
        if o.dimensions.len() < 32 && ui.button("Add dimension").clicked() {
            o.dimensions.push(Dimension {
                kind: Kind::Linear,
                vertex: None,
                view: "FRONT".into(),
                from: [0.; 3],
                to: [10., 0., 0.],
                offset: None,
            });
        }
    });
    ui.collapsing(format!("Notes ({})", o.notes.len()), |ui| {
        let mut remove = None;
        for (i, n) in o.notes.iter_mut().enumerate() {
            ui.push_id(("note", i), |ui| {
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut n.at[0]).speed(0.5).prefix("x "));
                    ui.add(egui::DragValue::new(&mut n.at[1]).speed(0.5).prefix("y "));
                    ui.add(egui::TextEdit::singleline(&mut n.text).desired_width(140.));
                    if n.text.len() > 120 {
                        n.text.truncate(120);
                    }
                    if ui.small_button("Delete").clicked() {
                        remove = Some(i);
                    }
                })
            });
        }
        if let Some(i) = remove {
            o.notes.remove(i);
        }
        if o.notes.len() < 32 && ui.button("Add note").clicked() {
            o.notes.push(Note {
                at: [0., -20.],
                text: "NOTE".into(),
            });
        }
    });
}
