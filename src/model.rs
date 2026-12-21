//! Parametric part model. Sketch profiles on a plane become solids by extruding, revolving or
//! lofting; holes, patterns, mirrors, chamfers and fillets build on them; every feature adds to
//! or cuts from a named target body.

mod bodies;
mod extras;
pub use extras::{
    Cost, common_volume, decimated, estimate, hole_standard, screw_sizes, stack, thread_note,
};
mod mold;
pub use mold::mold;
mod brep;
pub use brep::FlatFace;
/// Flat faces of one body, or of every body.
pub fn face_list(part: &Part, target: Option<&str>) -> Vec<FlatFace> {
    part.iter()
        .filter(|(name, _)| target.is_none_or(|t| t == name.as_str()))
        .flat_map(|(_, s)| brep::flat_faces(s))
        .collect()
}
mod cam;
mod constraints;
mod design;
mod equations;
mod fea;
mod sections;
mod sheet;
pub use bodies::{OPS, Part};
pub use cam::{Job as CamJob, mill};
pub use equations::{Design, Snapshot};
pub use faces::{PlaneFace, plane_faces};
pub use fea::{
    FACES as STUDY_FACES, Outcome as StudyOutcome, Study, elastic, solve as study_solve,
};
pub use sheet::{developed, flat_dxf};
pub use weld::{cut_list, cut_list_csv};
pub mod curves;
mod cyl;
mod faces;
mod member;
mod meshbool;
pub use curves::{arc_segment, bulge_three, offset_polygon};
pub use cyl::{Cylinder, cylinder_axis, cylinders};
pub use member::{PROFILES, member_cut_csv, member_cut_list};
pub const MATERIALS: [(&str, f64); 10] = [
    ("Steel", 7.85),
    ("Stainless Steel", 7.75),
    ("Cast Iron", 7.2),
    ("Aluminum 6061", 2.70),
    ("Titanium", 4.43),
    ("Copper", 8.96),
    ("Brass", 8.5),
    ("Zinc", 7.14),
    ("ABS", 1.04),
    ("Nylon", 1.15),
];
mod weld;
use std::collections::HashMap;

use truck_meshalgo::prelude::*;
use truck_modeling::{
    Curve, Edge, Face, Matrix4, Point3, Rad, Shell, Solid, Surface, Vector3 as V3, Wire, builder,
};

// ponytail: fixed boolean tolerance, tuned for parts of roughly 1 mm to 1 m. Scale with the body if needed.
const TOL: f64 = 0.05;
/// How far a tool is lengthened to avoid faces that coincide with the body.
const PAD: f64 = 0.5;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Plane {
    Front,
    Top,
    Right,
}

impl Plane {
    pub const ALL: [Plane; 3] = [Plane::Front, Plane::Top, Plane::Right];
    pub fn label(self) -> &'static str {
        ["Front Plane", "Top Plane", "Right Plane"][self as usize]
    }
    /// Sketch axes (U, V) and the normal N = U x V. Z is up.
    pub fn axes(self) -> ([f64; 3], [f64; 3], [f64; 3]) {
        match self {
            Plane::Front => ([1., 0., 0.], [0., 0., 1.], [0., -1., 0.]),
            Plane::Top => ([1., 0., 0.], [0., 1., 0.], [0., 0., 1.]),
            Plane::Right => ([0., 1., 0.], [0., 0., 1.], [1., 0., 0.]),
        }
    }
}

#[derive(Clone, PartialEq, Debug)]
pub enum Shape {
    Rect {
        x: f64,
        y: f64,
        w: f64,
        h: f64,
    },
    Circle {
        x: f64,
        y: f64,
        r: f64,
    },
    Poly(Vec<[f64; 2]>),
    /// Straight slot between two centres.
    Slot {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        r: f64,
    },
    /// Regular polygon with `n` sides inscribed in radius `r`, turned by `rot` degrees.
    Ngon {
        x: f64,
        y: f64,
        r: f64,
        n: usize,
        rot: f64,
    },
    Ellipse {
        x: f64,
        y: f64,
        rx: f64,
        ry: f64,
    },
    /// Closed loop of lines and arcs: x, y and the bulge of the segment to the next
    /// point (tan of a quarter of the arc angle, positive counter-clockwise, 0 straight).
    Arcs(Vec<[f64; 3]>),
    /// Closed smooth curve through the points.
    Spline(Vec<[f64; 2]>),
    /// A reference centre line between two points: never part of the solid.
    Construction([f64; 2], [f64; 2]),
    /// An open chain of straight pieces: what is left of a profile after a trim. Reference only.
    Open(Vec<[f64; 2]>),
    /// An open smooth curve through the points. Reference only.
    OpenSpline(Vec<[f64; 2]>),
    /// A parabola (`a` is the focal distance) or one branch of a hyperbola (semi-axes `a` and
    /// `b`) about its vertex `x`, `y`, turned by `rot` degrees. `span` is the parameter on
    /// each side: the distance along the parabola, or the hyperbolic angle. Reference only.
    Conic {
        x: f64,
        y: f64,
        a: f64,
        b: f64,
        rot: f64,
        span: f64,
        hyper: bool,
    },
}

#[cfg(test)]
pub fn area_of(shape: &Shape) -> f64 {
    area(&shape.outline())
}

fn area(p: &[[f64; 2]]) -> f64 {
    (0..p.len())
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        * 0.5
}

fn inside(poly: &[[f64; 2]], p: [f64; 2]) -> bool {
    let mut hit = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
        {
            hit = !hit;
        }
    }
    hit
}

impl Shape {
    /// Counter-clockwise outline. Curves are sampled; only `Circle` stays a true circle in the solid.
    pub fn outline(&self) -> Vec<[f64; 2]> {
        use std::f64::consts::{PI, TAU};
        let mut p: Vec<[f64; 2]> = match self {
            Shape::Rect { x, y, w, h } => {
                let (x0, x1, y0, y1) = (x.min(x + w), x.max(x + w), y.min(y + h), y.max(y + h));
                vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
            }
            Shape::Circle { x, y, r } => (0..48)
                .map(|i| {
                    let t = i as f64 / 48. * TAU;
                    [x + r.abs() * t.cos(), y + r.abs() * t.sin()]
                })
                .collect(),
            Shape::Poly(p) => p.clone(),
            Shape::Arcs(v) => curves::arcs_outline(v),
            Shape::Spline(p) => curves::spline_outline(p),
            Shape::Construction(a, b) => vec![*a, *b],
            Shape::Open(p) => p.clone(),
            Shape::OpenSpline(p) => curves::open_spline_outline(p),
            Shape::Conic {
                x,
                y,
                a,
                b,
                rot,
                span,
                hyper,
            } => {
                let (s, c) = rot.to_radians().sin_cos();
                (0..=48)
                    .map(|i| {
                        let t = span.abs() * (i as f64 / 24. - 1.);
                        let (u, v) = if *hyper {
                            (a.abs() * t.cosh(), b.abs() * t.sinh())
                        } else {
                            (t, t * t / (4. * a.abs().max(1e-12)))
                        };
                        [x + u * c - v * s, y + u * s + v * c]
                    })
                    .collect()
            }
            Shape::Slot { x1, y1, x2, y2, r } => {
                let base = (y2 - y1).atan2(x2 - x1);
                let arc = |cx: f64, cy: f64, from: f64| {
                    (0..=12).map(move |i| {
                        let t = from + PI * i as f64 / 12.;
                        [cx + r.abs() * t.cos(), cy + r.abs() * t.sin()]
                    })
                };
                arc(*x2, *y2, base - PI / 2.)
                    .chain(arc(*x1, *y1, base + PI / 2.))
                    .collect()
            }
            Shape::Ngon { x, y, r, n, rot } => (0..(*n).clamp(3, 64))
                .map(|i| {
                    let t = rot.to_radians() + i as f64 / (*n).clamp(3, 64) as f64 * TAU;
                    [x + r.abs() * t.cos(), y + r.abs() * t.sin()]
                })
                .collect(),
            Shape::Ellipse { x, y, rx, ry } => (0..32)
                .map(|i| {
                    let t = i as f64 / 32. * TAU;
                    [x + rx.abs() * t.cos(), y + ry.abs() * t.sin()]
                })
                .collect(),
        };
        p.dedup();
        if !self.open() && area(&p) < 0. {
            p.reverse();
        }
        p
    }
    /// Reference geometry: drawn and used by trim and extend, never part of a solid.
    pub fn open(&self) -> bool {
        matches!(
            self,
            Shape::Construction(..) | Shape::Open(_) | Shape::OpenSpline(_) | Shape::Conic { .. }
        )
    }
    /// The straight pieces of the outline; a closed shape also has the piece that closes it.
    pub fn edges(&self) -> Vec<([f64; 2], [f64; 2])> {
        let o = self.outline();
        if self.open() {
            o.windows(2).map(|w| (w[0], w[1])).collect()
        } else {
            (0..o.len()).map(|k| (o[k], o[(k + 1) % o.len()])).collect()
        }
    }
    pub fn valid(&self) -> bool {
        match self {
            Shape::Construction(a, b) => return a != b && a.iter().chain(b).all(|x| x.is_finite()),
            Shape::Open(p) | Shape::OpenSpline(p) => {
                return (2..=2000).contains(&p.len())
                    && p.iter().flatten().all(|x| x.is_finite())
                    && p.windows(2).any(|w| w[0] != w[1]);
            }
            Shape::Conic {
                x,
                y,
                a,
                b,
                rot,
                span,
                ..
            } => {
                return [x, y, a, b, rot, span].iter().all(|v| v.is_finite())
                    && *a > 0.
                    && *b > 0.
                    && *span > 0.;
            }
            _ => {}
        }
        let fine = match self {
            Shape::Arcs(v) => {
                (2..=2000).contains(&v.len())
                    && v.iter()
                        .all(|q| q.iter().all(|x| x.is_finite()) && q[2].abs() <= 20.)
            }
            Shape::Spline(p) => (3..=500).contains(&p.len()),
            Shape::Construction(a, b) => a != b && a.iter().chain(b).all(|x| x.is_finite()),
            _ => true,
        };
        fine && area(&self.outline()).abs() > 1e-9
    }
    pub fn name(&self) -> &'static str {
        match self {
            Shape::Rect { .. } => "Rectangle",
            Shape::Circle { .. } => "Circle",
            Shape::Poly(_) => "Lines",
            Shape::Arcs(_) => "Lines and arcs",
            Shape::Spline(_) => "Spline",
            Shape::Construction(..) => "Centre line",
            Shape::Open(_) => "Trimmed line",
            Shape::OpenSpline(_) => "Open spline",
            Shape::Conic { hyper: true, .. } => "Hyperbola",
            Shape::Conic { .. } => "Parabola",
            Shape::Slot { .. } => "Slot",
            Shape::Ngon { .. } => "Polygon",
            Shape::Ellipse { .. } => "Ellipse",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Extrude,
    Revolve,
    /// Profile to a scaled, shifted copy of itself: tapers, cones and pyramids.
    Loft,
    Hole,
    Chamfer,
    Fillet,
    LinearPattern,
    CircularPattern,
    Mirror,
    Scale,
    MoveBody,
    Sweep,
    Shell,
    Draft,
    TablePattern,
    CurvePattern,
    FillPattern,
    Body,
    /// Base flange: `locations` is the open profile (u, v, 0); `amount` the width;
    /// `p` = thickness, inside bend radius, K-factor, flattened (0/1), flip side (0/1).
    SheetMetal,
    /// Weldment cut list: `other` names the section profile. No geometry change.
    Weld,
    /// Sheet-metal edge flange: `source` names the base flange, `amount` the height,
    /// `p[1]` the bend angle. `p[0..1]` inherits thickness and radius from the base.
    EdgeFlange,
    /// Rib: `locations` is a two-point line in the sketch, `amount` the wall
    /// thickness along the sketch normal, `p[0]` the depth in the sketch plane.
    Rib,
    /// Structural member: `locations` are path nodes; `p` = profile (0 rectangular
    /// tube, 1 round tube, 2 flat bar, 3 round bar), width, height, wall, closed, roll.
    Member,
    /// Dome: a spherical cap revolved on the target body top face. `p[0]` is height.
    Dome,
    /// Sketch-driven pattern: repeats `source` at the vertices of the sketch feature in `other`.
    SketchPattern,
    /// Variable pattern: scaled copies of `source` at the offsets in `locations`; `p[0]` is the scale.
    VariablePattern,
    /// Move the flat face at `locations[0]` along its normal by `amount`.
    MoveFace,
    /// New body `other` from the flat face at `locations[0]`, `amount` thick.
    Thicken,
    /// Merge coplanar faces and collinear edges of a flat-faced body.
    Heal,
    /// Bodies of the part or mesh file in `source`, moved by `p[0..3]`: a derived part.
    InsertPart,
}

impl Kind {
    pub const ALL: [Kind; 30] = [
        Kind::Extrude,
        Kind::Revolve,
        Kind::Loft,
        Kind::Hole,
        Kind::Chamfer,
        Kind::Fillet,
        Kind::LinearPattern,
        Kind::CircularPattern,
        Kind::Mirror,
        Kind::Scale,
        Kind::MoveBody,
        Kind::Sweep,
        Kind::Shell,
        Kind::Draft,
        Kind::TablePattern,
        Kind::CurvePattern,
        Kind::FillPattern,
        Kind::Body,
        Kind::SheetMetal,
        Kind::Weld,
        Kind::EdgeFlange,
        Kind::Rib,
        Kind::Member,
        Kind::Dome,
        Kind::SketchPattern,
        Kind::MoveFace,
        Kind::Thicken,
        Kind::Heal,
        Kind::InsertPart,
        Kind::VariablePattern,
    ];
    fn key(self) -> &'static str {
        [
            "extrude",
            "revolve",
            "loft",
            "hole",
            "chamfer",
            "fillet",
            "lpattern",
            "cpattern",
            "mirror",
            "scale",
            "move",
            "sweep",
            "shell",
            "draft",
            "table",
            "curve",
            "fill",
            "body",
            "sheet",
            "weld",
            "edge_flange",
            "rib",
            "member",
            "dome",
            "sketch_pattern",
            "move_face",
            "thicken",
            "heal",
            "insert_part",
            "variable_pattern",
        ][self as usize]
    }
    /// Has a sketch the user draws.
    pub fn sketched(self) -> bool {
        matches!(
            self,
            Kind::Extrude | Kind::Revolve | Kind::Loft | Kind::Sweep
        )
    }
    /// Can start a body without an earlier feature.
    pub fn base(self) -> bool {
        self.sketched() || matches!(self, Kind::SheetMetal | Kind::Member | Kind::InsertPart)
    }
    /// Repeats an earlier feature.
    pub fn repeats(self) -> bool {
        matches!(
            self,
            Kind::LinearPattern
                | Kind::CircularPattern
                | Kind::Mirror
                | Kind::TablePattern
                | Kind::CurvePattern
                | Kind::FillPattern
                | Kind::SketchPattern
                | Kind::VariablePattern
        )
    }
}

/// One step of the part. `p` holds the numbers that only some kinds use:
/// - Loft: end scale, end shift U, end shift V
/// - Hole: centre U, centre V, diameter, type (0 simple, 1 counterbore, 2 countersink), head diameter, counterbore depth
/// - LinearPattern: spacing X, Y, Z
/// - CircularPattern: axis point X, Y, Z, axis (0 X, 1 Y, 2 Z), total angle
/// - Scale: factor
/// - MoveBody: shift X, Y, Z, rotation axis (0 X, 1 Y, 2 Z), rotation angle
#[derive(Clone, PartialEq, Debug)]
pub struct Feature {
    pub name: String,
    pub kind: Kind,
    /// Remove material instead of adding it.
    pub cut: bool,
    pub plane: Plane,
    /// Distance of the sketch plane from the origin, along the plane normal.
    pub offset: f64,
    pub shapes: Vec<Shape>,
    pub relations: String,
    pub target: String,
    pub new_body: bool,
    pub operation: String,
    pub other: String,
    pub locations: Vec<[f64; 3]>,
    /// Depth or height in mm, revolve angle in degrees, chamfer distance or fillet radius.
    pub amount: f64,
    /// Extrude against the plane normal.
    pub reverse: bool,
    /// Extrude equally to both sides of the sketch.
    pub mid: bool,
    /// Revolve about the sketch's vertical axis instead of the horizontal one.
    pub axis_v: bool,
    pub suppressed: bool,
    pub p: [f64; 6],
    /// Number of instances in a pattern, the original included.
    pub count: usize,
    /// Name of the feature a pattern or mirror repeats.
    pub source: String,
    /// End points of the edges a chamfer or fillet works on.
    pub edges: Vec<[[f64; 3]; 2]>,
}

impl Feature {
    pub fn new(kind: Kind, cut: bool, number: usize) -> Self {
        let (amount, p) = match kind {
            Kind::Sweep => (10., [1., 5., 0., 0., 0., 0.]),
            Kind::Draft | Kind::Shell => (2., [0.; 6]),
            Kind::Extrude => (10., [0.; 6]),
            Kind::SheetMetal => (20., [2., 3., 0.44, 0., 0., 0.]),
            Kind::Weld => (0., [0.; 6]),
            Kind::EdgeFlange => (15., [0., 90., 0., 0., 0., 0.]),
            Kind::Rib => (5., [10., 0., 0., 0., 0., 0.]),
            Kind::Member => (0., [0., 40., 40., 3., 0., 0.]),
            Kind::Dome => (0., [5., 0., 0., 0., 0., 0.]),
            Kind::SketchPattern | Kind::Heal | Kind::InsertPart | Kind::VariablePattern => {
                (0., [0.; 6])
            }
            Kind::MoveFace => (5., [0.; 6]),
            Kind::Thicken => (2., [0.; 6]),
            Kind::Revolve => (360., [0.; 6]),
            Kind::Loft => (10., [0.5, 0., 0., 0., 0., 0.]),
            Kind::Hole => (10., [0., 0., 6., 0., 11., 4.]),
            Kind::Chamfer | Kind::Fillet => (2., [0.; 6]),
            Kind::TablePattern | Kind::CurvePattern => (0., [0.; 6]),
            Kind::FillPattern => (0., [40., 20., 20., 20., 0., 0.]),
            Kind::LinearPattern => (0., [20., 0., 0., 0., 0., 0.]),
            Kind::CircularPattern => (0., [0., 0., 0., 2., 360., 0.]),
            Kind::Scale => (0., [2., 0., 0., 0., 0., 0.]),
            Kind::Body | Kind::Mirror | Kind::MoveBody => (0., [0.; 6]),
        };
        let mut f = Feature {
            name: String::new(),
            kind,
            cut: cut || kind == Kind::Hole,
            plane: Plane::Front,
            offset: 0.,
            shapes: vec![],
            relations: String::new(),
            target: "Main".into(),
            new_body: false,
            operation: "union".into(),
            other: String::new(),
            locations: vec![],
            amount,
            reverse: false,
            mid: kind == Kind::Rib,
            axis_v: true,
            suppressed: false,
            p,
            count: 3,
            source: String::new(),
            edges: vec![],
        };
        f.name = format!("{}{number}", f.label());
        f
    }
    pub fn label(&self) -> &'static str {
        match (self.kind, self.cut) {
            (Kind::Sweep, false) => "Sweep",
            (Kind::Sweep, true) => "Cut-Sweep",
            (Kind::Shell, _) => "Shell",
            (Kind::SheetMetal, _) => "Base-Flange",
            (Kind::Weld, _) => "Cut-List",
            (Kind::EdgeFlange, _) => "Edge-Flange",
            (Kind::Rib, _) => "Rib",
            (Kind::Member, _) => "Member",
            (Kind::Dome, _) => "Dome",
            (Kind::SketchPattern, _) => "SketchPattern",
            (Kind::MoveFace, _) => "MoveFace",
            (Kind::Thicken, _) => "Thicken",
            (Kind::Heal, _) => "Heal",
            (Kind::InsertPart, _) => "InsertPart",
            (Kind::VariablePattern, _) => "VariablePattern",
            (Kind::Draft, _) => "Draft",
            (Kind::Extrude, false) => "Boss-Extrude",
            (Kind::Extrude, true) => "Cut-Extrude",
            (Kind::Revolve, false) => "Revolve",
            (Kind::Revolve, true) => "Cut-Revolve",
            (Kind::Loft, false) => "Loft",
            (Kind::Loft, true) => "Cut-Loft",
            (Kind::Hole, _) => "Hole",
            (Kind::Chamfer, _) => "Chamfer",
            (Kind::Fillet, _) => "Fillet",
            (Kind::TablePattern, _) => "TablePattern",
            (Kind::CurvePattern, _) => "CurvePattern",
            (Kind::FillPattern, _) => "FillPattern",
            (Kind::LinearPattern, _) => "LPattern",
            (Kind::CircularPattern, _) => "CirPattern",
            (Kind::Mirror, _) => "Mirror",
            (Kind::Body, _) => "Body",
            (Kind::Scale, _) => "Scale",
            (Kind::MoveBody, _) => "Body-Move",
        }
    }
    /// Rectangle corners (u, v) for a rib: the drawn line offset by the depth,
    /// perpendicular to it in the sketch plane.
    pub fn rib_outline(&self) -> Result<Vec<[f64; 2]>, String> {
        if self.kind != Kind::Rib {
            return Err("Expected a rib.".into());
        }
        if self.locations.len() != 2 {
            return Err("A rib needs exactly two profile points.".into());
        }
        let [p0, p1] = [self.locations[0], self.locations[1]];
        let depth = self.p[0];
        let thickness = self.amount;
        if !(depth.is_finite() && depth > 0.) || !(thickness.is_finite() && thickness > 0.) {
            return Err("Rib needs a positive depth and wall thickness.".into());
        }
        let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let len = dx.hypot(dy);
        if len < 1e-6 {
            return Err("The rib line has no length.".into());
        }
        let side = if self.p[4] != 0. { -1. } else { 1. };
        let perp = [-dy / len * side, dx / len * side];
        Ok(vec![
            [p0[0], p0[1]],
            [p1[0], p1[1]],
            [p1[0] + perp[0] * depth, p1[1] + perp[1] * depth],
            [p0[0] + perp[0] * depth, p0[1] + perp[1] * depth],
        ])
    }
    /// Plane offsets where an extrusion or loft starts and ends.
    pub fn span(&self) -> (f64, f64) {
        let d = self.amount.abs();
        if self.mid && matches!(self.kind, Kind::Extrude | Kind::SheetMetal) {
            (self.offset - d / 2., self.offset + d / 2.)
        } else if self.reverse {
            (self.offset - d, self.offset)
        } else {
            (self.offset, self.offset + d)
        }
    }
    /// A sketch point in model space, on the plane at `offset`.
    pub fn point(&self, offset: f64, p: [f64; 2]) -> [f64; 3] {
        let (u, v, n) = self.plane.axes();
        std::array::from_fn(|i| u[i] * p[0] + v[i] * p[1] + n[i] * offset)
    }
}

fn v3(a: [f64; 3]) -> V3 {
    V3::new(a[0], a[1], a[2])
}
fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}
fn unit(i: f64) -> V3 {
    [V3::unit_x(), V3::unit_y(), V3::unit_z()][(i.round() as usize).min(2)]
}

/// Closed wire through points in space.
fn polygon(points: &[Point3]) -> Wire {
    let vs: Vec<_> = points.iter().map(|p| builder::vertex(*p)).collect();
    let edges: Vec<Edge> = (0..vs.len())
        .map(|i| builder::line(&vs[i], &vs[(i + 1) % vs.len()]))
        .collect();
    edges.into()
}

fn wire(f: &Feature, offset: f64, shape: &Shape, map: &dyn Fn([f64; 2]) -> [f64; 2]) -> Wire {
    let pt = |p: [f64; 2]| p3(f.point(offset, map(p)));
    match shape {
        Shape::Circle { x, y, r } => {
            let rim = builder::vertex(pt([x + r.abs(), *y]));
            let centre = pt([*x, *y]);
            // The map may scale the circle; the rim point carries the new radius.
            builder::rsweep(&rim, centre, v3(f.plane.axes().2), Rad(7.0))
        }
        _ => {
            let arcs = match shape {
                Shape::Arcs(v) => Some(curves::arcs_ccw(v)),
                Shape::Slot { x1, y1, x2, y2, r } => curves::slot_arcs(*x1, *y1, *x2, *y2, *r),
                _ => None,
            };
            if let Some(v) = arcs {
                // True arcs: the swept faces are cylinders, not facets.
                let n = v.len();
                let vs: Vec<_> = v
                    .iter()
                    .map(|q| builder::vertex(pt([q[0], q[1]])))
                    .collect();
                let edges: Vec<Edge> = (0..n)
                    .map(|i| {
                        let j = (i + 1) % n;
                        if v[i][2].abs() < 1e-9 {
                            builder::line(&vs[i], &vs[j])
                        } else {
                            let mid =
                                curves::arc_mid([v[i][0], v[i][1]], [v[j][0], v[j][1]], v[i][2]);
                            builder::circle_arc(&vs[i], &vs[j], pt(mid))
                        }
                    })
                    .collect();
                return edges.into();
            }
            if let Shape::Spline(p) = shape {
                let p = curves::spline_ccw(p);
                let n = p.len();
                let vs: Vec<_> = p.iter().map(|q| builder::vertex(pt(*q))).collect();
                let edges: Vec<Edge> = (0..n)
                    .map(|i| {
                        let (c1, c2) = curves::spline_ctrl(&p, i);
                        builder::bezier(&vs[i], &vs[(i + 1) % n], vec![pt(c1), pt(c2)])
                    })
                    .collect();
                return edges.into();
            }
            polygon(&shape.outline().iter().map(|p| pt(*p)).collect::<Vec<_>>())
        }
    }
}

/// One face per outer profile; profiles drawn inside another become holes in it.
fn faces(f: &Feature, offset: f64) -> Result<Vec<Face>, String> {
    let shapes: Vec<&Shape> = f.shapes.iter().filter(|s| s.valid() && !s.open()).collect();
    if shapes.is_empty() {
        return Err("The sketch has no closed profile.".into());
    }
    let outlines: Vec<_> = shapes.iter().map(|s| s.outline()).collect();
    // ponytail: one nesting level. A profile inside a hole is ignored; add recursion for islands.
    let parent = |i: usize| {
        (0..shapes.len()).find(|&j| {
            j != i
                && area(&outlines[j]) > area(&outlines[i])
                && inside(&outlines[j], outlines[i][0])
        })
    };
    let same = |p: [f64; 2]| p;
    let mut out = vec![];
    for i in (0..shapes.len()).filter(|&i| parent(i).is_none()) {
        let mut wires = vec![wire(f, offset, shapes[i], &same)];
        for j in (0..shapes.len()).filter(|&j| parent(j) == Some(i)) {
            wires.push(wire(f, offset, shapes[j], &same).inverse());
        }
        out.push(
            builder::try_attach_plane(&wires)
                .map_err(|e| format!("The sketch profile is not usable: {e}"))?,
        );
    }
    Ok(out)
}

/// Make the solid face outward, whichever way it was swept.
/// An axis-aligned block between two corners.
pub(crate) fn cube(lo: [f64; 3], hi: [f64; 3]) -> Result<Solid, String> {
    if (0..3).any(|a| hi[a] <= lo[a]) {
        return Err("The block must be larger than zero.".into());
    }
    let s = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    let points = [
        lo,
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
    ];
    let wire = polygon(&points.iter().map(|p| p3(*p)).collect::<Vec<_>>());
    let face = builder::try_attach_plane(&[wire]).map_err(|e| e.to_string())?;
    outward(builder::tsweep(&face, v3([0., 0., s[2]])))
}

pub(crate) fn scale_about(solid: &Solid, factor: f64) -> Solid {
    builder::scaled(
        solid,
        Point3::new(0., 0., 0.),
        V3::new(factor, factor, factor),
    )
}

fn outward(mut solid: Solid) -> Result<Solid, String> {
    let volume = solid_mesh(&solid).volume();
    if volume.abs() < 1e-9 {
        return Err("The profile produces no volume.".into());
    }
    if volume < 0. {
        solid.not();
    }
    Ok(solid)
}

/// Solid between a profile and its scaled, shifted copy.
fn loft(f: &Feature, shape: &Shape, start: f64, end: f64) -> Result<Solid, String> {
    let outline = shape.outline();
    let n = outline.len() as f64;
    let centre = outline
        .iter()
        .fold([0., 0.], |c, p| [c[0] + p[0] / n, c[1] + p[1] / n]);
    let (scale, shift) = (f.p[0], [f.p[1], f.p[2]]);
    if scale < 0.02 {
        return Err("The end scale must be at least 0.02.".into());
    }
    let far = move |p: [f64; 2]| {
        [
            centre[0] + (p[0] - centre[0]) * scale + shift[0],
            centre[1] + (p[1] - centre[1]) * scale + shift[1],
        ]
    };
    let t = (start - f.offset) / (end - f.offset);
    let near = |p: [f64; 2]| {
        let q = far(p);
        [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]
    };
    ruled(wire(f, start, shape, &near), wire(f, end, shape, &far))
}

/// Solid between two closed wires with the same number of edges, capped flat at both ends.
fn ruled(bottom: Wire, top: Wire) -> Result<Solid, String> {
    close_sections(&[bottom, top])
}
fn close_sections(wires: &[Wire]) -> Result<Solid, String> {
    if wires.len() < 2 {
        return Err("At least two sections are needed.".into());
    }
    let mut sides = Shell::new();
    for pair in wires.windows(2) {
        let faces = builder::try_wire_homotopy(&pair[0], &pair[1])
            .map_err(|e| format!("Could not connect the profiles: {e}"))?;
        sides.extend(faces);
    }
    let (bottom, top) = (&wires[0], wires.last().unwrap());
    let cap = |w: &Wire| {
        builder::try_attach_plane(std::slice::from_ref(w))
            .map_err(|e| format!("The loft could not be closed: {e}"))
    };
    let (a, b) = (cap(bottom)?, cap(top)?);
    // Which caps must be flipped to match the sides depends on the sweep; try the combinations.
    for (flip_a, flip_b) in [(true, false), (false, true), (false, false), (true, true)] {
        let mut shell: Shell = sides.clone();
        shell.push(if flip_a { a.inverse() } else { a.clone() });
        shell.push(if flip_b { b.inverse() } else { b.clone() });
        if let Ok(solid) = Solid::try_new(vec![shell]) {
            return outward(solid);
        }
    }
    Err("The loft does not close into a solid.".into())
}

fn cylinder(base: Point3, dir: V3, u: V3, radius: f64, length: f64) -> Result<Solid, String> {
    let rim = builder::vertex(base + u * radius);
    let circle: Wire = builder::rsweep(&rim, base, dir, Rad(7.0));
    let disk = builder::try_attach_plane(&[circle]).map_err(|e| e.to_string())?;
    outward(builder::tsweep(&disk, dir * length))
}

fn hole(f: &Feature, pad: (f64, f64)) -> Result<Vec<Solid>, String> {
    let (u, w, n) = f.plane.axes();
    let (u, w, n) = (v3(u), v3(w), v3(n));
    let dir = if f.reverse { n } else { -n };
    let top = p3(f.point(f.offset, [f.p[0], f.p[1]]));
    let (r, head, depth) = (f.p[2] / 2., f.p[4] / 2., f.amount.abs());
    if r <= 0. || depth <= 0. {
        return Err("The hole needs a diameter and a depth.".into());
    }
    match f.p[3] {
        0. | 3. => {}
        1. | 4. if head > r && f.p[5] > 0. && f.p[5] < depth => {}
        2. if head > r && head - r < depth => {}
        _ => return Err(
            "Head diameter must exceed drill diameter and the head must fit within the hole depth."
                .into(),
        ),
    }
    // Holes start on a face, so every tool begins a little outside it.
    let lead = PAD + pad.0;
    let start = top - dir * lead;
    // The head is cut first and the drill last; the other order fails in the boolean kernel.
    let mut out = vec![];
    match f.p[3].round() as i32 {
        1 if head > r && f.p[5] > 0. => out.push(cylinder(start, dir, w, head, f.p[5] + lead)?),
        // A far-side counterbore: a bore of `head` diameter that ends at the bottom of the
        // hole and reaches back `p[5]` from it, for a through hole stepped from its far face.
        4 if head > r && f.p[5] > 0. => out.push(cylinder(
            top + dir * (depth - f.p[5]),
            dir,
            w,
            head,
            f.p[5] + pad.1,
        )?),
        2 if head > r => {
            // A 90 degree cone, as a solid frustum from above the face down into the drilled hole.
            let circle = |radius: f64, z: f64| -> Wire {
                let centre = top + dir * z;
                builder::rsweep(&builder::vertex(centre + w * radius), centre, dir, Rad(7.0))
            };
            out.push(ruled(
                circle(head + lead, -lead),
                circle(r / 2., head - r / 2.),
            )?);
        }
        _ => {}
    }
    out.push(cylinder(start, dir, u, r, depth + lead + pad.1)?);
    Ok(out)
}

/// Solids a feature adds or removes. `pad` lengthens extrusions at the start and end.
fn tools(f: &Feature, pad: (f64, f64), all: &[Feature]) -> Result<Vec<Solid>, String> {
    if f.kind == Kind::SheetMetal {
        let mut g = f.clone();
        g.kind = Kind::Extrude;
        g.cut = false;
        g.shapes = vec![Shape::Poly(f.flat()?.outline)];
        return tools(&g, pad, all);
    }
    if f.kind == Kind::Rib {
        let mut g = f.clone();
        g.kind = Kind::Extrude;
        g.cut = false;
        g.shapes = vec![Shape::Poly(f.rib_outline()?)];
        g.amount = f.amount;
        return tools(&g, pad, all);
    }
    if f.has_sections() {
        return Ok(vec![f.section_solid()?]);
    }
    let (u, v, n) = f.plane.axes();
    match f.kind {
        Kind::Sweep => {
            let delta = v3(u) * f.p[1]
                + v3(v) * f.p[2]
                + v3(n) * (if f.reverse { -1. } else { 1. }) * f.amount;
            if f.amount <= 0. {
                return Err("Sweep height must be positive.".into());
            }
            faces(f, f.offset)?
                .iter()
                .map(|face| outward(builder::tsweep(face, delta)))
                .collect()
        }
        Kind::Extrude | Kind::Revolve | Kind::Loft => {
            if f.amount.abs() < 1e-9 {
                return Err("The depth or angle is zero.".into());
            }
            let (start, end) = f.span();
            let (start, end) = (start - pad.0, end + pad.1);
            if f.kind == Kind::Loft {
                let shapes: Vec<&Shape> = f.shapes.iter().filter(|s| s.valid()).collect();
                if shapes.is_empty() {
                    return Err("The sketch has no closed profile.".into());
                }
                if shapes.len() != 1 {
                    return Err("Loft requires a single closed profile.".into());
                }
                let (start, end) = if f.reverse {
                    (end, start)
                } else {
                    (start, end)
                };
                return shapes.into_iter().map(|s| loft(f, s, start, end)).collect();
            }
            let mut out = vec![];
            for face in faces(
                f,
                if f.kind == Kind::Extrude {
                    start
                } else {
                    f.offset
                },
            )? {
                out.push(outward(match f.kind {
                    Kind::Extrude => builder::tsweep(&face, v3(n) * (end - start)),
                    _ => {
                        let angle = if f.amount.abs() >= 360. {
                            Rad(7.0)
                        } else {
                            Rad(f.amount.abs().to_radians())
                        };
                        builder::rsweep(
                            &face,
                            p3(f.point(f.offset, [0., 0.])),
                            v3(if f.axis_v { v } else { u }),
                            angle,
                        )
                    }
                })?);
            }
            Ok(out)
        }
        Kind::Hole => hole(f, pad),
        Kind::VariablePattern => {
            let base = tools(source(f, all)?, pad, all)?;
            let scale = f.p[0];
            if !scale.is_finite() || scale <= 0. {
                return Err("The scale factor must be positive.".into());
            }
            let mut out = vec![];
            for delta in f.translations()? {
                for s in &base {
                    let s = if scale == 1. {
                        s.clone()
                    } else {
                        builder::scaled(s, Point3::new(0., 0., 0.), V3::new(scale, scale, scale))
                    };
                    out.push(builder::translated(&s, v3(delta)));
                }
            }
            return Ok(out);
        }
        Kind::SketchPattern => {
            let sketch = all
                .iter()
                .find(|g| g.name == f.other)
                .ok_or("Choose a sketch feature whose vertices give the pattern positions.")?;
            let points: Vec<[f64; 2]> = sketch
                .shapes
                .iter()
                .filter(|s| !s.open())
                .flat_map(Shape::outline)
                .collect();
            if points.is_empty() || points.len() > 10000 {
                return Err("The sketch has no usable points.".into());
            }
            let seed = source(f, all)?;
            let base = tools(seed, pad, all)?;
            // The seed solid is at its own place; each sketch point is an absolute
            // target, so the copy offset is the point minus the seed's origin.
            let seed_origin = if seed.kind == Kind::Hole {
                seed.point(seed.offset, [seed.p[0], seed.p[1]])
            } else {
                seed.point(seed.offset, [0., 0.])
            };
            let mut out = vec![];
            for p in points {
                let target = sketch.point(sketch.offset, p);
                let offset = [
                    target[0] - seed_origin[0],
                    target[1] - seed_origin[1],
                    target[2] - seed_origin[2],
                ];
                out.extend(base.iter().map(|s| builder::translated(s, v3(offset))));
            }
            return Ok(out);
        }
        Kind::LinearPattern
        | Kind::CircularPattern
        | Kind::Mirror
        | Kind::TablePattern
        | Kind::CurvePattern
        | Kind::FillPattern => {
            let base = tools(source(f, all)?, pad, all)?;
            let mut out = vec![];
            match f.kind {
                Kind::LinearPattern
                | Kind::CurvePattern
                | Kind::TablePattern
                | Kind::FillPattern => {
                    for delta in f.translations()? {
                        out.extend(base.iter().map(|s| builder::translated(s, v3(delta))));
                    }
                }
                Kind::CircularPattern => {
                    let count = f.count.clamp(2, 200);
                    let total = f.p[4].clamp(-360., 360.);
                    let step = if total.abs() >= 360. {
                        total / count as f64
                    } else {
                        total / (count - 1) as f64
                    };
                    for i in 1..count {
                        let angle = Rad((step * i as f64).to_radians());
                        out.extend(base.iter().map(|s| {
                            builder::rotated(
                                s,
                                Point3::new(f.p[0], f.p[1], f.p[2]),
                                unit(f.p[3]),
                                angle,
                            )
                        }));
                    }
                }
                _ => {
                    // Reflect through the plane: x' = x - 2 (n.x - offset) n
                    let (n, d) = (v3(n), f.offset);
                    let m = Matrix4::new(
                        1. - 2. * n.x * n.x,
                        -2. * n.y * n.x,
                        -2. * n.z * n.x,
                        0.,
                        -2. * n.x * n.y,
                        1. - 2. * n.y * n.y,
                        -2. * n.z * n.y,
                        0.,
                        -2. * n.x * n.z,
                        -2. * n.y * n.z,
                        1. - 2. * n.z * n.z,
                        0.,
                        2. * d * n.x,
                        2. * d * n.y,
                        2. * d * n.z,
                        1.,
                    );
                    for s in &base {
                        out.push(outward(builder::transformed(s, m))?);
                    }
                }
            }
            Ok(out)
        }
        _ => Err("This feature has no tool solid.".into()),
    }
}

/// The earlier feature a pattern or mirror repeats.
fn source<'a>(f: &Feature, all: &'a [Feature]) -> Result<&'a Feature, String> {
    all.iter()
        .take_while(|g| g.name != f.name)
        .find(|g| g.name == f.source && (g.kind.sketched() || g.kind == Kind::Hole))
        .ok_or_else(|| {
            "Pick an earlier extrude, revolve, loft or hole feature to repeat.".to_string()
        })
}

/// A straight edge between two flat faces, with the faces' outward normals.
struct FlatEdge {
    ends: [Point3; 2],
    normals: Vec<V3>,
}

fn flat_edges(body: &Solid) -> Vec<FlatEdge> {
    let mut found: HashMap<_, FlatEdge> = HashMap::new();
    for shell in body.boundaries() {
        for face in shell.face_iter() {
            if !matches!(face.surface(), Surface::Plane(_)) {
                continue;
            }
            // Newell normal of the largest boundary loop; loops run counter-clockwise seen from outside.
            let mut normal = V3::new(0., 0., 0.);
            for wire in face.boundaries() {
                let pts: Vec<Point3> = wire.edge_iter().map(|e| e.front().point()).collect();
                let mut n = V3::new(0., 0., 0.);
                for i in 0..pts.len() {
                    let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                    n += V3::new(
                        (a.y - b.y) * (a.z + b.z),
                        (a.z - b.z) * (a.x + b.x),
                        (a.x - b.x) * (a.y + b.y),
                    );
                }
                if n.magnitude() > normal.magnitude() {
                    normal = n;
                }
            }
            if normal.magnitude() < 1e-9 {
                continue;
            }
            let normal = normal.normalize();
            for wire in face.boundaries() {
                for edge in wire.edge_iter() {
                    if !matches!(edge.curve(), Curve::Line(_)) {
                        continue;
                    }
                    let entry = found.entry(edge.id()).or_insert_with(|| FlatEdge {
                        ends: [edge.front().point(), edge.back().point()],
                        normals: vec![],
                    });
                    entry.normals.push(normal);
                }
            }
        }
    }
    // Sort by endpoints so edge ids from edges_list stay stable across calls
    // (HashMap iteration order is not deterministic, and ids are resolved by index).
    let mut edges: Vec<FlatEdge> = found
        .into_values()
        .filter(|e| e.normals.len() == 2 && e.normals[0].cross(e.normals[1]).magnitude() > 1e-6)
        .collect();
    edges.sort_by(|a, b| {
        let key = |e: &FlatEdge| {
            let (p, q) = (e.ends[0], e.ends[1]);
            let (lo, hi) = if p.x < q.x
                || (p.x == q.x && p.y < q.y)
                || (p.x == q.x && p.y == q.y && p.z < q.z)
            {
                (p, q)
            } else {
                (q, p)
            };
            (lo.x, lo.y, lo.z, hi.x, hi.y, hi.z)
        };
        let (ka, kb) = (key(a), key(b));
        ka.partial_cmp(&kb).unwrap_or(std::cmp::Ordering::Equal)
    });
    edges
}

/// End points of the edges a chamfer or fillet can take.
pub fn straight_edges(body: &Part) -> Vec<[[f64; 3]; 2]> {
    body.values()
        .flat_map(|solid| flat_edges(solid))
        .map(|e| e.ends.map(|p| [p.x, p.y, p.z]))
        .collect()
}

/// Prisms that cut a chamfer or a faceted fillet along the chosen edges.
fn dome(f: &Feature, body: &Solid) -> Result<Vec<Solid>, String> {
    let (lo, hi) = solid_mesh(body).bounds().ok_or("There is no body yet.")?;
    let h = f.p[0];
    if h <= 0. {
        return Err("Dome height must be positive.".into());
    }
    let (cx, cy, top) = ((lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2., hi[2]);
    let r = (hi[0] - lo[0]).min(hi[1] - lo[1]) / 2.;
    if r < 1e-6 || h > r * 4. {
        return Err("The dome height is unreasonable for this face.".into());
    }
    let cap_r = (r * r + h * h) / (2. * h);
    let centre = [0., h - cap_r];
    let (a0, a1) = (
        (0. - centre[1]).atan2(r - centre[0]),
        (h - centre[1]).atan2(0. - centre[0]),
    );
    let sweep = a1 - a0;
    if sweep.abs() < 1e-3 {
        return Err("The dome is too shallow.".into());
    }
    let steps = 24;
    let mut profile: Vec<Point3> = (0..=steps)
        .map(|i| {
            let s = i as f64 / steps as f64;
            let ang = a0 + sweep * s;
            Point3::new(
                centre[0] + cap_r * ang.cos(),
                0.,
                centre[1] + cap_r * ang.sin(),
            )
        })
        .collect();
    profile.push(Point3::new(0., 0., 0.));
    let ring = polygon(&profile);
    let face = builder::try_attach_plane(&[ring]).map_err(|e| e.to_string())?;
    let cap = outward(builder::rsweep(
        &face,
        Point3::new(0., 0., 0.),
        v3([0., 0., 1.]),
        Rad(std::f64::consts::TAU),
    ))?;
    Ok(vec![builder::translated(&cap, v3([cx, cy, top]))])
}
// A tangent cut on a right prism has a constant section. Trim the cap
// before sweeping, avoiding an ill-conditioned surface/surface intersection.
fn prism_round(body: &Solid, f: &Feature) -> Result<Option<Solid>, String> {
    if f.edges.is_empty() || !meshbool::planar(body) || body.boundaries().len() != 1 {
        return Ok(None);
    }
    let [a, b] = f.edges[0].map(p3);
    let delta = b - a;
    let radius = f.amount.abs();
    if delta.magnitude() < 1e-6 || radius < 1e-6 {
        return Err("Invalid fillet size or edge.".into());
    }
    let axis = delta.normalize();
    let sh = &body.boundaries()[0];
    let near = |p: Point3, q: Point3| (p - q).magnitude() < 1e-7;
    let Some(cap) = sh.face_iter().find(|face| {
        face.boundaries()
            .iter()
            .flat_map(|w| w.edge_iter())
            .all(|e| (e.front().point() - a).dot(axis).abs() < 1e-7)
    }) else {
        return Ok(None);
    };
    let loops = cap.boundaries();
    if loops.len() != 1 {
        return Ok(None);
    }
    let pts: Vec<_> = loops[0].edge_iter().map(|e| e.front().point()).collect();
    let n = pts.len();
    if sh.len() != n + 2 {
        return Ok(None);
    }
    let lines = flat_edges(body);
    let matches =
        |p, q, [u, v]: [Point3; 2]| (near(p, u) && near(q, v)) || (near(p, v) && near(q, u));
    if lines.len() != 3 * n
        || pts
            .iter()
            .any(|&p| !lines.iter().any(|e| matches(p, p + delta, e.ends)))
    {
        return Ok(None);
    }
    let mut selected = vec![false; n];
    for edge in &f.edges {
        let Some(i) = pts
            .iter()
            .position(|&p| matches(p, p + delta, edge.map(p3)))
        else {
            return Ok(None);
        };
        selected[i] = true;
    }
    let mut spans = vec![];
    let mut turn = 0.;
    for (i, &p) in pts.iter().enumerate() {
        let u = (pts[(i + n - 1) % n] - p).normalize();
        let v = (pts[(i + 1) % n] - p).normalize();
        let sign = u.cross(v).dot(axis);
        if sign.abs() < 1e-7 || sign * turn < 0. {
            return Ok(None);
        }
        turn = sign;
        if !selected[i] {
            spans.push((p, p, None));
            continue;
        }
        let half = u.dot(v).clamp(-1., 1.).acos() / 2.;
        let reach = radius / half.tan();
        let mid = p + (u + v).normalize() * (radius / half.sin() - radius);
        spans.push((p + u * reach, p + v * reach, Some(mid)));
    }
    let mut edges = vec![];
    let start = builder::vertex(spans[0].0);
    let mut last = start.clone();
    for (i, &(_, end, mid)) in spans.iter().enumerate() {
        let j = (i + 1) % n;
        if (spans[j].0 - end).dot((pts[j] - pts[i]).normalize()) <= 1e-7 {
            return Err("Fillet radius consumes the adjoining edge.".into());
        }
        if let Some(mid) = mid {
            let next = builder::vertex(end);
            edges.push(builder::circle_arc(&last, &next, mid));
            last = next;
        }
        let next = if j == 0 {
            start.clone()
        } else {
            builder::vertex(spans[j].0)
        };
        edges.push(builder::line(&last, &next));
        last = next;
    }
    let cap = builder::try_attach_plane(&[edges.into()]).map_err(|e| e.to_string())?;
    outward(builder::tsweep(&cap, delta)).map(Some)
}
fn edge_tools(body: &Solid, f: &Feature) -> Result<Vec<Solid>, String> {
    let size = f.amount.abs();
    if size < 1e-6 {
        return Err("The size is zero.".into());
    }
    if f.edges.is_empty() {
        return Err("Pick at least one edge.".into());
    }
    let edges = flat_edges(body);
    let shape = solid_mesh(body);
    let mut out = vec![];
    for wanted in &f.edges {
        let (w0, w1) = (p3(wanted[0]), p3(wanted[1]));
        let near = |a: Point3, b: Point3| (a - b).magnitude() < 1e-3;
        let edge = edges
            .iter()
            .find(|e| (near(e.ends[0], w0) && near(e.ends[1], w1)) || (near(e.ends[0], w1) && near(e.ends[1], w0)))
            .ok_or("A picked edge no longer exists, or is not a straight edge between flat faces. Edit the feature and pick again.")?;
        let along = edge.ends[1] - edge.ends[0];
        let (length, t) = (along.magnitude(), along.normalize());
        let (na, nb) = (edge.normals[0], edge.normals[1]);
        // Directions from the edge into each face.
        let into = |n: V3, other: V3| {
            let d = n.cross(t).normalize();
            if d.dot(other) < 0. { d } else { -d }
        };
        let (a, b) = (into(na, nb), into(nb, na));
        let mid = edge.ends[0] + along * 0.5;
        let probe = mid + (a + b).normalize() * (size.min(length) * 0.05).max(1e-3);
        if !shape.contains([probe.x, probe.y, probe.z]) {
            return Err("Only outside (convex) edges can be chamfered or filleted.".into());
        }
        let bisector = (a + b).normalize();
        let half = (a.dot(b).clamp(-1., 1.).acos()) / 2.;
        // Run past both ends so the end caps do not lie in the neighbouring faces.
        let base = edge.ends[0] - t * PAD;
        let ring = if f.kind == Kind::Fillet {
            // The blend tangent to both faces. truck's boolean cannot cut on a
            // tangent cylinder, so the cross-section is sampled to a fine polygon.
            let reach = size / half.tan();
            let centre = bisector * (size / half.sin());
            let (r1, r2) = (a * reach - centre, b * reach - centre);
            let sweep = (r1.dot(r2) / (size * size)).clamp(-1., 1.).acos();
            let steps = 32;
            let arc: Vec<V3> = (0..=steps)
                .map(|i| {
                    let s = i as f64 / steps as f64;
                    centre + (r1 * ((1. - s) * sweep).sin() + r2 * (s * sweep).sin()) / sweep.sin()
                })
                .collect();
            let mut profile = vec![arc[0] + (arc[0] - arc[1]) * 0.5];
            profile.extend(&arc[1..steps]);
            profile.push(arc[steps] + (arc[steps] - arc[steps - 1]) * 0.5);
            profile.push(-bisector * (size / half.tan().min(1.) * 2.5));
            polygon(&profile.iter().map(|p| base + *p).collect::<Vec<_>>())
        } else {
            let (p1, p2) = (a * size, b * size);
            let mut profile = vec![p1 + (p1 - p2) * 0.5, p2 + (p2 - p1) * 0.5];
            profile.push(-bisector * (size / half.tan().min(1.) * 2.5));
            polygon(&profile.iter().map(|p| base + *p).collect::<Vec<_>>())
        };
        let face = builder::try_attach_plane(&[ring]).map_err(|e| e.to_string())?;
        out.push(outward(builder::tsweep(&face, t * (length + 2. * PAD)))?);
    }
    Ok(out)
}

fn combine(mut body: Option<Solid>, tools: Vec<Solid>, cut: bool) -> Result<Option<Solid>, String> {
    use meshbool::Op;
    for tool in tools {
        body = Some(match body {
            None if cut => return Err("There is no body to cut yet.".into()),
            None => tool,
            Some(b) => meshbool::combine(&b, &tool, if cut { Op::Subtract } else { Op::Union })?,
        });
    }
    Ok(body)
}

// Curved tools may need extra lead-in at coincident faces.
// Never extend the far end of a blind cut inside the body.
fn apply(body: Option<Solid>, f: &Feature, all: &[Feature]) -> Result<Option<Solid>, String> {
    let guarded = |work: &dyn Fn() -> Result<Option<Solid>, String>| {
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(work))
            .unwrap_or_else(|_| Err("The geometry kernel failed on this feature.".into()))
    };
    let need = || {
        body.clone()
            .ok_or_else(|| "There is no body yet.".to_string())
    };
    match f.kind {
        Kind::Shell | Kind::Draft if !f.locations.is_empty() => {
            return guarded(&|| {
                let mut b = need()?;
                if f.kind == Kind::Shell {
                    return brep::shell_faces(&b, &f.locations, f.amount).map(Some);
                }
                let angle = if f.reverse { -f.amount } else { f.amount };
                for at in &f.locations {
                    b = brep::draft_face(&b, *at, f.plane.axes().2, f.offset, angle)?;
                }
                Ok(Some(b))
            });
        }
        Kind::Shell | Kind::Draft => {
            let prior: Vec<_> = all
                .iter()
                .take_while(|g| g.name != f.name)
                .filter(|g| !g.suppressed && g.target == f.target)
                .collect();
            let [base] = prior.as_slice() else {
                return Err(
                    "Use this directly after a single rectangular or circular extrusion.".into(),
                );
            };
            if base.kind != Kind::Extrude || base.cut || base.shapes.len() != 1 || body.is_none() {
                return Err("Expected a solid extrusion with one outer profile.".into());
            }
            let (lo, hi) = base.span();
            let height = hi - lo;
            let draft = f.kind == Kind::Draft;
            let wall = f.amount;
            let inset = if draft {
                height * wall.to_radians().tan()
            } else {
                wall
            };
            if !wall.is_finite()
                || (draft && wall.abs() >= 89.)
                || (!draft && !(0.0 < wall && wall < height))
            {
                return Err("Check the draft angle or wall thickness.".into());
            }
            let inner = match base.shapes[0] {
                Shape::Circle { x, y, r } if r.abs() > inset => Shape::Circle {
                    x,
                    y,
                    r: r.abs() - inset,
                },
                _ => {
                    let outline = base.shapes[0].outline();
                    let inner = curves::offset_polygon(&outline, -inset)
                        .ok_or("The wall is too thick for this profile.")?;
                    Shape::Poly(inner)
                }
            };
            let (bottom, top) = if f.reverse { (hi, lo) } else { (lo, hi) };
            return guarded(&|| {
                if draft {
                    let same = |p| p;
                    Ok(Some(ruled(
                        wire(base, bottom, &base.shapes[0], &same),
                        wire(base, top, &inner, &same),
                    )?))
                } else {
                    let mut pocket = (*base).clone();
                    pocket.shapes = vec![inner.clone()];
                    pocket.mid = false;
                    pocket.reverse = !f.reverse;
                    pocket.offset = top + if f.reverse { -PAD } else { PAD };
                    pocket.amount = height - wall + PAD;
                    combine(body.clone(), tools(&pocket, (0., 0.), all)?, true)
                }
            });
        }
        Kind::Scale => {
            if f.p[0] <= 0. {
                return Err("The scale factor must be positive.".into());
            }
            return guarded(&|| Ok(Some(scale_about(&need()?, f.p[0]))));
        }
        Kind::Weld => return Ok(body.clone()),
        Kind::EdgeFlange => {
            // Rebuild the bent strip with the extra leg, then replay what was done to it since.
            let at = all
                .iter()
                .position(|g| g.name == f.name)
                .ok_or("Missing edge flange.")?;
            let start = all[..at]
                .iter()
                .position(|g| g.name == f.source && g.kind == Kind::SheetMetal && !g.suppressed)
                .ok_or("Choose an earlier sheet-metal base flange.")?;
            if all[start].target != f.target
                || all[..start]
                    .iter()
                    .any(|g| !g.suppressed && g.target == f.target)
            {
                return Err("The base flange must be the first feature of this body.".into());
            }
            let mut next = apply(None, &sheet::chain(&all[start], all, Some(&f.name))?, all)?;
            for g in &all[start + 1..at] {
                if g.suppressed || g.target != f.target || g.kind == Kind::EdgeFlange {
                    continue;
                }
                if matches!(g.kind, Kind::Body | Kind::Shell | Kind::Draft) {
                    return Err("Add edge flanges before body operations, shell or draft.".into());
                }
                next = apply(next, g, all)?;
            }
            return Ok(next);
        }
        Kind::MoveBody => {
            return guarded(&|| {
                let turned = builder::rotated(
                    &need()?,
                    Point3::new(0., 0., 0.),
                    unit(f.p[3]),
                    Rad(f.p[4].to_radians()),
                );
                Ok(Some(builder::translated(
                    &turned,
                    V3::new(f.p[0], f.p[1], f.p[2]),
                )))
            });
        }
        Kind::MoveFace | Kind::Heal => {
            return guarded(&|| {
                let b = need()?;
                if f.kind == Kind::Heal {
                    return brep::heal(&b).map(Some);
                }
                let at = *f.locations.first().ok_or("Pick a face to move.")?;
                brep::move_face(&b, at, f.amount).map(Some)
            });
        }
        Kind::Chamfer | Kind::Fillet => {
            return guarded(&|| {
                let b = need()?;
                if f.kind == Kind::Fillet && !f.edges.is_empty() && f.amount.abs() > 1e-6 {
                    // True rounds, edge by edge; any edge the direct edit cannot take
                    // sends the whole feature to the older cutters below.
                    let mut round = Some(b.clone());
                    for edge in &f.edges {
                        round = match round {
                            Some(s) => brep::round_edge(&s, edge.map(p3), f.amount.abs())?,
                            None => None,
                        };
                    }
                    if round.is_some() {
                        return Ok(round);
                    }
                }
                if f.kind == Kind::Fillet
                    && let Some(rounded) = prism_round(&b, f)?
                {
                    return Ok(Some(rounded));
                }
                combine(Some(b.clone()), edge_tools(&b, f)?, true)
            });
        }
        Kind::Dome => {
            return guarded(&|| {
                let b = need()?;
                combine(Some(b.clone()), dome(f, &b)?, false)
            });
        }
        _ => {}
    }
    let cut = if f.kind.repeats() {
        source(f, all)?.cut
    } else {
        f.cut
    };
    let mut first = None;
    let seed = if f.kind.repeats() { source(f, all)? } else { f };
    // Only extend a patterned cutter if every instance preserves the seed's axial span.
    let normal = seed.plane.axes().2;
    let same_span = match f.kind {
        Kind::LinearPattern
        | Kind::CurvePattern
        | Kind::TablePattern
        | Kind::FillPattern
        | Kind::VariablePattern => f
            .translations()?
            .iter()
            .all(|d| dot(normal, *d).abs() < 1e-9),
        Kind::CircularPattern => normal[(f.p[3] as usize).min(2)].abs() == 1.,
        Kind::Mirror => dot(normal, f.plane.axes().2) == 0.,
        _ => true,
    };
    let entry = if seed.reverse { (0., PAD) } else { (PAD, 0.) };
    let mut retries = vec![(0., 0.)];
    if seed.kind == Kind::Hole {
        retries.extend([(0.23, 0.), (0.51, 0.), (1., 0.)])
    }
    if seed.kind == Kind::Loft && !seed.has_sections() {
        retries.push(entry)
    }
    if seed.kind == Kind::Extrude && !seed.mid {
        retries.push(entry);
        if cut
            && same_span
            && let Some(b) = &body
            && let Some((lo, hi)) = solid_mesh(b).bounds()
        {
            let n = seed.plane.axes().2;
            let range = [dot(n, lo), dot(n, hi)];
            let (a, z) = seed.span();
            if (seed.reverse && a <= range[0].min(range[1]))
                || (!seed.reverse && z >= range[0].max(range[1]))
            {
                retries.push((PAD, PAD))
            }
        }
    }
    if seed.kind == Kind::Hole
        && same_span
        && let Some(b) = &body
        && let Some((lo, hi)) = solid_mesh(b).bounds()
    {
        let n = seed.plane.axes().2;
        let range = [dot(n, lo), dot(n, hi)];
        if (seed.reverse && seed.offset + seed.amount.abs() >= range[0].max(range[1]) - 1e-7)
            || (!seed.reverse && seed.offset - seed.amount.abs() <= range[0].min(range[1]) + 1e-7)
        {
            // Avoid coincident exit faces on the first attempt. A coplanar Boolean
            // can appear successful but leave a face that breaks the next cut.
            retries = vec![(0., PAD), (0.23, PAD), (0.51, 1.), (1., PAD), (0., 1.5)]
        }
    }
    // A rejected planar operation must not grow a tool across a real gap.
    if seed.kind == Kind::Extrude
        && body.as_ref().is_some_and(meshbool::planar)
        && seed.shapes.iter().all(|s| {
            matches!(
                s,
                Shape::Rect { .. } | Shape::Poly(_) | Shape::Ngon { .. } | Shape::Construction(..)
            )
        })
    {
        retries.truncate(1);
    }
    for pad in retries {
        match guarded(&|| combine(body.clone(), tools(f, pad, all)?, cut)) {
            Ok(done) => return Ok(done),
            Err(error) => first = first.or(Some(error)),
        }
        if body.is_none() || f.kind == Kind::Revolve {
            break;
        }
    }
    Err(first.unwrap())
}

pub fn restore_dependents(features: &mut [Feature], i: usize) {
    let (head, tail) = features.split_at_mut(i + 1);
    head[i].suppressed = false;
    for child in tail {
        if child.kind.repeats() && child.source == head[i].name {
            child.suppressed = false;
        }
    }
}

/// Feature, the body after it, and its error if it failed.
pub type Cache = Vec<(Feature, Option<Part>, Option<String>)>;

/// Rebuilds from the first changed feature. Returns the final body and one error slot per feature.
pub fn rebuild(features: &[Feature], cache: &mut Cache) -> (Option<Part>, Vec<Option<String>>) {
    let keep = features
        .iter()
        .zip(cache.iter())
        .take_while(|(f, c)| **f == c.0)
        .count();
    cache.truncate(keep);
    for f in &features[keep..] {
        let body = cache.last().and_then(|c| c.1.clone());
        let (next, error) = if f.suppressed {
            (body, None)
        } else {
            match bodies::rebuild_step(body.clone(), f, features) {
                Ok(next) => (next, None),
                Err(error) => (body, Some(error)),
            }
        };
        cache.push((f.clone(), next, error));
    }
    (
        cache.last().and_then(|c| c.1.clone()),
        cache.iter().map(|c| c.2.clone()).collect(),
    )
}

#[derive(Default, Clone)]
pub struct TriMesh {
    pub points: Vec<[f64; 3]>,
    pub tris: Vec<[usize; 3]>,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(u: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]
}
fn dot(u: [f64; 3], v: [f64; 3]) -> f64 {
    u[0] * v[0] + u[1] * v[1] + u[2] * v[2]
}

impl TriMesh {
    /// Signed: negative when the triangles face inward.
    pub fn volume(&self) -> f64 {
        self.tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| self.points[i]);
                dot(a, cross(b, c)) / 6.
            })
            .sum()
    }
    pub fn area(&self) -> f64 {
        self.tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| self.points[i]);
                let n = cross(sub(b, a), sub(c, a));
                dot(n, n).sqrt() / 2.
            })
            .sum()
    }
    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        let first = *self.points.first()?;
        Some(self.points.iter().fold((first, first), |(lo, hi), p| {
            (
                std::array::from_fn(|i| lo[i].min(p[i])),
                std::array::from_fn(|i| hi[i].max(p[i])),
            )
        }))
    }
    /// Volume centre, for a closed mesh.
    pub fn centroid(&self) -> [f64; 3] {
        let mut sum = [0.; 3];
        for t in &self.tris {
            let [a, b, c] = t.map(|i| self.points[i]);
            let w = dot(a, cross(b, c)) / 24.;
            for i in 0..3 {
                sum[i] += (a[i] + b[i] + c[i]) * w;
            }
        }
        let v = self.volume();
        if v.abs() < 1e-12 {
            [0.; 3]
        } else {
            sum.map(|s| s / v)
        }
    }
    /// Ray casting; an odd number of crossings means inside.
    pub fn contains(&self, p: [f64; 3]) -> bool {
        let dir = [0.5773, 0.3015, 0.7587];
        let mut hits = 0;
        for t in &self.tris {
            let [a, b, c] = t.map(|i| self.points[i]);
            let (e1, e2) = (sub(b, a), sub(c, a));
            let h = cross(dir, e2);
            let det = dot(e1, h);
            if det.abs() < 1e-12 {
                continue;
            }
            let s = sub(p, a);
            let u = dot(s, h) / det;
            let q = cross(s, e1);
            let w = dot(dir, q) / det;
            if u >= 0. && w >= 0. && u + w <= 1. && dot(e2, q) / det > 1e-9 {
                hits += 1;
            }
        }
        hits % 2 == 1
    }
    /// Edges where the surface turns by more than about 25 degrees, plus, for a view
    /// direction, the silhouettes of curved faces: what a drawing shows.
    pub fn feature_edges(&self, view: Option<[f64; 3]>) -> Vec<[[f64; 3]; 2]> {
        let key = |p: [f64; 3]| p.map(|x| (x * 1e4).round() as i64);
        let mut seen: HashMap<([i64; 3], [i64; 3]), ([[f64; 3]; 2], Vec<[f64; 3]>)> =
            HashMap::new();
        for t in &self.tris {
            let pts = t.map(|i| self.points[i]);
            let n = cross(sub(pts[1], pts[0]), sub(pts[2], pts[0]));
            let len = dot(n, n).sqrt();
            if len < 1e-12 {
                continue;
            }
            let n = n.map(|x| x / len);
            for i in 0..3 {
                let (a, b) = (pts[i], pts[(i + 1) % 3]);
                let (ka, kb) = (key(a), key(b));
                seen.entry(if ka < kb { (ka, kb) } else { (kb, ka) })
                    .or_insert(([a, b], vec![]))
                    .1
                    .push(n);
            }
        }
        seen.into_values()
            .filter(|(_, n)| {
                n.len() != 2
                    || dot(n[0], n[1]) < 0.9
                    || view.is_some_and(|d| dot(n[0], d) * dot(n[1], d) < 0.)
            })
            .map(|(e, _)| e)
            .collect()
    }
}

pub fn mesh(part: &Part) -> TriMesh {
    let mut out = TriMesh::default();
    for s in part.values() {
        out.append(solid_mesh(s));
    }
    out
}
impl TriMesh {
    pub fn append(&mut self, other: Self) {
        let base = self.points.len();
        self.points.extend(other.points);
        self.tris
            .extend(other.tris.into_iter().map(|t| t.map(|i| i + base)));
    }
}
pub(crate) fn solid_mesh(solid: &Solid) -> TriMesh {
    tessellate(solid, None)
}
fn tessellate(solid: &Solid, tolerance: Option<f64>) -> TriMesh {
    let mut out = TriMesh::default();
    for shell in solid.boundaries() {
        // Small arc sweeps need chord-relative accuracy even on long parts.
        let chord_tol = shell
            .face_iter()
            .filter(|f| matches!(f.surface(), Surface::NurbsSurface(_)))
            .flat_map(|f| f.boundaries())
            .flat_map(|w| w.into_iter())
            .filter(|e| matches!(e.curve(), Curve::NurbsCurve(_)))
            .map(|e| (e.front().point() - e.back().point()).magnitude() / 3000.)
            .filter(|x| *x > 1e-6)
            .fold(f64::INFINITY, f64::min);
        let shell = shell.compress();
        let mut bounds = BoundingBox::<Point3>::new();
        shell.vertices.iter().for_each(|p| bounds.push(*p));
        let d = bounds.diameter();
        let polygon = shell
            .robust_triangulation(if d.is_finite() && d > 0. {
                tolerance.unwrap_or((d * 0.002).min(chord_tol))
            } else {
                0.01
            })
            .to_polygon();
        let base = out.points.len();
        out.points
            .extend(polygon.positions().iter().map(|p| [p.x, p.y, p.z]));
        out.tris.extend(
            polygon
                .faces()
                .triangle_iter()
                .map(|t| [base + t[0].pos, base + t[1].pos, base + t[2].pos]),
        );
    }
    out
}

pub fn step_text(part: &Part) -> String {
    use truck_stepio::out;
    let solids: Vec<_> = part.values().map(|s| s.compress()).collect();
    let mut models = out::StepModels::default();
    for solid in &solids {
        models.push_solid(solid);
    }
    out::CompleteStepDisplay::new(
        models,
        out::StepHeaderDescriptor {
            organization_system: "RCAD Modeler".to_owned(),
            ..Default::default()
        },
    )
    .to_string()
}

fn shapes_text(shapes: &[Shape]) -> String {
    let list: Vec<String> = shapes
        .iter()
        .map(|s| match s {
            Shape::Rect { x, y, w, h } => format!("R {x} {y} {w} {h}"),
            Shape::Circle { x, y, r } => format!("C {x} {y} {r}"),
            Shape::Poly(p) => format!(
                "P {}",
                p.iter()
                    .map(|q| format!("{},{}", q[0], q[1]))
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
            Shape::Arcs(v) => format!(
                "A {}",
                v.iter()
                    .map(|q| format!("{},{},{}", q[0], q[1], q[2]))
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
            Shape::Construction(a, b) => format!("K {} {} {} {}", a[0], a[1], b[0], b[1]),
            Shape::Open(p) | Shape::OpenSpline(p) => format!(
                "{} {}",
                if matches!(s, Shape::Open(_)) {
                    "O"
                } else {
                    "T"
                },
                p.iter()
                    .map(|q| format!("{},{}", q[0], q[1]))
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
            Shape::Conic {
                x,
                y,
                a,
                b,
                rot,
                span,
                hyper,
            } => format!("X {x} {y} {a} {b} {rot} {span} {}", u8::from(*hyper)),
            Shape::Spline(p) => format!(
                "Q {}",
                p.iter()
                    .map(|q| format!("{},{}", q[0], q[1]))
                    .collect::<Vec<_>>()
                    .join(" ")
            ),
            Shape::Slot { x1, y1, x2, y2, r } => format!("S {x1} {y1} {x2} {y2} {r}"),
            Shape::Ngon { x, y, r, n, rot } => format!("N {x} {y} {r} {n} {rot}"),
            Shape::Ellipse { x, y, rx, ry } => format!("E {x} {y} {rx} {ry}"),
        })
        .collect();
    list.join(";")
}

fn nums(s: &str) -> Option<Vec<f64>> {
    s.split([' ', ','])
        .filter(|v| !v.is_empty())
        .map(|v| v.parse::<f64>().ok())
        .collect()
}

fn shapes_from(text: &str) -> Option<Vec<Shape>> {
    let mut list = vec![];
    for s in text.split(';').filter(|s| !s.is_empty()) {
        let n = nums(s.get(1..)?)?;
        list.push(match (&s[..1], n.len()) {
            ("R", 4) => Shape::Rect {
                x: n[0],
                y: n[1],
                w: n[2],
                h: n[3],
            },
            ("C", 3) => Shape::Circle {
                x: n[0],
                y: n[1],
                r: n[2],
            },
            ("P", k) if k % 2 == 0 => Shape::Poly(n.chunks(2).map(|c| [c[0], c[1]]).collect()),
            ("K", 4) => Shape::Construction([n[0], n[1]], [n[2], n[3]]),
            ("O", k) if k % 2 == 0 && k >= 4 => {
                Shape::Open(n.chunks(2).map(|c| [c[0], c[1]]).collect())
            }
            ("T", k) if k % 2 == 0 && k >= 4 => {
                Shape::OpenSpline(n.chunks(2).map(|c| [c[0], c[1]]).collect())
            }
            ("X", 7) => Shape::Conic {
                x: n[0],
                y: n[1],
                a: n[2],
                b: n[3],
                rot: n[4],
                span: n[5],
                hyper: n[6] != 0.,
            },
            ("Q", k) if k % 2 == 0 => Shape::Spline(n.chunks(2).map(|c| [c[0], c[1]]).collect()),
            ("A", k) if k % 3 == 0 => {
                Shape::Arcs(n.chunks(3).map(|c| [c[0], c[1], c[2]]).collect())
            }
            ("S", 5) => Shape::Slot {
                x1: n[0],
                y1: n[1],
                x2: n[2],
                y2: n[3],
                r: n[4],
            },
            ("N", 5) => Shape::Ngon {
                x: n[0],
                y: n[1],
                r: n[2],
                n: n[3] as usize,
                rot: n[4],
            },
            ("E", 4) => Shape::Ellipse {
                x: n[0],
                y: n[1],
                rx: n[2],
                ry: n[3],
            },
            _ => return None,
        });
    }
    Some(list)
}

/// `.rcadm` text: one line per feature, tab-separated `key=value` fields. Unknown keys are ignored.
pub fn to_text(features: &[Feature]) -> String {
    let mut out = String::from(if features.iter().any(Feature::has_sections) {
        "RCADMODEL 5\n"
    } else if features.iter().any(|f| {
        f.target != "Main"
            || f.new_body
            || f.kind == Kind::Body
            || !f.relations.is_empty()
            || !f.other.is_empty()
    }) {
        "RCADMODEL 3\n"
    } else {
        "RCADMODEL 2\n"
    });
    for f in features {
        let clean = |s: &str| s.replace(['\t', '\n'], " ");
        let flags: String = [f.cut, f.reverse, f.mid, f.axis_v, f.suppressed]
            .iter()
            .map(|b| if *b { '1' } else { '0' })
            .collect();
        let edges: Vec<String> = f
            .edges
            .iter()
            .map(|e| {
                e.iter()
                    .flatten()
                    .map(|x| x.to_string())
                    .collect::<Vec<_>>()
                    .join(",")
            })
            .collect();
        out += &format!(
            "F\tname={}\tkind={}\tplane={}\toffset={}\tamount={}\tflags={flags}\tshapes={}\tp={}\tcount={}\tsource={}\tedges={}\trelations={}\tlocations={}\ttarget={}\tnew_body={}\toperation={}\tother={}\n",
            clean(&f.name),
            f.kind.key(),
            f.plane as usize,
            f.offset,
            f.amount,
            shapes_text(&f.shapes),
            f.p.map(|x| x.to_string()).join(","),
            f.count,
            clean(&f.source),
            edges.join(";"),
            clean(&f.relations),
            f.locations
                .iter()
                .map(|p| p.map(|v| v.to_string()).join(","))
                .collect::<Vec<_>>()
                .join(";"),
            clean(&f.target),
            f.new_body,
            clean(&f.operation),
            clean(&f.other)
        );
    }
    out
}

pub fn from_text(text: &str) -> Result<Vec<Feature>, String> {
    let mut lines = text.lines();
    let version = match lines.next() {
        Some("RCADMODEL 1") => 1,
        Some("RCADMODEL 2") => 2,
        Some("RCADMODEL 3" | "RCADMODEL 5") => 3,
        _ => return Err("This is not an RCAD Modeler file.".into()),
    };
    let mut features = vec![];
    for (number, line) in lines.enumerate().filter(|(_, l)| !l.trim().is_empty()) {
        let bad = || format!("Line {} of the file is damaged.", number + 2);
        let fields: Vec<&str> = line.split('\t').collect();
        if fields.first() != Some(&"F") {
            return Err(bad());
        }
        let map: HashMap<&str, &str> = if version == 1 {
            let [_, name, kind, plane, offset, amount, flags, shapes] = fields[..] else {
                return Err(bad());
            };
            [
                ("name", name),
                ("kind", kind),
                ("plane", plane),
                ("offset", offset),
                ("amount", amount),
                ("flags", flags),
                ("shapes", shapes),
            ]
            .into()
        } else {
            fields[1..]
                .iter()
                .filter_map(|f| f.split_once('='))
                .collect()
        };
        let get = |k: &str| map.get(k).copied().unwrap_or("");
        let kind = Kind::ALL
            .into_iter()
            .find(|k| k.key() == get("kind"))
            .ok_or_else(bad)?;
        let mut f = Feature::new(kind, false, 0);
        f.name = get("name").to_string();
        f.plane = *Plane::ALL
            .get(get("plane").parse::<usize>().map_err(|_| bad())?)
            .ok_or_else(bad)?;
        f.offset = get("offset").parse().map_err(|_| bad())?;
        f.amount = get("amount").parse().map_err(|_| bad())?;
        let flag: Vec<bool> = get("flags").chars().map(|c| c == '1').collect();
        let [cut, reverse, mid, axis_v, suppressed] = flag[..] else {
            return Err(bad());
        };
        (f.cut, f.reverse, f.mid, f.axis_v, f.suppressed) = (cut, reverse, mid, axis_v, suppressed);
        f.shapes = shapes_from(get("shapes")).ok_or_else(bad)?;
        if let Some(p) = map.get("p") {
            f.p = nums(p).and_then(|n| n.try_into().ok()).ok_or_else(bad)?;
        }
        if let Some(count) = map.get("count") {
            f.count = count.parse().map_err(|_| bad())?;
        }
        f.source = get("source").to_string();
        if version == 3 {
            f.target = get("target").into();
            f.new_body = get("new_body").parse().map_err(|_| bad())?;
            f.operation = get("operation").into();
            f.other = get("other").into();
        }
        for e in get("edges").split(';').filter(|e| !e.is_empty()) {
            let n = nums(e).filter(|n| n.len() == 6).ok_or_else(bad)?;
            f.edges.push([[n[0], n[1], n[2]], [n[3], n[4], n[5]]]);
        }
        f.relations = get("relations").to_owned();
        f.solve_sketch()?;
        for row in get("locations").split(';').filter(|r| !r.is_empty()) {
            if f.locations.len() >= 199 {
                return Err(bad());
            }
            f.locations
                .push(nums(row).and_then(|n| n.try_into().ok()).ok_or_else(bad)?);
        }
        features.push(f);
    }
    Ok(features)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn rib_outline_and_volume() {
        let mut base = Feature::new(Kind::Extrude, false, 1);
        base.plane = Plane::Front;
        base.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 40.,
            h: 20.,
        }];
        base.amount = 30.;
        base.mid = true;
        let mut rib = Feature::new(Kind::Rib, false, 1);
        rib.plane = Plane::Front;
        rib.locations = vec![[20., 2., 0.], [20., 28., 0.]];
        rib.amount = 4.;
        rib.p[0] = 10.;
        let history = vec![base, rib];
        let loaded = from_text(&to_text(&history)).unwrap();
        assert_eq!(loaded, history);
        let (body, errors) = rebuild(&loaded, &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let part = body.unwrap();
        assert!(step_text(&part).contains("MANIFOLD_SOLID_BREP"));
        let base_vol = 40. * 20. * 30.;
        let vol = mesh(&part).volume();
        // 10 deep, 4 thick, standing 8 mm above the block. No padding sliver.
        assert!((vol - base_vol - 320.).abs() < 1e-6, "{vol}");
        let mut flush = loaded.clone();
        flush[1].mid = false;
        flush[0].mid = false;
        // A flush rib must now merge without adding the old padding sliver.
        assert!((volume(&flush) - base_vol - 320.).abs() < 1e-6);
    }
    #[test]
    fn hollow_draft_and_oblique_sweep() {
        let mut shell = Feature::new(Kind::Shell, false, 2);
        for side in [true, false] {
            shell.reverse = side;
            let v = volume(&[block(), shell.clone()]);
            assert!((v - (48000. - 56. * 36. * 18.)).abs() < 0.01, "{v}");
        }
        let mut draft = Feature::new(Kind::Draft, false, 2);
        draft.amount = 0.1f64.atan().to_degrees();
        let v = volume(&[block(), draft]);
        assert!(
            (v - 20. * (2400. + 4. * 58. * 38. + 56. * 36.) / 6.).abs() < 0.01,
            "{v}"
        );
        let mut sweep = block();
        sweep.kind = Kind::Sweep;
        sweep.p[1] = 13.;
        assert!((volume(&[sweep.clone()]) - 48000.).abs() < 0.01);
        let (body, _) = rebuild(&[sweep], &mut vec![]);
        assert!((mesh(&body.unwrap()).bounds().unwrap().1[0] - 73.).abs() < 0.001);
    }
    fn block() -> Feature {
        let mut f = Feature::new(Kind::Extrude, false, 1);
        f.plane = Plane::Top;
        f.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 60.,
            h: 40.,
        }];
        f.amount = 20.;
        f
    }
    fn volume(features: &[Feature]) -> f64 {
        let (body, errors) = rebuild(features, &mut vec![]);
        assert!(errors.iter().all(|e| e.is_none()), "{errors:?}");
        mesh(&body.unwrap()).volume()
    }
    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < b.abs() * 0.01
    }
    /// Small holes are measured on a coarse display mesh, which reads a few percent low.
    fn roughly(a: f64, b: f64) -> bool {
        (a - b).abs() < b.abs() * 0.06
    }
    fn top_hole() -> Feature {
        let mut hole = Feature::new(Kind::Hole, true, 1);
        hole.plane = Plane::Top;
        hole.offset = 20.;
        hole.p = [10., 10., 6., 0., 11., 4.];
        hole.amount = 8.;
        hole
    }

    #[test]
    fn extrude_block_and_profile_with_hole() {
        assert!(close(volume(&[block()]), 48000.));
        let mut f = block();
        f.shapes.push(Shape::Circle {
            x: 30.,
            y: 20.,
            r: 8.,
        });
        assert!(close(volume(&[f]), 48000. - PI * 64. * 20.));
        for plane in Plane::ALL {
            let mut f = block();
            f.plane = plane;
            f.reverse = true;
            assert!(close(volume(&[f]), 48000.), "{plane:?}");
        }
    }

    #[test]
    fn cut_from_a_face() {
        let mut hole = Feature::new(Kind::Extrude, true, 1);
        hole.plane = Plane::Top;
        hole.offset = 20.;
        hole.reverse = true;
        hole.shapes = vec![Shape::Circle {
            x: 30.,
            y: 20.,
            r: 8.,
        }];
        hole.amount = 20.;
        let through = volume(&[block(), hole.clone()]);
        assert!(close(through, 48000. - PI * 64. * 20.), "{through}");
        hole.amount = 5.;
        let blind = volume(&[block(), hole]);
        assert!(close(blind, 48000. - PI * 64. * 5.), "{blind}");
    }

    #[test]
    fn boss_on_a_face() {
        let mut boss = Feature::new(Kind::Extrude, false, 2);
        boss.plane = Plane::Top;
        boss.offset = 20.;
        boss.shapes = vec![Shape::Rect {
            x: 10.,
            y: 10.,
            w: 20.,
            h: 20.,
        }];
        boss.amount = 10.;
        let v = volume(&[block(), boss]);
        assert!(close(v, 48000. + 4000.), "{v}");
    }

    #[test]
    fn revolve_ring_and_cache() {
        let mut ring = Feature::new(Kind::Revolve, false, 1);
        ring.shapes = vec![Shape::Rect {
            x: 10.,
            y: 0.,
            w: 10.,
            h: 5.,
        }];
        let full = PI * (400. - 100.) * 5.;
        assert!(close(volume(&[ring.clone()]), full));
        ring.amount = 90.;
        assert!(close(volume(&[ring.clone()]), full / 4.));
        ring.axis_v = false;
        ring.amount = 360.;
        ring.shapes = vec![Shape::Rect {
            x: 0.,
            y: 10.,
            w: 5.,
            h: 10.,
        }];
        assert!(close(volume(&[ring.clone()]), full));

        let mut cache = vec![];
        let mut features = vec![block(), top_hole()];
        features[1].edges = vec![[[0., 1., 2.], [3., 4.5, 6.]]];
        features[1].source = "Boss-Extrude1".into();
        features[0].shapes.push(Shape::Slot {
            x1: 1.,
            y1: 2.,
            x2: 3.,
            y2: 4.,
            r: 0.5,
        });
        features[0].shapes.push(Shape::Ngon {
            x: 1.,
            y: 2.,
            r: 3.,
            n: 6,
            rot: 15.,
        });
        features[0].shapes.push(Shape::Ellipse {
            x: 1.,
            y: 2.,
            rx: 3.,
            ry: 4.,
        });
        assert_eq!(from_text(&to_text(&features)).unwrap(), features);
        let old = "RCADMODEL 1\nF\tBase\textrude\t1\t0\t20\t00000\tR 0 0 60 40\n";
        assert!(close(volume(&from_text(old).unwrap()), 48000.));
        let features = vec![block()];
        rebuild(&features, &mut cache);
        let mut bad = vec![block(), block()];
        bad[1].shapes.clear();
        let (body, errors) = rebuild(&bad, &mut cache);
        assert!(body.is_some() && errors[0].is_none() && errors[1].is_some());
    }

    #[test]
    fn sketch_shapes_have_their_areas() {
        let area_of = |s: Shape| area(&s.outline());
        assert!(close(
            area_of(Shape::Slot {
                x1: 0.,
                y1: 0.,
                x2: 10.,
                y2: 0.,
                r: 2.
            }),
            40. + PI * 4.
        ));
        assert!(close(
            area_of(Shape::Ngon {
                x: 0.,
                y: 0.,
                r: 10.,
                n: 6,
                rot: 0.
            }),
            259.8
        ));
        assert!(close(
            area_of(Shape::Ellipse {
                x: 0.,
                y: 0.,
                rx: 5.,
                ry: 3.
            }),
            PI * 15.
        ));
    }

    #[test]
    fn loft_tapers_to_a_smaller_copy() {
        let mut f = Feature::new(Kind::Loft, false, 1);
        f.plane = Plane::Top;
        f.shapes = vec![Shape::Rect {
            x: 0.,
            y: 0.,
            w: 20.,
            h: 20.,
        }];
        f.amount = 10.;
        let v = volume(&[f.clone()]);
        assert!(close(v, 10. / 3. * (400. + 100. + 200.)), "{v}");
        f.shapes = vec![Shape::Circle {
            x: 0.,
            y: 0.,
            r: 10.,
        }];
        let v = volume(&[f]);
        assert!(close(v, PI * 10. / 3. * (100. + 25. + 50.)), "{v}");
    }

    #[test]
    fn sample_flange_rebuilds_every_feature() {
        let fs = from_text(include_str!("../samples/flange.rcadm")).unwrap();
        let (_, errors) = rebuild(&fs, &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
    }

    /// The curved kernel used to accept a wrong solid here about one run in eight.
    #[test]
    fn open_shapes_are_saved_reloaded_and_never_become_part_of_the_solid() {
        let plain = volume(&[block()]);
        let mut f = block();
        f.shapes
            .push(Shape::Open(vec![[0., 0.], [30., 40.], [60., 0.]]));
        f.shapes.push(Shape::OpenSpline(vec![
            [1., 1.],
            [20., 30.],
            [40., 10.],
            [59., 39.],
        ]));
        f.shapes.push(Shape::Conic {
            x: 30.,
            y: 20.,
            a: 5.,
            b: 3.,
            rot: 15.,
            span: 1.2,
            hyper: true,
        });
        assert!(f.shapes.iter().all(Shape::valid));
        assert!(close(volume(std::slice::from_ref(&f)), plain));
        let text = shapes_text(&f.shapes);
        assert_eq!(shapes_from(&text), Some(f.shapes.clone()));
        // An open line is not closed by the outline, and an open spline ends at its last point.
        assert_eq!(f.shapes[1].edges().len(), 2);
        assert_eq!(f.shapes[2].edges().len(), 3 * 16);
        assert_eq!(*f.shapes[2].outline().last().unwrap(), [59., 39.]);
        assert!(!Shape::Open(vec![[0., 0.], [0., 0.]]).valid());
    }

    #[test]
    fn a_far_side_counterbore_steps_a_through_hole_from_its_far_face() {
        let mut hole = top_hole();
        hole.amount = 20.;
        hole.p[3] = 4.;
        hole.p[4] = 12.;
        hole.p[5] = 5.;
        let v = volume(&[block(), hole.clone()]);
        let expected = PI * 9. * 20. + PI * (36. - 9.) * 5.;
        assert!(roughly(48000. - v, expected), "{v} {expected}");
        // The bore must fit inside the depth, and be wider than the drill.
        hole.p[5] = 25.;
        assert!(rebuild(&[block(), hole.clone()], &mut vec![]).1[1].is_some());
        hole.p[5] = 5.;
        hole.p[4] = 4.;
        assert!(rebuild(&[block(), hole], &mut vec![]).1[1].is_some());
    }

    #[test]
    fn every_hole_and_boss_is_found_as_its_own_cylinder() {
        let mut through = top_hole();
        through.amount = 20.;
        let mut stepped = top_hole();
        stepped.amount = 20.;
        stepped.p = [40., 25., 6., 1., 12., 5.];
        let mut boss = Feature::new(Kind::Extrude, false, 2);
        boss.plane = Plane::Top;
        boss.offset = 20.;
        boss.amount = 8.;
        boss.shapes = vec![Shape::Circle {
            x: 30.,
            y: 20.,
            r: 5.,
        }];
        let (part, errors) = rebuild(&[block(), through, stepped, boss], &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let found = cylinders(&mesh(&part.unwrap()));
        // Both drills, the boss and the counterbore, in order of radius.
        let summary: Vec<(i32, i32, i32)> = found
            .iter()
            .map(|c| {
                (
                    (c.radius * 10.).round() as i32,
                    c.point[0].round() as i32,
                    c.point[1].round() as i32,
                )
            })
            .collect();
        assert_eq!(
            summary,
            [(30, 10, 10), (30, 40, 25), (50, 30, 20), (60, 40, 25)],
            "{found:?}"
        );
        assert!(found.iter().all(|c| c.axis == [0., 0., 1.]));
        // The flat walls of a plain block are not cylinders.
        assert!(cylinders(&mesh(&rebuild(&[block()], &mut vec![]).0.unwrap())).is_empty());
    }

    #[test]
    fn countersink_cut_is_repeatable() {
        let mut sink = top_hole();
        sink.p[3] = 2.;
        let first = volume(&[block(), sink.clone()]);
        for _ in 0..12 {
            let v = volume(&[block(), sink.clone()]);
            assert!((v - first).abs() < 1e-6, "{v} {first}");
        }
    }

    #[test]
    fn holes_drill_from_a_face() {
        let simple = volume(&[block(), top_hole()]);
        assert!(roughly(48000. - simple, PI * 9. * 8.), "{simple}");
        let mut bore = top_hole();
        bore.p[3] = 1.;
        let v = volume(&[block(), bore]);
        assert!(
            roughly(48000. - v, PI * 9. * 8. + PI * (5.5f64.powi(2) - 9.) * 4.),
            "{v}"
        );
        let mut sink = top_hole();
        sink.p[3] = 2.;
        let v = volume(&[block(), sink]);
        // Cone frustum from radius 5.5 down to 3 over 2.5 mm, minus the drill core inside it.
        let cone = PI * 2.5 / 3. * (5.5f64.powi(2) + 5.5 * 3. + 9.) - PI * 9. * 2.5;
        assert!(roughly(48000. - v, PI * 9. * 8. + cone), "{v}");
    }

    #[test]
    fn named_bodies_cut_split_and_export_independently() {
        let mut tool = block();
        tool.name = "Tool".into();
        tool.target = "Punch".into();
        tool.new_body = true;
        tool.shapes = vec![Shape::Rect {
            x: 10.,
            y: 10.,
            w: 20.,
            h: 10.,
        }];
        tool.offset = -5.;
        tool.amount = 30.;
        let mut op = Feature::new(Kind::Body, false, 1);
        op.other = "Punch".into();
        let mut part = vec![block(), tool];
        let mut cache = vec![];
        let solids = rebuild(&part, &mut cache).0.unwrap();
        assert_eq!(solids.len(), 2);
        assert_eq!(step_text(&solids).matches("MANIFOLD_SOLID_BREP").count(), 2);
        for (operation, expected) in [
            ("union", 50000.),
            ("intersect", 4000.),
            ("subtract", 44000.),
            ("delete", 6000.),
            ("keep", 48000.),
        ] {
            op.operation = operation.into();
            part.push(op.clone());
            let (out, errors) = rebuild(&part, &mut cache);
            assert!(errors.iter().all(Option::is_none), "{operation} {errors:?}");
            let out = out.unwrap();
            assert_eq!(out.len(), 1);
            assert!((mesh(&out).volume() - expected).abs() < 0.1, "{operation}");
            part.pop();
        }
        op.operation = "split".into();
        op.plane = Plane::Top;
        op.offset = 5.;
        let mut part = vec![block(), op];
        let mut copy = Feature::new(Kind::Body, false, 2);
        copy.operation = "copy".into();
        copy.other = "Third".into();
        copy.p[0] = 100.;
        part.push(copy);
        let saved = from_text(&to_text(&part)).unwrap();
        assert_eq!(part, saved);
        let (out, errors) = rebuild(&saved, &mut cache);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let out = out.unwrap();
        assert_eq!(out.len(), 3);
        assert!(close(solid_mesh(&out["Main"]).volume(), 12000.));
        assert!(close(solid_mesh(&out["Punch"]).volume(), 36000.));
        assert!(close(mesh(&out).volume(), 60000.));
        assert_eq!(mesh(&out).bounds().unwrap().1[0], 160.);
    }
    #[test]
    fn patterns_cut_to_exact_depth_and_keep_blind_depth() {
        let mut base = block();
        base.amount = 12.;
        let mut seed = top_hole();
        seed.offset = 12.;
        seed.amount = 12.;
        for kind in [
            Kind::LinearPattern,
            Kind::TablePattern,
            Kind::CurvePattern,
            Kind::FillPattern,
        ] {
            let mut f = Feature::new(kind, false, 1);
            f.source = seed.name.clone();
            f.plane = Plane::Top;
            match kind {
                Kind::TablePattern => f.locations = vec![[20., 0., 0.], [40., 0., 0.]],
                Kind::CurvePattern => f.locations = vec![[20., 0., 0.], [20., 20., 0.]],
                Kind::FillPattern => f.p = [20., 20., 20., 20., 0., 0.],
                _ => {}
            }
            let count = if kind == Kind::FillPattern { 4. } else { 3. };
            let features = vec![base.clone(), seed.clone(), f];
            let restored = from_text(&to_text(&features)).unwrap();
            assert_eq!(restored, features);
            let (part, errors) = rebuild(&restored, &mut vec![]);
            assert!(errors.iter().all(Option::is_none), "{kind:?}: {errors:?}");
            let removed = 28800. - mesh(&part.unwrap()).volume();
            assert!(
                roughly(removed, count * PI * 9. * 12.),
                "{kind:?}: {removed}"
            );
        }
        let mut path = Feature::new(Kind::CurvePattern, false, 1);
        path.locations = vec![[10., 0., 0.], [10., 30., 0.]];
        assert_eq!(
            path.translations().unwrap(),
            [[10., 10., 0.], [10., 30., 0.]]
        );
        let mut pattern = Feature::new(Kind::LinearPattern, false, 1);
        pattern.source = seed.name.clone();
        pattern.suppressed = true;
        seed.suppressed = true;
        let mut part = vec![base, seed, pattern];
        restore_dependents(&mut part, 1);
        assert!(part.iter().all(|f| !f.suppressed));
    }

    #[test]
    fn driving_dimensions_survive_reload_and_reject_conflicts() {
        let mut base = block();
        base.shapes = vec![Shape::Poly(vec![[1., 2.], [8., 3.], [9., 7.], [2., 8.]])];
        base.relations = "x 0 0; y 0 0; h 0 1; v 1 2; h 2 3; v 3 0; dx 0 1 30; dy 1 2 15".into();
        base.solve_sketch().unwrap();
        assert!(close(volume(&[base.clone()]), 9000.));
        let mut part = from_text(&to_text(&[base])).unwrap();
        part[0].relations = part[0].relations.replace("30", "40");
        part[0].solve_sketch().unwrap();
        assert!(close(volume(&part), 12000.));
        let prev = part[0].shapes.clone();
        part[0].relations.push_str("; x 1 45");
        assert!(part[0].solve_sketch().is_err());
        assert_eq!(prev, part[0].shapes);
    }
    #[test]
    fn patterns_and_mirror_repeat_a_feature() {
        let mut line = Feature::new(Kind::LinearPattern, false, 1);
        line.source = "Hole1".into();
        line.count = 3;
        line.p = [15., 0., 0., 0., 0., 0.];
        let v = volume(&[block(), top_hole(), line]);
        assert!(roughly(48000. - v, 3. * PI * 9. * 8.), "{v}");

        let mut ring = Feature::new(Kind::CircularPattern, false, 1);
        ring.source = "Hole1".into();
        ring.count = 4;
        ring.p = [30., 20., 0., 2., 360., 0.];
        let mut hole = top_hole();
        hole.p[0] = 42.;
        hole.p[1] = 20.;
        let v = volume(&[block(), hole, ring]);
        assert!(roughly(48000. - v, 4. * PI * 9. * 8.), "{v}");

        let mut mirror = Feature::new(Kind::Mirror, false, 1);
        mirror.source = "Hole1".into();
        mirror.plane = Plane::Right;
        mirror.offset = 30.;
        let v = volume(&[block(), top_hole(), mirror]);
        assert!(roughly(48000. - v, 2. * PI * 9. * 8.), "{v}");
    }

    #[test]
    fn chamfer_and_fillet_trim_an_edge() {
        let (body, _) = rebuild(&[block()], &mut vec![]);
        let edges = straight_edges(&body.unwrap());
        assert_eq!(edges.len(), 12);
        let top_front = edges
            .iter()
            .find(|e| {
                e.iter()
                    .all(|p| p[1].abs() < 1e-6 && (p[2] - 20.).abs() < 1e-6)
            })
            .unwrap();
        let mut chamfer = Feature::new(Kind::Chamfer, false, 1);
        chamfer.edges = vec![*top_front];
        chamfer.amount = 2.;
        let v = volume(&[block(), chamfer.clone()]);
        assert!(close(48000. - v, 0.5 * 4. * 60.), "{v}");
        let mut fillet = chamfer;
        fillet.kind = Kind::Fillet;
        fillet.amount = 4.;
        let (part, errors) = rebuild(&[block(), fillet], &mut vec![]);
        assert!(errors.iter().all(Option::is_none), "{errors:?}");
        let part = part.unwrap();
        let shell = &part["Main"].boundaries()[0];
        assert_eq!(shell.len(), 7);
        assert_eq!(
            shell
                .face_iter()
                .filter(|f| matches!(f.surface(), Surface::NurbsSurface(_)))
                .count(),
            1
        );
        let v = mesh(&part).volume();
        assert!((48000. - v - (16. - PI * 4.) * 60.).abs() < 0.5, "{v}");
    }

    #[test]
    fn scale_and_move_act_on_the_body() {
        let mut scale = Feature::new(Kind::Scale, false, 1);
        scale.p[0] = 2.;
        assert!(close(volume(&[block(), scale]), 48000. * 8.));
        let mut shift = Feature::new(Kind::MoveBody, false, 1);
        shift.p = [100., 0., 0., 2., 90., 0.];
        let (body, errors) = rebuild(&[block(), shift], &mut vec![]);
        assert!(errors[1].is_none());
        let m = mesh(&body.unwrap());
        let (lo, hi) = m.bounds().unwrap();
        assert!(
            (lo[0] - 60.).abs() < 1e-6 && (hi[0] - 100.).abs() < 1e-6 && (hi[1] - 60.).abs() < 1e-6,
            "{lo:?} {hi:?}"
        );
        assert!(m.contains([80., 30., 10.]) && !m.contains([10., 10., 10.]));
        assert!((m.centroid()[2] - 10.).abs() < 1e-6);
        assert_eq!(
            mesh(&rebuild(&[block()], &mut vec![]).0.unwrap())
                .feature_edges(None)
                .len(),
            12
        );
    }
}
