//! Parametric design table. Common definitions apply to every named variant.
//! Variables and dimension bindings form a dependency graph, not a script.
use super::{Feature, Kind, Shape};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Debug, PartialEq)]
pub struct Design {
    pub source: String,
    pub active: String,
    pub material: String,
    pub density: f64,
}
pub type Snapshot = (Vec<Feature>, Design);
type Definitions = BTreeMap<String, String>;

#[derive(Default)]
struct Table {
    common: Definitions,
    variants: BTreeMap<String, Definitions>,
}

fn identifier(s: &str) -> bool {
    s.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_')
        && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

impl Table {
    fn parse(source: &str) -> Result<Self, String> {
        if source.len() > 65536 {
            return Err("Design table exceeds 64 KiB.".into());
        }
        let mut t = Self::default();
        let mut section = &mut t.common;
        for (i, line) in source.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let bad = |reason: &str| format!("Design line {}: {reason}", i + 1);
            if let Some(s) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
                let s = s.trim();
                if s.is_empty()
                    || s.len() > 100
                    || s.chars().any(char::is_control)
                    || t.variants.contains_key(s)
                {
                    return Err(bad("invalid or duplicate configuration name"));
                }
                if t.variants.len() >= 128 {
                    return Err(bad("at most 128 configurations"));
                }
                section = t.variants.entry(s.into()).or_default();
                continue;
            }
            let (name, expr) = line
                .split_once('=')
                .ok_or_else(|| bad("expected name = expression"))?;
            let (name, expr) = (name.trim(), expr.trim());
            if expr.is_empty()
                || expr.len() > 1024
                || name == "pi"
                || (!identifier(name)
                    && !name
                        .rsplit_once('.')
                        .is_some_and(|(n, k)| !n.is_empty() && identifier(k)))
            {
                return Err(bad("invalid dimension, variable or expression"));
            }
            if section.insert(name.into(), expr.into()).is_some() {
                return Err(bad("duplicate assignment"));
            }
        }
        if t.variants.is_empty() {
            t.variants.insert("Default".into(), Definitions::new());
        }
        // Every variant must assign the same driven dimensions. Otherwise a
        // switch would inherit the last value from a different configuration.
        let overridden: BTreeSet<_> = t
            .variants
            .values()
            .flat_map(|v| v.keys())
            .filter(|k| k.contains('.') && !t.common.contains_key(*k))
            .collect();
        for (name, v) in &t.variants {
            if let Some(key) = overridden.iter().find(|k| !v.contains_key(**k)) {
                return Err(format!(
                    "{name} needs a value for {key} or a common default."
                ));
            }
        }
        Ok(t)
    }
    fn resolve(&self, name: &str) -> Result<BTreeMap<String, f64>, String> {
        let mut defs = self.common.clone();
        defs.extend(
            self.variants
                .get(name)
                .ok_or_else(|| format!("Unknown configuration: {name}"))?
                .clone(),
        );
        let mut graph = Graph {
            defs: &defs,
            values: BTreeMap::new(),
            pending: BTreeSet::new(),
        };
        for k in defs.keys() {
            graph.eval(k, 0).map_err(|e| format!("{name} / {k}: {e}"))?;
        }
        Ok(graph.values)
    }
}

struct Graph<'a> {
    defs: &'a Definitions,
    values: BTreeMap<String, f64>,
    pending: BTreeSet<String>,
}
impl Graph<'_> {
    fn eval(&mut self, key: &str, depth: usize) -> Result<f64, String> {
        if key == "pi" {
            return Ok(std::f64::consts::PI);
        }
        if let Some(&v) = self.values.get(key) {
            return Ok(v);
        }
        if !self.pending.insert(key.into()) {
            return Err(format!("circular reference to {key}"));
        }
        let expr = self
            .defs
            .get(key)
            .ok_or_else(|| format!("unknown variable {key}"))?;
        let mut rest = expr.as_str();
        let value = self.expression(&mut rest, 0, depth + 1)?;
        if !rest.trim().is_empty() {
            return Err(format!("unexpected text: {rest}"));
        }
        self.pending.remove(key);
        self.values.insert(key.into(), value);
        Ok(value)
    }

    fn expression(&mut self, s: &mut &str, min: u8, depth: usize) -> Result<f64, String> {
        if depth > 48 {
            return Err("expression nesting limit reached".into());
        }
        *s = s.trim_start();
        let mut lhs = match s.as_bytes().first().copied() {
            Some(b'-' | b'+') => {
                let neg = s.starts_with('-');
                *s = &s[1..];
                let value = self.expression(s, 5, depth + 1)?;
                if neg { -value } else { value }
            }
            Some(b'(') => {
                *s = &s[1..];
                let v = self.expression(s, 0, depth + 1)?;
                *s = s.trim_start().strip_prefix(')').ok_or("missing ')'")?;
                v
            }
            Some(b'0'..=b'9' | b'.') => {
                let mut end = s
                    .bytes()
                    .take_while(|c| c.is_ascii_digit() || *c == b'.')
                    .count();
                if matches!(s.as_bytes().get(end), Some(b'e' | b'E')) {
                    end += 1;
                    if matches!(s.as_bytes().get(end), Some(b'+' | b'-')) {
                        end += 1
                    }
                    end += s[end..].bytes().take_while(u8::is_ascii_digit).count();
                }
                let v = s[..end].parse::<f64>().map_err(|_| "invalid number")?;
                *s = &s[end..];
                v
            }
            Some(b'`') => {
                let (name, rest) = s[1..]
                    .split_once('`')
                    .ok_or("unclosed dimension reference")?;
                *s = rest;
                self.eval(name, depth + 1)?
            }
            Some(c) if c.is_ascii_alphabetic() || c == b'_' => {
                let end = s
                    .bytes()
                    .take_while(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'.'))
                    .count();
                let name = &s[..end];
                *s = s[end..].trim_start();
                if let Some(rest) = s.strip_prefix('(') {
                    *s = rest;
                    let a = self.expression(s, 0, depth + 1)?;
                    let b = if let Some(rest) = s.trim_start().strip_prefix(',') {
                        *s = rest;
                        Some(self.expression(s, 0, depth + 1)?)
                    } else {
                        None
                    };
                    *s = s
                        .trim_start()
                        .strip_prefix(')')
                        .ok_or("missing ')' after function")?;
                    match (name, b) {
                        ("sqrt", None) => a.sqrt(),
                        ("abs", None) => a.abs(),
                        ("round", None) => a.round(),
                        ("floor", None) => a.floor(),
                        ("ceil", None) => a.ceil(),
                        ("sin", None) => a.to_radians().sin(),
                        ("cos", None) => a.to_radians().cos(),
                        ("tan", None) => a.to_radians().tan(),
                        ("atan2", Some(b)) => a.atan2(b).to_degrees(),
                        ("min", Some(b)) => a.min(b),
                        ("max", Some(b)) => a.max(b),
                        _ => {
                            return Err(format!(
                                "unknown function or wrong argument count: {name}"
                            ));
                        }
                    }
                } else {
                    self.eval(name, depth + 1)?
                }
            }
            _ => return Err("expected a number, variable or parenthesized expression".into()),
        };
        loop {
            if !lhs.is_finite() {
                return Err("non-finite result (check division and function domains)".into());
            }
            *s = s.trim_start();
            let Some(op) = s.as_bytes().first().copied() else {
                break;
            };
            let prec = match op {
                b'+' | b'-' => 1,
                b'*' | b'/' => 3,
                b'^' => 6,
                _ => break,
            };
            if prec < min {
                break;
            }
            *s = &s[1..];
            let rhs = self.expression(s, prec + u8::from(op != b'^'), depth + 1)?;
            lhs = match op {
                b'+' => lhs + rhs,
                b'-' => lhs - rhs,
                b'*' => lhs * rhs,
                b'/' => lhs / rhs,
                _ => lhs.powf(rhs),
            };
        }
        Ok(lhs)
    }
}

fn assign(f: &mut Feature, key: &str, v: f64) -> Result<(), String> {
    if v.abs() > 1e9 {
        return Err("value exceeds supported range".into());
    }
    let invalid = || format!("unsupported dimension or value: {}.{key} = {v}", f.name);
    if let Some(id) = key.strip_prefix("rule") {
        let i = id.parse::<usize>().map_err(|_| invalid())?;
        let mut rules = f
            .relations
            .split(';')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .collect::<Vec<_>>();
        let rule = rules.get_mut(i).ok_or_else(invalid)?;
        if !matches!(
            rule.split_whitespace().next(),
            Some("distance" | "angle" | "x" | "y" | "dx" | "dy")
        ) {
            return Err(invalid());
        }
        let (prefix, _) = rule.rsplit_once(char::is_whitespace).ok_or_else(invalid)?;
        *rule = format!("{prefix} {v}");
        f.relations = rules.join("; ");
        return Ok(());
    }
    if f.kind == Kind::Sweep && !f.locations.is_empty() {
        if key == "amount" {
            return Err(invalid());
        }
        if key == "twist" {
            f.p[4] = v;
            return Ok(());
        }
        if let Some((idx, axis)) = key.strip_prefix("path").and_then(|s| s.split_once('_')) {
            let i = idx.parse::<usize>().map_err(|_| invalid())?;
            let k = match axis {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                _ => return Err(invalid()),
            };
            if i >= f.locations.len() {
                return Err(invalid());
            }
            f.locations[i][k] = v;
            return Ok(());
        }
    }
    if f.kind == Kind::Member {
        let slot = match key {
            "width" if v > 0. => &mut f.p[1],
            "height" if v > 0. => &mut f.p[2],
            "wall" if v > 0. => &mut f.p[3],
            "roll" => &mut f.p[5],
            "suppressed" if v == 0. || v == 1. => {
                f.suppressed = v == 1.;
                return Ok(());
            }
            _ => {
                let (i, axis) = key
                    .strip_prefix("node")
                    .and_then(|s| s.split_once('_'))
                    .ok_or_else(invalid)?;
                let k = ["x", "y", "z"]
                    .iter()
                    .position(|a| *a == axis)
                    .ok_or_else(invalid)?;
                let i = i.parse::<usize>().map_err(|_| invalid())?;
                &mut f.locations.get_mut(i).ok_or_else(invalid)?[k]
            }
        };
        *slot = v;
        return Ok(());
    }
    if f.kind == Kind::Dome {
        match key {
            "height" if v > 0. => f.p[0] = v,
            "suppressed" if v == 0. || v == 1. => f.suppressed = v == 1.,
            _ => return Err(invalid()),
        }
        return Ok(());
    }
    if f.kind == Kind::Rib {
        match key {
            "amount" | "thickness" if v > 0. => f.amount = v,
            "depth" if v > 0. => f.p[0] = v,
            "suppressed" if v == 0. || v == 1. => f.suppressed = v == 1.,
            _ => return Err(invalid()),
        }
        return Ok(());
    }
    if f.kind == Kind::EdgeFlange {
        match key {
            "amount" | "height" if v > 0. => f.amount = v,
            "angle" if (1.0..=175.).contains(&v.abs()) => f.p[1] = v,
            "suppressed" if v == 0. || v == 1. => f.suppressed = v == 1.,
            _ => return Err(invalid()),
        }
        return Ok(());
    }
    if f.kind == Kind::SheetMetal {
        let slot = match key {
            "amount" | "width" if v > 0. => &mut f.amount,
            "thickness" if v > 0. => &mut f.p[0],
            "radius" if v > 0. => &mut f.p[1],
            "k_factor" if v > 0. && v <= 1. => &mut f.p[2],
            "flat" if v == 0. || v == 1. => &mut f.p[3],
            "suppressed" if v == 0. || v == 1. => {
                f.suppressed = v == 1.;
                return Ok(());
            }
            _ => {
                let (i, axis) = key
                    .strip_prefix("point")
                    .and_then(|s| s.split_once('_'))
                    .ok_or_else(invalid)?;
                let k = match axis {
                    "u" => 0,
                    "v" => 1,
                    _ => return Err(invalid()),
                };
                let i = i.parse::<usize>().map_err(|_| invalid())?;
                &mut f.locations.get_mut(i).ok_or_else(invalid)?[k]
            }
        };
        *slot = v;
        return Ok(());
    }
    match key {
        "amount"
            if v > 0.
                && matches!(
                    f.kind,
                    Kind::Extrude
                        | Kind::Hole
                        | Kind::Sweep
                        | Kind::Loft
                        | Kind::Fillet
                        | Kind::Chamfer
                        | Kind::Shell
                ) =>
        {
            f.amount = v
        }
        "amount" if f.kind == Kind::Revolve && v > 0. && v <= 360. => f.amount = v,
        "amount" if f.kind == Kind::Draft && v.abs() < 90. => f.amount = v,
        "offset"
            if f.kind.sketched()
                || matches!(f.kind, Kind::Hole | Kind::Mirror)
                || (f.kind == Kind::Body && f.operation == "split") =>
        {
            f.offset = v
        }
        "suppressed" if v == 0. || v == 1. => f.suppressed = v == 1.,
        "count"
            if v.fract() == 0.
                && (2.0..=200.).contains(&v)
                && matches!(
                    f.kind,
                    Kind::LinearPattern | Kind::CircularPattern | Kind::CurvePattern
                ) =>
        {
            f.count = v as usize
        }
        "diameter" if f.kind == Kind::Hole && v > 0. => f.p[2] = v,
        "hole_u" if f.kind == Kind::Hole => f.p[0] = v,
        "hole_v" if f.kind == Kind::Hole => f.p[1] = v,
        "factor" if f.kind == Kind::Scale && v > 0. => f.p[0] = v,
        "angle" if matches!(f.kind, Kind::MoveBody | Kind::CircularPattern) => f.p[4] = v,
        "pitch_u" | "pitch_v" | "width" | "height" if f.kind == Kind::FillPattern && v > 0. => {
            f.p[match key {
                "width" => 0,
                "height" => 1,
                "pitch_u" => 2,
                _ => 3,
            }] = v
        }
        "x" | "y" | "z" if matches!(f.kind, Kind::LinearPattern | Kind::MoveBody) => {
            f.p[match key {
                "x" => 0,
                "y" => 1,
                _ => 2,
            }] = v
        }
        _ => {
            let (i, field) = match key.split_once('_') {
                Some((n, k)) if n.starts_with('s') => {
                    (n[1..].parse::<usize>().map_err(|_| invalid())?, k)
                }
                _ => (0, key),
            };
            let shape = f.shapes.get_mut(i).ok_or("missing sketch profile")?;
            let slot = match (shape, field) {
                (Shape::Rect { w, .. }, "width") if v > 0. => w,
                (Shape::Rect { h, .. }, "height") if v > 0. => h,
                (
                    Shape::Rect { x, .. }
                    | Shape::Circle { x, .. }
                    | Shape::Ellipse { x, .. }
                    | Shape::Ngon { x, .. },
                    "x",
                ) => x,
                (
                    Shape::Rect { y, .. }
                    | Shape::Circle { y, .. }
                    | Shape::Ellipse { y, .. }
                    | Shape::Ngon { y, .. },
                    "y",
                ) => y,
                (
                    Shape::Circle { r, .. } | Shape::Slot { r, .. } | Shape::Ngon { r, .. },
                    "radius",
                ) if v > 0. => r,
                (Shape::Ellipse { rx, .. }, "rx") if v > 0. => rx,
                (Shape::Ellipse { ry, .. }, "ry") if v > 0. => ry,
                _ => return Err(invalid()),
            };
            *slot = v;
        }
    }
    Ok(())
}

impl Default for Design {
    fn default() -> Self {
        Self::new()
    }
}
impl Design {
    pub fn new() -> Self {
        Self {
            source: String::new(),
            active: String::new(),
            material: "Steel".into(),
            density: 7.85,
        }
    }
    pub fn names(&self) -> Vec<String> {
        Table::parse(&self.source)
            .map(|t| t.variants.into_keys().collect())
            .unwrap_or_default()
    }
    pub fn apply(&mut self, features: &mut [Feature]) -> Result<(), String> {
        if self.source.trim().is_empty() {
            if !self.active.is_empty() && self.active != "Default" {
                return Err("No named configurations.".into());
            }
            let (material, density) = (self.material.clone(), self.density);
            *self = Self::default();
            self.material = material;
            self.density = density;
            return Ok(());
        }
        let t = Table::parse(&self.source)?;
        if self.active.is_empty() {
            self.active = t.variants.keys().next().unwrap().clone()
        }
        let mut resolved = None;
        for name in t.variants.keys() {
            let values = t.resolve(name)?;
            let mut candidate = features.to_vec();
            for (dim, v) in values {
                let Some((label, key)) = dim.rsplit_once('.') else {
                    continue;
                };
                let f = candidate
                    .iter_mut()
                    .find(|f| f.name == label)
                    .ok_or_else(|| format!("Unknown feature: {label}"))?;
                assign(f, key, v).map_err(|e| format!("{name}: {e}"))?;
            }
            if *name == self.active {
                for f in &mut candidate {
                    f.solve_sketch()?;
                }
                resolved = Some(candidate)
            }
        }
        features.clone_from_slice(
            &resolved.ok_or_else(|| format!("Unknown configuration: {}", self.active))?,
        );
        Ok(())
    }

    pub fn check_edits(&self, features: &[Feature]) -> Result<(), String> {
        if self.source.is_empty() {
            return Ok(());
        }
        let mut resolved = features.to_vec();
        self.clone().apply(&mut resolved)?;
        if resolved != features {
            return Err(
                "A dimension is driven by the design table. Edit its equation instead.".into(),
            );
        }
        Ok(())
    }

    pub fn save(&self, features: &[Feature]) -> String {
        let body = super::to_text(features);
        format!(
            "RCADMODEL 4\n{}\n{}",
            serde_json::json!({
                "active": self.active,
                "source": self.source,
                "material": self.material,
                "density": self.density
            }),
            body
        )
    }

    pub fn load(text: &str) -> Result<Snapshot, String> {
        let mut design = Self::default();
        let mut body = text;
        if text.lines().next() == Some("RCADMODEL 4") {
            let (_, rest) = text.split_once('\n').ok_or("Missing design table.")?;
            let (header, rest) = rest.split_once('\n').ok_or("Missing feature history.")?;
            let v: serde_json::Value = serde_json::from_str(header).map_err(|e| e.to_string())?;
            design.active = v["active"].as_str().unwrap_or("").into();
            design.source = v["source"].as_str().unwrap_or("").into();
            design.material = v["material"].as_str().unwrap_or("Steel").into();
            design.density = v["density"]
                .as_f64()
                .filter(|d| *d > 0. && *d <= 30.)
                .unwrap_or(7.85);
            body = rest;
        }
        let mut features = super::from_text(body)?;
        design.apply(&mut features)?;
        Ok((features, design))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn precedence_units_dependencies_and_bad_tables() {
        let values=Table::parse("x=1.5e1 / (3+2)\ny= -2^2 + 2^3^2 + cos(60)*x\nBoss-Extrude1.amount = abs(-3)\nz=`Boss-Extrude1.amount` + 2").unwrap().resolve("Default").unwrap();
        assert!((values["y"] - 509.5).abs() < 1e-8);
        assert_eq!(values["z"], 5.);
        for source in [
            "a = a",
            "x=y\ny=z\nz=x",
            "v=missing",
            "x=1/0",
            "q=sqrt(-1)",
            "a=4\na=5",
            "a=1e+",
            "p=sin(",
            "x=2 3",
            "[A]\nBase.amount=2\n[B]\na=1",
            "[A]\n[A]",
        ] {
            let r = Table::parse(source).and_then(|t| t.resolve(t.variants.keys().next().unwrap()));
            assert!(r.is_err(), "{source}");
        }
    }
}
