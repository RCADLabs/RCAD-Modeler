// One driver per world translation axis. Datum points are stored in component
// coordinates, so rotating an instance also rotates its mate references.
use crate::{Assembly, Comp};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Mate {
    pub child: usize,
    pub parent: usize,
    pub gap: f64,
    pub points: [[f64; 3]; 3],
    mode: &'static str,
}
impl Mate {
    fn new(
        child: usize,
        parent: usize,
        mode: &str,
        gap: f64,
        points: [[f64; 3]; 3],
    ) -> Result<Self, String> {
        let mode = [
            "seat",
            "center",
            "point",
            "face",
            "concentric",
            "angle",
            "tangent",
            "distance_x",
            "distance_y",
            "distance_z",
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
        ]
        .into_iter()
        .find(|&m| m == mode)
        .ok_or("Unknown mate mode.")?;
        if !gap.is_finite()
            || ((mode.starts_with("limit_") || mode.starts_with("slot_")) && gap < 0.)
            || (matches!(mode, "point" | "center") && gap != 0.)
            || (mode == "gear" && gap == 0.)
            || !points.iter().flatten().all(|x| x.is_finite())
        {
            return Err("Invalid mate offset or reference.".into());
        }
        Ok(Self {
            child,
            parent,
            gap,
            points,
            mode,
        })
    }
    pub fn parse(row: &[&str]) -> Result<Self, String> {
        let ["M", child, parent, mode, gap, rest @ ..] = row else {
            return Err("Malformed mate.".into());
        };
        let bad = || "Invalid assembly mate.".to_string();
        let points = match *mode {
            "seat" | "center" | "gear" if rest.is_empty() => [[0.; 3]; 3],
            "width" | "path" if rest.len() == 1 => {
                serde_json::from_str::<[[f64; 3]; 3]>(rest[0]).map_err(|_| bad())?
            }
            "point" | "distance_x" | "distance_y" | "distance_z" | "face" | "concentric"
            | "angle" | "tangent" | "limit_x" | "limit_y" | "limit_z" | "slot_x" | "slot_y"
            | "slot_z" | "symmetric_x" | "symmetric_y" | "symmetric_z"
                if rest.len() == 1 =>
            {
                let two: [[f64; 3]; 2] = serde_json::from_str(rest[0]).map_err(|_| bad())?;
                [two[0], two[1], [0.; 3]]
            }
            _ => return Err(bad()),
        };
        Self::new(
            child.parse().map_err(|_| bad())?,
            parent.parse().map_err(|_| bad())?,
            mode,
            gap.parse().map_err(|_| bad())?,
            points,
        )
    }
    pub fn mode(self) -> &'static str {
        self.mode
    }
    pub fn datum(&self) -> bool {
        !matches!(self.mode, "seat" | "center" | "gear")
    }
    pub(crate) fn has_second_parent(self) -> bool {
        matches!(self.mode, "width" | "path")
    }
    fn symmetric_axis(self) -> Option<usize> {
        let axis = self.mode.strip_prefix("symmetric_")?;
        ["x", "y", "z"].iter().position(|&a| a == axis)
    }
    fn travel_axis(self) -> Option<usize> {
        let axis = self
            .mode
            .strip_prefix("limit_")
            .or_else(|| self.mode.strip_prefix("slot_"))?;
        ["x", "y", "z"].iter().position(|&a| a == axis)
    }
    fn drives(self, k: usize) -> bool {
        match self.mode {
            "gear" => false,
            "seat" => k == 2,
            "center" => k < 2,
            "point" | "face" | "concentric" | "angle" | "tangent" | "width" => true,
            "slot_x" | "slot_y" | "slot_z" | "symmetric_x" | "symmetric_y" | "symmetric_z" => true,
            _ => {
                self.travel_axis() == Some(k)
                    || self.mode == ["distance_x", "distance_y", "distance_z"][k]
            }
        }
    }
}

impl Assembly {
    pub fn set_mate(
        &mut self,
        child: usize,
        parent: usize,
        mode: &str,
        gap: f64,
    ) -> Result<(), String> {
        self.mate_points(child, parent, mode, gap, [[0.; 3]; 2])
    }
    pub fn mate_points(
        &mut self,
        child: usize,
        parent: usize,
        mode: &str,
        gap: f64,
        points: [[f64; 3]; 2],
    ) -> Result<(), String> {
        self.mate_points3(child, parent, mode, gap, [points[0], points[1], [0.; 3]])
    }
    fn mate_points3(
        &mut self,
        child: usize,
        parent: usize,
        mode: &str,
        gap: f64,
        points: [[f64; 3]; 3],
    ) -> Result<(), String> {
        let old = self.mates.clone();
        if mode == "clear" {
            self.mates.retain(|m| m.child != child);
        } else {
            let next = Mate::new(child, parent, mode, gap, points)?;
            self.mates.retain(|m| m.child != child || m.mode != mode);
            self.mates.push(next);
        }
        if let Err(e) = self.solve_mates() {
            self.mates = old;
            return Err(e);
        }
        Ok(())
    }
    /// Center the child datum at the midpoint of two parent datum points.
    pub fn width_mate(
        &mut self,
        child: usize,
        parent: usize,
        child_point: [f64; 3],
        first: [f64; 3],
        second: [f64; 3],
    ) -> Result<(), String> {
        self.mate_points3(child, parent, "width", 0., [child_point, first, second])
    }
    /// Keep the child datum on the straight segment between two parent datum points.
    pub fn path_mate(
        &mut self,
        child: usize,
        parent: usize,
        child_point: [f64; 3],
        first: [f64; 3],
        second: [f64; 3],
    ) -> Result<(), String> {
        self.mate_points3(child, parent, "path", 0., [child_point, first, second])
    }
    pub fn face_mate(
        &mut self,
        child: usize,
        parent: usize,
        child_face: usize,
        parent_face: usize,
        gap: f64,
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
        // World direction of a local normal: the difference of two transformed
        // points, so a frame's translation cancels.
        let world = |c: &Comp, f: &crate::model::PlaneFace| {
            let tip = std::array::from_fn(|k| f.point[k] + f.normal[k]);
            let (a, b) = (c.local_offset(f.point), c.local_offset(tip));
            std::array::from_fn::<f64, 3, _>(|k| b[k] - a[k])
        };
        let (cn, pn) = (
            world(&self.comps[child], &cf),
            world(&self.comps[parent], &pf),
        );
        if cn.iter().zip(pn).map(|(a, b)| a * b).sum::<f64>() > -0.999 {
            self.comps[child].align_to(cf.normal, pn.map(|x| -x));
        }
        // Datums stay in component coordinates, so they follow later moves and turns.
        let child_local = cf.point;
        let parent_local = std::array::from_fn(|k| pf.point[k] + pf.normal[k] * gap);
        let done = self.mate_points(child, parent, "face", 0., [child_local, parent_local]);
        if done.is_err() {
            self.comps[child] = before;
        }
        done
    }
    pub fn concentric_mate(&mut self, child: usize, parent: usize) -> Result<(), String> {
        self.concentric_mate_with(child, parent, None, None)
    }
    /// Align two cylinder axes. A cylinder is named by its index in `Comp::cylinders`, which
    /// finds every hole and boss; without one the part's own cylinder is used, which works for a
    /// part that is a single bar or pin.
    pub fn concentric_mate_with(
        &mut self,
        child: usize,
        parent: usize,
        child_cylinder: Option<usize>,
        parent_cylinder: Option<usize>,
    ) -> Result<(), String> {
        if child >= self.comps.len() || parent >= self.comps.len() || child == parent {
            return Err("Choose two different components.".into());
        }
        let before = self.comps[child].clone();
        let pick = |c: &Comp, which: Option<usize>, who: &str| match which {
            None => c
                .cylinder()
                .ok_or(format!("The {who} has no cylindrical face to mate.")),
            Some(i) => {
                let all = c.cylinders();
                all.get(i).map(|c| (c.axis, c.point)).ok_or(format!(
                    "The {who} has {} cylinders; number {i} does not exist.",
                    all.len()
                ))
            }
        };
        let (ca, cp) = pick(&self.comps[child], child_cylinder, "child")?;
        let (pa, pp) = pick(&self.comps[parent], parent_cylinder, "parent")?;
        let (cw, pw) = (
            self.comps[child].local_dir(ca),
            self.comps[parent].local_dir(pa),
        );
        if cw.iter().zip(pw).map(|(a, b)| a * b).sum::<f64>().abs() < 0.999 {
            let same = cw.iter().zip(pw).map(|(a, b)| a * b).sum::<f64>() >= 0.;
            self.comps[child].align_to(ca, if same { pw } else { pw.map(|x| -x) });
            let _ = cw;
        }
        // Slide the child so its axis meets the parent axis at the closest approach.
        // The datum is local, so it follows later moves and turns of either part.
        // The child keeps the position along the axis that it has now.
        let (c, p) = (&self.comps[child], &self.comps[parent]);
        let (cwp, pwp) = (c.local_offset(cp), p.local_offset(pp));
        let along = (0..3)
            .map(|k| (c.pos[k] + cwp[k] - p.pos[k] - pwp[k]) * pw[k])
            .sum::<f64>();
        let parent_local = [
            pp[0] + pa[0] * along,
            pp[1] + pa[1] * along,
            pp[2] + pa[2] * along,
        ];
        let done = self.mate_points(child, parent, "concentric", 0., [cp, parent_local]);
        if done.is_err() {
            self.comps[child] = before;
        }
        done
    }

    pub fn solve_mates(&mut self) -> Result<(), String> {
        if self.mates.is_empty() {
            return Ok(());
        }
        let n = self.comps.len();
        // A gear mate turns the child opposite to the parent by the ratio kept in the gap.
        // Repeating n times settles any chain of gears before the datums are solved.
        let gears: Vec<_> = self
            .mates
            .iter()
            .filter(|m| m.mode == "gear")
            .copied()
            .collect();
        for _ in 0..n {
            for m in &gears {
                if m.parent >= n || m.child >= n || m.parent == m.child {
                    return Err("Invalid gear mate.".into());
                }
                self.comps[m.child].angle = -m.gap * self.comps[m.parent].angle;
            }
        }
        let mut positions: Vec<_> = self.comps.iter().map(|c| c.pos).collect();
        let mut bounds = vec![None; n];
        for k in 0..3 {
            let mut children = vec![Vec::new(); n];
            let mut driven = vec![false; n];
            for &m in self.mates.iter().filter(|m| m.drives(k)) {
                if m.parent >= n || m.child >= n || driven[m.child] || !m.gap.is_finite() {
                    return Err(
                        "Invalid mate or axis already driven. Release the conflicting mate first."
                            .into(),
                    );
                }
                driven[m.child] = true;
                children[m.parent].push(m);
                for i in [m.child, m.parent] {
                    if !m.datum() && bounds[i].is_none() {
                        let c = &self.comps[i];
                        let (lo, hi) = c
                            .placed()
                            .bounds()
                            .ok_or("A mate needs two nonempty components.")?;
                        bounds[i] = Some((
                            std::array::from_fn::<_, 3, _>(|k| lo[k] - c.pos[k]),
                            std::array::from_fn::<_, 3, _>(|k| hi[k] - c.pos[k]),
                        ));
                    }
                }
            }
            let mut ready: Vec<_> = (0..n).filter(|&i| !driven[i]).collect();
            let mut processed = 0;
            while let Some(i) = ready.pop() {
                processed += 1;
                for m in &children[i] {
                    let delta = if m.datum() {
                        if m.mode == "width" {
                            let mid = (self.comps[i].local_offset(m.points[1])[k]
                                + self.comps[i].local_offset(m.points[2])[k])
                                * 0.5;
                            mid - self.comps[m.child].local_offset(m.points[0])[k]
                        } else {
                            let offset = self.comps[i].local_offset(m.points[1])[k]
                                - self.comps[m.child].local_offset(m.points[0])[k];
                            if m.symmetric_axis() == Some(k) {
                                let child_offset = self.comps[m.child].local_offset(m.points[0])[k];
                                let parent_offset = self.comps[i].local_offset(m.points[1])[k];
                                positions[m.child][k] =
                                    2. * m.gap - positions[i][k] - parent_offset - child_offset;
                                ready.push(m.child);
                                continue;
                            }
                            match m.travel_axis() {
                                Some(axis) if axis == k => {
                                    let travel = positions[m.child][k] - (positions[i][k] + offset);
                                    offset + travel.clamp(-m.gap, m.gap)
                                }
                                Some(_) => offset,
                                None if m.symmetric_axis().is_some() => offset,
                                None => offset + m.gap,
                            }
                        }
                    } else {
                        let (pl, ph) = bounds[i].unwrap();
                        let (cl, ch) = bounds[m.child].unwrap();
                        if m.mode == "center" {
                            (pl[k] + ph[k] - cl[k] - ch[k]) * 0.5
                        } else {
                            ph[k] - cl[k] + m.gap
                        }
                    };
                    positions[m.child][k] = positions[i][k] + delta;
                    if !positions[m.child].iter().all(|v| v.is_finite()) {
                        return Err("Mate produces invalid coordinates.".into());
                    }
                    ready.push(m.child);
                }
            }
            if processed != n {
                return Err("This mate would create a circular dependency.".into());
            }
        }
        for (c, p) in self.comps.iter_mut().zip(positions) {
            c.pos = p;
        }
        // A path mate keeps the child datum on the straight segment between two parent points.
        let paths: Vec<_> = self
            .mates
            .iter()
            .filter(|m| m.mode == "path")
            .copied()
            .collect();
        for _ in 0..n {
            for m in &paths {
                if m.parent >= n || m.child >= n || m.parent == m.child {
                    return Err("Invalid path mate.".into());
                }
                let p1 = self.comps[m.parent].local_offset(m.points[1]);
                let p2 = self.comps[m.parent].local_offset(m.points[2]);
                let dir = std::array::from_fn::<_, 3, _>(|k| p2[k] - p1[k]);
                let len2: f64 = dir.iter().map(|d| d * d).sum();
                if len2 <= 1e-12 {
                    return Err("A path needs two distinct points.".into());
                }
                let p1w = std::array::from_fn::<_, 3, _>(|k| self.comps[m.parent].pos[k] + p1[k]);
                let cdw = std::array::from_fn::<_, 3, _>(|k| {
                    self.comps[m.child].pos[k] + self.comps[m.child].local_offset(m.points[0])[k]
                });
                let t =
                    ((0..3).map(|k| (cdw[k] - p1w[k]) * dir[k]).sum::<f64>() / len2).clamp(0., 1.);
                for k in 0..3 {
                    self.comps[m.child].pos[k] += p1w[k] + dir[k] * t - cdw[k];
                }
            }
        }
        Ok(())
    }

    pub fn remove_component(&mut self, i: usize) -> Comp {
        self.mates.retain_mut(|m| {
            if m.child == i || m.parent == i {
                return false;
            }
            if m.child > i {
                m.child -= 1;
            }
            if m.parent > i {
                m.parent -= 1;
            }
            true
        });
        self.selected = None;
        self.target = self.target.saturating_sub(usize::from(self.target >= i));
        self.comps.remove(i)
    }
}
