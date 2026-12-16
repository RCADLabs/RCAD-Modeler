//! Weldment cut list: group a body's straight structural edges into members
//! by length and direction, merge collinear spans, and quantify the material.
use super::{Feature, TriMesh};

#[derive(Debug, Clone, PartialEq)]
pub struct Member {
    pub count: usize,
    pub length: f64,
    pub total: f64,
}

fn rounded(v: [f64; 3]) -> [i64; 3] {
    v.map(|x| (x * 1000.).round() as i64)
}

/// Straight structural edges as members. Edges on the same axis and within
/// 0.05 mm of the same length are one member; spans that are collinear and
/// touch merge into a single piece, so a beam split by a joint stays whole.
pub fn cut_list(tri: &TriMesh) -> Vec<Member> {
    // Pass 1: merge collinear, touching spans that share a line into pieces.
    // Pass 2: group pieces by direction and length into cut-list members.
    type LineKey = ([i64; 3], i64, i64, i64);
    let mut lines: Vec<(LineKey, usize, Vec<(f64, f64)>)> = Vec::new();
    for e in tri.feature_edges(None) {
        let (a, b) = (e[0], e[1]);
        let mut v = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if length < 1e-6 {
            continue;
        }
        if v[0] < 0. || (v[0] == 0. && v[1] < 0.) || (v[0] == 0. && v[1] == 0. && v[2] < 0.) {
            v = v.map(|x| -x);
        }
        let dir = rounded(v.map(|x| x / length));
        let axis = (0..3).max_by_key(|&k| dir[k].abs()).unwrap_or(0);
        let mid = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2., (a[2] + b[2]) / 2.];
        let key: LineKey = (
            dir,
            axis as i64,
            (mid[(axis + 1) % 3] * 10.).round() as i64,
            (mid[(axis + 2) % 3] * 10.).round() as i64,
        );
        let (start, end) = {
            let (a, b) = (a[axis], b[axis]);
            (a.min(b), a.max(b))
        };
        if let Some((_, _, runs)) = lines.iter_mut().find(|(k, _, _)| *k == key) {
            runs.push((start, end));
        } else {
            lines.push((key, axis, vec![(start, end)]));
        }
    }
    let mut pieces: Vec<([i64; 3], f64)> = Vec::new();
    for ((dir, _, _, _), _, mut runs) in lines {
        runs.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for (start, end) in runs {
            if let Some(last) = merged.last_mut()
                && start - last.1 < 1e-3
            {
                last.1 = end.max(last.1);
            } else {
                merged.push((start, end));
            }
        }
        for (start, end) in merged {
            pieces.push((dir, end - start));
        }
    }
    let mut members: Vec<(Member, [i64; 3], i64)> = Vec::new();
    for (dir, length) in pieces {
        let len_key = (length / 0.05).round() as i64;
        if let Some((m, _, _)) = members
            .iter_mut()
            .find(|(_, d, k)| *d == dir && *k == len_key)
        {
            m.count += 1;
            m.total += length;
        } else {
            members.push((
                Member {
                    count: 1,
                    length,
                    total: length,
                },
                dir,
                len_key,
            ));
        }
    }
    members.into_iter().map(|(m, _, _)| m).collect()
}
pub fn cut_list_csv(f: &Feature, tri: &TriMesh) -> String {
    let members = cut_list(tri);
    let mut out = String::from("Item,Profile,Qty,Length each (mm),Total length (mm)\n");
    for (i, m) in members.iter().enumerate() {
        out += &format!(
            "{},\"{}\",{},{:.3},{:.3}\n",
            i + 1,
            f.other.replace('"', "\"\""),
            m.count,
            m.length,
            m.total
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cube() -> TriMesh {
        let mut tri = TriMesh::default();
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
    #[test]
    fn groups_cube_edges_into_length_members() {
        let tri = cube();
        assert!((tri.volume() - 48000.).abs() < 1e-6);
        let mut members = cut_list(&tri);
        members.sort_by(|a, b| a.length.total_cmp(&b.length));
        assert_eq!(members.len(), 3, "{members:?}");
        for (m, expected) in members.iter().zip([20., 40., 60.]) {
            assert_eq!(m.count, 4);
            assert!((m.length - expected).abs() < 1e-6, "{m:?}");
            assert!((m.total - 4. * expected).abs() < 1e-6);
        }
    }
}
