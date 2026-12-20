//! Native document readers. Geometry is a reference mesh, never an editable source file.
use super::{Assembly, Comp, TriMesh};
use cadmpeg_ir::{Codec, DecodeOptions, Storage};
use std::{io::Read, path::Path};

pub fn ext(path: &Path) -> String {
    path.extension()
        .unwrap_or_default()
        .to_string_lossy()
        .to_ascii_lowercase()
}
pub fn foreign(path: &Path) -> bool {
    matches!(
        ext(path).as_str(),
        "sldprt" | "sldasm" | "slddrw" | "step" | "stp"
    )
}

pub fn geometry(path: &Path) -> Result<Assembly, String> {
    std::panic::catch_unwind(|| read_model(path))
        .map_err(|_| "CAD decoder failed on this model.")?
}
fn read_model(path: &Path) -> Result<Assembly, String> {
    let mut file = std::fs::File::open(path).map_err(|e| e.to_string())?;
    let opts = DecodeOptions::default();
    let format = ext(path);
    let decoded = match format.as_str() {
        "step" | "stp" => {
            let mut bytes = Vec::new();
            file.read_to_end(&mut bytes).map_err(|e| e.to_string())?;
            let header = &bytes[..bytes.len().min(4096)];
            // Truck writes a geometry-resource number rather than its declared AP214 schema.
            let old = b"FILE_SCHEMA(('ISO-10303-042'))";
            if header.windows(5).any(|w| w == b"truck")
                && let Some(i) = header.windows(old.len()).position(|w| w == old)
            {
                bytes.splice(
                    i..i + old.len(),
                    b"FILE_SCHEMA(('AUTOMOTIVE_DESIGN'))".iter().copied(),
                );
            }
            cadmpeg_codec_step::StepCodec::default().decode(&mut std::io::Cursor::new(bytes), &opts)
        }
        "sldprt" | "sldasm" => cadmpeg_codec_sldprt::SldprtCodec.decode(&mut file, &opts),
        _ => return Err("Expected a SOLIDWORKS part, assembly or STEP model.".into()),
    }
    .map_err(|e| e.to_string())?;
    let ir = decoded.ir();
    let mut asm = Assembly::default();
    let single_embed = format == "sldasm"
        && ir.model.occurrences.len() == 1
        && ir
            .model
            .product_definitions
            .iter()
            .any(|d| matches!(d.storage, Storage::Embedded));
    if format == "sldasm" && !single_embed && !ir.model.occurrences.is_empty() {
        for occ in &ir.model.occurrences {
            if occ.suppressed == Some(true) {
                continue;
            }
            let resolve = || -> Result<Comp, String> {
                let def = ir
                    .model
                    .product_definitions
                    .iter()
                    .find(|d| d.id == occ.prototype)
                    .ok_or("Unresolved assembly instance.")?;
                let Storage::External(doc) = &def.storage else {
                    return Err(
                        "Embedded or nested components need a different assembly reader.".into(),
                    );
                };
                let leaf = Path::new(doc.path.as_ref().ok_or("No component path.")?.as_str())
                    .file_name()
                    .ok_or("No component name.")?;
                let local = path.with_file_name(leaf);
                if ext(&local) != "sldprt" {
                    return Err(format!("Unsupported subassembly: {}", local.display()));
                }
                let mut c = Comp::load(&local).map_err(|e| format!("{}: {e}", local.display()))?;
                c.frame = occ.transform.map(|m| m.affine_rows());
                c.visible = occ.visible.unwrap_or(true);
                Ok(c)
            };
            match resolve() {
                Ok(c) => asm.comps.push(c),
                Err(e) => asm.missing.push(e),
            }
        }
        if asm.comps.is_empty() && !asm.missing.is_empty() {
            return Err(asm.missing.join("; "));
        }
        if !asm.comps.is_empty() {
            return Ok(asm);
        }
    }
    let mut tri = TriMesh::default();
    for t in &ir.model.tessellations {
        if t.state.is_some() {
            continue;
        }
        let base = tri.points.len();
        tri.points.extend(t.vertices().iter().map(|v| {
            let p = v.as_raw();
            [p.x, p.y, p.z]
        }));
        tri.tris
            .extend(t.triangles().iter().map(|t| t.map(|i| base + i as usize)));
    }
    if tri.tris.is_empty() {
        let mut tess = cadmpeg_tessellate::Tessellator::new(ir, Default::default());
        for face in &ir.geometry.faces {
            let f = tess
                .face(&face.id)
                .map_err(|e| format!("Face tessellation failed: {e:?}"))?;
            let base = tri.points.len();
            tri.points
                .extend(f.positions.iter().map(|p| [p.x, p.y, p.z]));
            tri.tris
                .extend(f.triangles.iter().map(|t| t.map(|i| base + i)));
        }
    }
    if tri.tris.is_empty() || tri.tris.iter().flatten().any(|&i| i >= tri.points.len()) {
        return Err("No usable 3D geometry in this configuration.".into());
    }
    asm.comps.push(Comp {
        variant: None,
        density: 7.85,
        path: std::path::absolute(path).map_err(|e| e.to_string())?,
        name: path
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned(),
        pos: [0.; 3],
        axis: 2,
        angle: 0.,
        visible: true,
        blast: [0.; 3],
        frame: if single_embed {
            ir.model.occurrences[0].transform.map(|t| t.affine_rows())
        } else {
            None
        },
        tri,
    });
    Ok(asm)
}

// Modern SOLIDWORKS local streams have nibble-swapped names and raw DEFLATE data.
pub fn previews(path: &Path) -> Result<Vec<(String, Vec<u8>)>, String> {
    let data = std::fs::read(path).map_err(|e| e.to_string())?;
    if data.starts_with(&[0xd0, 0xcf, 0x11, 0xe0, 0xa1, 0xb1, 0x1a, 0xe1])
        && let Some(i) = data.windows(8).position(|w| w == b"\x89PNG\r\n\x1a\n")
        && let Some(end) = data[i..].windows(8).position(|w| w == b"IEND\xaeB\x60\x82")
    {
        return Ok(vec![(
            "Legacy preview".into(),
            data[i..i + end + 8].to_vec(),
        )]);
    }
    let mut sheets = vec![];
    let mut preview = None;
    let mut remaining = 64usize << 20;
    for (i, h) in data
        .windows(26)
        .enumerate()
        .filter(|(_, h)| h.starts_with(&[20, 0, 6, 0, 8, 0]))
    {
        let len = u32::from_le_bytes(h[14..18].try_into().unwrap()) as usize;
        let n = u16::from_le_bytes(h[22..24].try_into().unwrap()) as usize;
        if n > 128 {
            continue;
        }
        let start = i + 26 + n;
        let Some(bytes) = data.get(start..start + len) else {
            continue;
        };
        let name = data[i + 26..start]
            .iter()
            .map(|x| x.rotate_left(4) as char)
            .collect::<String>();
        if name != "PreviewPNG" && !name.starts_with("Images/Sheet_") {
            continue;
        }
        let mut png = vec![];
        let result = flate2::read::DeflateDecoder::new(bytes)
            .take(remaining as u64)
            .read_to_end(&mut png);
        remaining -= png.len();
        if result.is_ok() && png.starts_with(b"\x89PNG\r\n\x1a\n") {
            if name == "PreviewPNG" {
                preview = Some((name, png))
            } else {
                sheets.push((name, png))
            }
        }
        if remaining == 0 {
            break;
        }
    }
    if sheets.is_empty() {
        sheets.extend(preview)
    }
    if sheets.is_empty() {
        return Err("No embedded PNG sheets or preview found.".into());
    }
    sheets.sort_by_key(|(s, _)| {
        s.rsplit('_')
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap_or_default()
    });
    Ok(sheets)
}
