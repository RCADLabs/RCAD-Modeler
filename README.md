<p align="center">
  <img src="assets/icon-256.png" width="128" height="128" alt="RCAD Modeler logo: a teal isometric cube with a round hole above an orange dimension line">
</p>

<h1 align="center">RCAD Modeler</h1>

<p align="center">
  <b>A parametric part modeler, written in Rust.</b><br>
  Sketch, extrude, revolve, cut, pattern and assemble. Edit any step in the feature tree and the part rebuilds.<br>
  Reads SOLIDWORKS and STEP files as reference geometry. Offline, with no account.
</p>

<p align="center">
  <img alt="100% Rust" src="https://img.shields.io/badge/100%25-Rust-b7410e?style=flat-square&logo=rust">
  <img alt="Windows 10 and 11" src="https://img.shields.io/badge/Windows-10%20%C2%B7%2011-2f7bf5?style=flat-square">
  <img alt="License: Apache-2.0" src="https://img.shields.io/badge/license-Apache--2.0-3a3a3a?style=flat-square">
  <img alt="Status: early alpha" src="https://img.shields.io/badge/status-early%20alpha-d69e2e?style=flat-square">
</p>

<p align="center">
  <a href="#get-started"><b>Get started</b></a> ·
  <a href="#features">Features</a> ·
  <a href="#everything-in-the-box">Everything in the box</a> ·
  <a href="#built-for-agents">Agents</a> ·
  <a href="#downloads">Downloads</a> ·
  <a href="#under-the-hood">Under the hood</a>
</p>

<br>

<p align="center">
  <img src="docs/images/modeler-window.png" alt="RCAD Modeler with a part open: the command bar, the feature tree and the model" width="100%">
  <br>
  <sub>A part in the window, with the tabbed command bar, the feature tree and the view toolbar.</sub>
</p>

<br>

<table>
  <tr>
    <td width="25%" valign="top">
      <h3>🧱 Parametric</h3>
      Every step is a feature. Double-click one to change its numbers, or suppress it, reorder it, roll back to it, or undo it.
    </td>
    <td width="25%" valign="top">
      <h3>🔩 Assemblies</h3>
      Place saved parts, check them for interference, and get a bill of materials with mass.
    </td>
    <td width="25%" valign="top">
      <h3>📂 Reads SOLIDWORKS</h3>
      Open <code>.sldprt</code>, <code>.sldasm</code> and STEP files as reference geometry to measure against or assemble with.
    </td>
    <td width="25%" valign="top">
      <h3>🤖 Agent-ready</h3>
      An MCP server lets an agent build, inspect, render and export parts, headless or in your open window.
    </td>
  </tr>
</table>

<br>

## Features

Every screenshot below was made by an agent calling the MCP tools, then rendered by the app.

<table>
  <tr>
    <td width="50%" valign="top">
      <img src="docs/images/plate.png" alt="A rectangular plate with three holes and a chamfer" width="100%">
      <br>
      <sub>A plate: extruded base, a hole, a linear pattern of three, and a chamfer.</sub>
      <h3>Sketch, extrude, pattern</h3>
      Draw lines, rectangles, circles, slots, polygons and ellipses with typed sizes. Extrude, revolve, loft or sweep them as bosses or cuts. Repeat a boss, cut or hole in a line, around an axis, on a grid, along a polyline or at specified points.
    </td>
    <td width="50%" valign="top">
      <img src="docs/images/shaft.png" alt="A stepped shaft made by revolving a profile" width="100%">
      <br>
      <sub>A stepped shaft from one revolved profile.</sub>
      <h3>Revolve and loft</h3>
      Revolve a profile about either sketch axis through a full turn or part of one. Loft through a series of independent profiles, or taper a single profile to a scaled, shifted copy.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <img src="docs/images/box.png" alt="A hollow box made with the shell feature" width="100%">
      <br>
      <sub>An extruded block, hollowed with Shell.</sub>
      <h3>Holes, shell, draft</h3>
      The hole wizard makes simple, counterbore and countersink holes. Shell hollows a block, and draft tapers its walls.
    </td>
    <td width="50%" valign="top">
      <img src="docs/images/assembly.png" alt="A plate and a shaft placed together in an assembly" width="100%">
      <br>
      <sub>Two saved parts placed in an assembly.</sub>
      <h3>Assemble and check</h3>
      Insert parts, move and turn them, check for interference and export a bill of materials. Assemblies save as <code>.rcada</code>.
    </td>
  </tr>
</table>

## Everything in the box

| Area | What's there |
|------|--------------|
| **Sketch** | Line (`L`), corner rectangle (`R`), circle (`C`), straight slot, polygon, ellipse. Every size can be typed and is shown on the sketch. Per shape: round (sketch fillet), offset, mirror, copy. Open spline, parabola and hyperbola tools draw reference curves that never become part of a solid. The Trim tool cuts a line, or a closed profile, back to the nearest crossings on each side of your click, and **Join open lines** turns pieces that meet end to end back into a profile. Centre lines also trim and extend: each end can be cut back to the nearest sketch edge that crosses the line, or grown along the line to the first edge it reaches. A shape inside another is a hole |
| **Features** | Extruded, revolved, lofted and swept boss and cut. Hole wizard (simple, counterbore, countersink, tapped, and a far-side counterbore that steps a through hole from its back face). Fillet and chamfer on straight outside edges (supported fillets are one true cylindrical face; inside corners are not rounded yet). Linear, circular, table, polyline and rectangular fill patterns. Mirror. Shell and draft. Scale and move body. Sheet-metal base flange with bends, a flattened state and a flat-pattern DXF. Structural members with mitred ends and a cut list. Ribs that build a straight thin wall from a drawn line. A material library that drives mass, the BOM and the title block |
| **Bodies** | Create named solids, copy or move them, split on a plane, combine, intersect, subtract, delete or keep. STEP preserves separate solids |
| **Configurations** | Named part sizes, equations, linked feature dimensions and suppression. Select a different size for each instance in an assembly |
| **Edit** | Double-click a feature to change it. Right-click to suppress, move up or down, roll back or delete. `Ctrl+Z` and `Ctrl+Y` |
| **Evaluate** | Mass properties at any density, interference check, bill of materials |
| **Assemblies** | Insert saved parts, place and turn them, hide them, or link them with seat, center, datum-point and face-to-face mates. Saved as `.rcada`
| **Import** | SOLIDWORKS parts and assemblies, STEP. They open as reference meshes you can place, copy and export |
| **Export** | STEP and STL for parts, STL and DXF for assemblies, a DXF drawing sheet with front, top, right and isometric views, overall dimensions and a title block |
| **View** | Drag rotates (middle button while sketching), `Ctrl`+middle or right drag pans, the wheel zooms, `F` fits |
| **Agents** | MCP server, headless or bridged to the open window |

> [!NOTE]
**Face editing.** Move Face pushes a flat face along its normal; Shell leaves any set of flat faces open with mitred walls; Draft tilts flat faces about a neutral plane; Thicken turns a flat face into a new body; Heal Edges merges coplanar faces. These need a flat-faced body with straight edges.

**Derived parts and utilities.** Insert Part adds the bodies of a saved part, or an STL mesh rebuilt as flat faces, to the part you are working on. The hole wizard sizes holes from an ISO metric table (M3 to M24) or a Unified inch table (#4 to 3/4, UNC); inch sizes are converted to millimetres. Costing gives a machined-from-block estimate with a rough carbon and energy figure. The interference check reports the exact shared volume.

**Simulation, CAM and mold.** The Simulation panel runs a linear static brick study (hold one box face, load another). The Manufacturing panel generates 3-axis raster G-code. The Mold panel cuts a shrunk part out of an oversized block and splits the cavity into core and cavity STEP files.

**Combining bodies.** In **Bodies**, select a target and a tool, then choose union, subtract or intersect. Planar faces can overlap or meet flush. An edge or point alone does not make a solid joint. For tricky curved intersections, **Use faceted Boolean** converts both inputs to planar faces at the chosen chord tolerance. This also changes the STEP geometry. Turn it off to keep the original curves on rebuild.

> **Early alpha, and a small kernel.** Curved sweeps use sampled paths. Shells, face drafts, face moves, thicken and heal work on flat-faced bodies with straight edges. There is no general shell, rib, face draft or 3D sketch solver beyond those. Structural members are straight pieces with mitred or square ends: no library profiles, end trims against other bodies, gussets or weld beads. Sheet metal covers a single base flange profile: edge flanges run the full width at the two profile ends only, and there are no hems, reliefs or unfolding of later cuts. The planar solver works on points and fixed-radius circles. Parallel outside edges of a convex right prism can take a true circular fillet. Other supported straight-edge blends use 32 strips. Point mates use local coordinates. Face and concentric mates turn the part to face or line up, then move it into place. Two other mates use bounding boxes: seat follows the top in Z, and center aligns X/Y. They do not track individual faces or cylindrical axes. Imported SOLIDWORKS and STEP geometry is reference only: you can place and export it, not edit its history.

Open `samples/web.rcadm` to try the sketch solver. Select the polygon to see point IDs. **Solve and check** reports free coordinates and redundant constraints. The design table drives the triangular profile’s base and height; a second profile locates the bore.

### Follow a bend through an assembly

Open `samples/datum.rcada`. The base loft passes through three square profiles. The bent part follows a cubic path and twists 30° along its length. Rotate the base about Z. Its attachment point moves and the bend follows, keeping its own orientation. Edit the source parts in `transition.rcadm` and `bend.rcadm`.

Open `samples/plate-section.rcadd` and choose **Make Drawing**. Section A-A cuts the plate halfway through its thickness. Change the plate size and export again: the section follows the new thickness and the hatch leaves the bore clear. To keep a different cut, use **Drawing options → Save linked drawing** beside the saved part or assembly. A linked drawing opens its source model. **Save** writes changes to that model.

**Make Drawing** removes hidden lines by default. Select **Hidden edges** to include the obscured segments on a separate DXF layer.

### Weld up a frame

Open `samples/frame-members.rcadm`. **Structural Member** runs a rectangular tube, round tube, flat bar or round bar along a 3D path and makes one body per segment, mitred where segments meet. The panel lists the cut lengths. Each piece is its own body, so a hole can go into just one of them, and the **Short** and **Long** configurations stretch the frame. An agent writes the cut list with `doc_export` and `cutlist_csv`.

### Bend a sheet-metal channel

Open `samples/channel.rcadm`. The base flange is an open three-leg profile, 2 mm thick with a 2 mm inside radius. Edit it to move a profile point, change the K-factor or tick **Flatten** to see the blank. The panel lists the developed length and each bend. The **Low** and **High** configurations change the thickness and leg height together, and the hole in the web follows. **Drawing options → Export sheet-metal flat pattern** writes the blank outline and bend lines as DXF.

Open `samples/hat.rcadm` for edge flanges. **Sheet Metal Edge Flange** adds a bent leg to the start or end of the base profile, and the hole made before the flanges is kept. The flat pattern of the base flange includes every leg.

### Mate two faces

Insert the same part twice, open the second component, pick a face on each and choose **Coincident faces**. The child slides so its chosen face centre lands on the parent's, optionally offset by a gap. Face mates turn the child to face the parent if needed and bring the faces together; `doc_inspect` lists each component's planar faces for agents.

### Make a slider (source build)

Open [slider.rcada](samples/slider.rcada) and move the upper flange along X. Try 25 mm: it stops at 10 mm. To set this up yourself, insert two parts and select the fixed part as the parent. Set the two local datum points and enter **10 mm** for **Gap**. Choose **Slot → X**. The second part can move 10 mm either way along world X, while its Y and Z datums stay aligned. Choose **Limit → X** instead to leave Y and Z free. **Symmetric → X** mirrors the parent datum across the world plane at the Gap coordinate (the Gap may be negative). A **Gear** mate turns the child opposite to the parent by the ratio you enter as the Gap, so a Gap of 2 gives a child angle of −2 × the parent angle. Gears chain. A **Width** mate centers the child point on the midpoint of two parent points. A **Path** mate keeps the child point on the straight segment between two parent points; drag the child to slide it along the path. To change from one to the other, release the old mate first.

### Author an exploded view

Select a component and enter its **Explode step**, the offset in mm where it should sit when fully exploded. Once any step is set, the **Explode** control in the assembly panel becomes a percent of every step, so 0 % is assembled and 100 % is fully exploded. Steps are saved with the assembly (`.rcada`). Agents set them with `assembly_explode` and render with `render_preview` and an `explode` percent. Steps move parts in straight lines, with no animation or auto-explode.

### Drawing sheet extras

Under **Drawing options** a sheet takes a scale (2 is 2:1, 0.5 is 1:2), extra views (back, left, right, bottom, laid out in a row under the front view), your own dimensions and free text notes. Dimensions can be linear, radius, diameter or angular, each placed between model points and measured along a named view. The border grows to hold everything and the title block shows the scale. The settings are saved in the `.rcadd` link; a dimension on a view you later remove, or a blank note, is not saved.

The same settings are available through the `doc_export` tool: `scale`, `views`, `dimensions` (with `type` of `linear`, `radius`, `diameter` or `angle`) and `notes`. Radius and diameter take the centre in `from` and a point on the circle in `to`; an angle takes `vertex` and a point on each ray in `from` and `to`. To place them by clicking, choose **Drawing options > Dimension on the sheet**, pick a type, and click corners or circle centres on any view. A circle centre can be picked in the view that looks straight along its hole or boss (an angled hole needs an extra view looking down it, which you add through `doc_export` with a `direction`). The same list under Drawing options still lets you type coordinates and set the line offset.

### Use an assembly as a part

**Insert Components** also takes an assembly file (`.rcada`). It comes in as one rigid component: its parts sit where that file places them, with its mates solved, and the whole thing moves, turns, mates and shows up in the bill of materials as a single line with the combined mass. Reopen the outer assembly after changing the inner file to see the change. Subassemblies nest up to six deep. An assembly cannot contain itself, and the parts of a subassembly must be in or below its own folder. Pack and Go carries a subassembly and its parts along. A subassembly is rigid: you cannot mate to a single part inside it or edit its parts in place, and its exploded-view steps are ignored.

### Mate two holes

A part with several holes can be mated hole to hole. `doc_inspect` lists each part's **cylinders** (every hole wall and round boss, numbered, with its axis, a point on it and its radius), and the mate panel has **Holes and bosses** boxes for the child and parent numbers and a **Concentric (listed)** button. Agents pass `child_cylinder` and `parent_cylinder` to an `assembly_mate` with `mode=concentric`. The child turns and slides so the two axes line up and keeps its height along the axis. Holes and bosses at any angle are found; on a tilted one the axis can be off by a few hundredths of a degree. A hole must go all the way round to count; slots and angled holes are not listed.

### Pack and Go

With an assembly open, **File → Pack and Go…** copies the assembly and every part it uses into one folder and writes the assembly there with bare part names, so the folder can be moved or sent as it is. Two different parts that share a file name get a number added. Agents use `pack_and_go` with a path below the write root; nothing is written if a part file is missing, or if a file would be replaced and `overwrite` is not set. Linked drawings are not copied.

### Try a configurable part

Open `samples/variants.rcadm` and switch between **Compact**, **Standard** and **Wide** above the feature tree. The bore follows the center of the plate and cuts through its full thickness. Open **Equations & configurations** to edit the numbers or expressions.

In `samples/variant-stack.rcada`, all three components reference the same part. Change the lower plate’s configuration. The two plates seated on it follow, and the bill of materials groups identical sizes together. See the design-table examples under **Configurations** in the window.

### Try a multibody part

Open `samples/split.rcadm`. The base sketch drives a 60 × 40 mm plate. **Bodies** splits it 5 mm above the Top plane. A move and a copy separate the three solids. Edit the base dimensions and rebuild to change all three.

To start another solid, check **Start a separate body** on a boss and give it a new name. Use that name in the **Body** field of cuts and other features. **Bodies → subtract** removes the tool from the target and consumes the tool body. Undo restores both. Volume and mass include each solid separately, including overlapping material.

Open `samples/live-stack.rcada` and move the first plate. The second stays centered 8 mm above it. Release its mates to move it freely.

Open `samples/grid.rcadm` to edit a rectangular fill pattern. The width and height limit the positions of the hole centers. They don't trim the holes to the plate boundary.

Known limits are listed in the **Early alpha** note below.

## Built for agents

`RCAD Modeler.exe --mcp` starts a [Model Context Protocol](https://modelcontextprotocol.io) server on stdin and stdout. The tools run the same code as the window, so a part an agent builds is a normal feature tree you can open, edit and undo.

```powershell
# Headless: no window, only the folders you grant
& ".\RCAD Modeler.exe" --mcp --headless `
  --automation-read-root C:\work\parts --automation-write-root C:\work\out

# Drive the window you are looking at
& ".\RCAD Modeler.exe" --control 7878 --automation-read-root C:\work\parts --automation-write-root C:\work\out
& ".\RCAD Modeler.exe" --mcp --bridge 127.0.0.1:7878
```

An agent starts a part with `feature_add`, reads it back with `doc_inspect` and `render_preview`, changes it with `feature_update`, `feature_move` and `history_step`, builds assemblies with `assembly_insert`, `assembly_place` and `assembly_mate`, and writes `.rcadm`, STL, STEP, DXF, PNG or a bill of materials with `doc_save` and `doc_export`. A change that the kernel can't build is refused and leaves the part as it was. It can only read below the read roots and only write below the write root. The control channel listens on loopback only and wants a 256-bit token first. Start it with `--mcp` to see the tool list, or ask it `tools/list`.

## Get started

Run `RCAD Modeler.exe`, or open a part, assembly, SOLIDWORKS or STEP file from *File → Open* or by dropping it on the window.

```powershell
cargo run --release                          # build and open the modeler
cargo run --release -- samples\flange.rcadm  # open a sample directly
cargo test --release                         # unit tests

# Convert without a window; the output extension picks the format
& ".\RCAD Modeler.exe" --export samples\flange.rcadm flange.stl   # or .step, .dxf
```

You need stable Rust (edition 2024) and the Windows SDK from Visual Studio Build Tools. The samples include `bracket.rcadm`, `flange.rcadm`, `grid.rcadm`, `split.rcadm` and `stack.rcada`.

## Downloads

Get the latest build from the [Releases page](https://github.com/RCADLabs/RCAD-Modeler/releases/latest).

| Platform | File |
|----------|------|
| Windows 10 and 11 | `RCAD-Modeler-<version>-windows-x64-setup.exe` installer (per user, no admin rights), or the `-portable.exe` |
| Linux x86-64 | `RCAD-Modeler-<version>-linux-x86_64.tar.gz` (experimental) |
| macOS, Apple silicon | `RCAD-Modeler-<version>-macos-arm64.tar.gz` (experimental) |

The Windows installer is not code-signed yet, so SmartScreen may ask you to choose *More info → Run anyway*. It also offers to open `.rcadm` and `.rcada` files with the modeler. The Linux and macOS builds are plain archives built in CI. Some Windows-only features, such as file-type registration and printing, do not work there yet.

## Under the hood

- [`truck`](https://crates.io/crates/truck-modeling) builds the solids and runs the Boolean operations, and writes STEP.
- [`cadmpeg`](https://github.com/cadmpeg/cadmpeg) decodes the SOLIDWORKS and STEP data used as reference geometry.
- [`acadrust`](https://crates.io/crates/acadrust) renders the model with `wgpu`.
- [`eframe`/`egui`](https://crates.io/crates/eframe) provides the window and interface.

| File | Purpose |
|------|---------|
| `src/main.rs` | Window, command bar, sketching, assemblies, export |
| `src/model.rs` | The feature kernel: sketches, features, rebuilds, `.rcadm` files |
| `src/model/design.rs` | Pattern placement and offsets |

| `src/model/curves.rs` | Arc, spline and offset geometry |
| `src/model/brep.rs` | Direct B-rep edits: fillets, face moves, shell, draft, heal |
| `src/model/meshbool.rs` | Rust Boolean kernel and solid reconstruction |
| `src/model/fea.rs` | Linear static brick study |
| `src/model/cam.rs` | 3-axis milling toolpaths |
| `src/model/mold.rs` | Core and cavity split |
| `src/model/extras.rs` | Derived parts, hole standards, costing, tolerance stack |

| `src/model/constraints.rs` | Planar relations and nonlinear dimension solver |
| `src/model/equations.rs` | Design tables, named configurations and equation evaluation |
| `src/model/bodies.rs` | Named solids and body operations |
| `src/mates.rs` | Live assembly positioning |
| `src/import.rs` | SOLIDWORKS and STEP readers |
| `src/drawing.rs` | DXF drawing sheets |
| `src/automation.rs` | The agent tools and the read and write roots |
| `src/mcp.rs` | MCP server: headless session and bridge |
| `src/control.rs` | Loopback control channel for the window |
| `installer/rcad-modeler.iss` | Inno Setup script |

Toolbar icons are a subset of [Lucide](https://lucide.dev/) (license in `assets/LUCIDE-LICENSE.txt`). The RCAD logo is original.
