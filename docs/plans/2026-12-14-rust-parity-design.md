# RCAD Modeler: Rust-only parity design

Keep the Rust app, Truck solids, CAD readers and standalone Windows distribution. Preserve existing part and assembly files. No installed SOLIDWORKS or external modeling service.

1. Repair through-cut handling for transformed tools, transactional rebuilds and scoped reference loading. Test blind vs through volumes, rejected edits, and access before import.
2. Share pattern generation and sketch constraints between desktop and MCP. Store editable inputs in feature history; solve before building faces. Reject impossible combinations. Verify dimensions and round trips.
3. Move from a single cached solid to named bodies with explicit merge, subtract, intersect and split. Preserve old features as operations on the default body. Verify volume conservation, undo and export.
4. Extend the solver to persistent assembly mates, then associate drawing views and dimensions with model references. Test moved parts, broken references and sheet updates.
5. Track surface operations, sheet metal, weldments, mold design, motion, simulation, routing and native translation separately. Validate each with real examples before claiming coverage. Never write an RCAD file with a SOLIDWORKS extension.
