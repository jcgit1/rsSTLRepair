# AGENTS.md — Continuation Guide for Coding Agents

## Repository Orientation

- Workspace root: `/home/jcain/repos/rsSTLRepair` (Rust edition 2024, `MIT OR Apache-2.0`).
- **Core invariant:** Never couple geometry/repair crates (`mesh-core`, `mesh-attributes`, `mesh-analysis`, `mesh-repair`, `mesh-formats`, `mesh-validation`) to `egui`, `eframe`, `wgpu`, or `axum`.
- **Kernel:** `mesh_core::TriangleMesh` is an indexed triangle soup (`f64`) with on-demand `BTreeMap<EdgeKey, Vec<EdgeUse>>` incidence. Do not replace the input representation with a strict half-edge structure.
- **Attribute contract:** Any new `RepairOp` must produce a `Vec<FaceOrigin>` mapping every output face back to its input source(s). Never interpolate categorical filament/material IDs as RGB.
- **3MF contract:** `mesh_formats::threemf::ThreeMfPackage` preserves all unrelated ZIP entries and unmodified `.model` files byte-for-byte, and splices only repaired `<object><mesh>` elements. Sliced `.gcode.3mf` packages and lossy `.3mf -> .stl/.obj` exports are refused.

## Verification Commands

Always run before concluding changes:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

## Next Slice

The milestone list in `ROADMAP.md` is in the tree, including the 12,288-face grid check and the OrcaSlicer `--info` reload. The engine safety cap is 768 MB for a file on disk and 768 MB for an unpacked 3MF. Planned, not started: a public repair page, progress bars in `mesh-repair` and on that page, plus tighter public-page limits of 500 MB for an input file and 2 GB for an output file. Do not start analytic STEP meshing, SVG curves, UV or texture import, a browser UI, or a public host unless the user asks for that gap. `ROADMAP.md` section "Remaining before the original feature set" is the list of those gaps. A full G-code slice is not part of the test suite.
