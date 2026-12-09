# Roadmap

## Completed
- **Milestone 1 — Research & Workspace Foundation:** Crate layout, non-manifold indexed kernel, license audit, TriangleSelector attribute store, STL/OBJ loaders, non-mutating diagnostics, CI workflow.
- **Milestone 2 — Phase 1 Repairs & Validation:** Conservative, Standard, and Aggressive profiles; vertex welding; degenerate/duplicate removal; winding harmonization; bowtie splitting; unambiguous 3-face fin removal; small planar hole filling; loose open component pruning; adopt-or-reject; reimport verification.
- **Milestone 3 — Color-Safe 3MF Package Editing:** Hardened ZIP/XML package preservation layer, Bambu Studio / OrcaSlicer `3D/Objects/*.model` and `Metadata/*.config` support, byte-for-byte preservation of unmodified entries and unchanged `paint_color` attributes, boundary-agreement attribute transfer with `Uncertain` warnings, and 3MF reimport validation.
- **Milestone 4 (Initial Desktop GUI):** `eframe`/`wgpu` desktop window with drag-and-drop, shared orbit/pan/zoom Before/After viewports, filament/material color rendering, defect overlays, per-object 3MF inspector, background repair with cancellation, and validated export.
- **Phase 2 Geometry Repairs (0.3.0):** `parry3d` self-intersection detection, T-junction stitching, crossing splits, closed-shell union, thin-wall reporting, and uniform `paint_color` split-tree replay. Thin walls are reported and left in place.
- **Controlled remesh:** The Aggressive profile splits long edges and collapses short edges inside a defect patch. Faces that no longer lie on one input triangle use spatial transfer and are marked uncertain.
- **Milestone 5 — Additional Formats (0.3.0):** ASCII/binary PLY, millimeter AMF, and one-mesh glTF/GLB, plus parser fuzz on random bytes.
- **Scale and slicer reload:** A 12k-face grid box is analyzed and repaired in the test suite. When `orca-slicer` is on `PATH`, a package it exported is reloaded after a no-op and after a Standard hole repair.
- **SVG and tessellated STEP:** Simple SVG contours import as a 1 mm extrusion. STEP import reads triangular `POLY_LOOP` faces and refuses analytic solids. Both are import-only.
- **User guide:** [docs/USER-GUIDE.md](docs/USER-GUIDE.md) states what each profile fixes, what is reported and left alone, and which files are refused.
- **Milestone 6 — Local Repair Service (0.3.0):** Axum API in `crates/mesh-web` (`mesh-repair-web` on `127.0.0.1:8787`), upload and concurrency quotas, blocking repair, and temp-file cleanup. This is a localhost service, not a deployed public host.

## Planned

- **Public repair page:** A page where someone uploads an STL or a 3MF, clicks Repair, and downloads the repaired file. 3MF must be written back as a package. The localhost API is not that page.
- **File size limits:** The engine safety cap is 768 MB for a file on disk and 768 MB for an unpacked 3MF. A file over that cap is refused. Still planned for the public page: refuse an input over 500 MB and an output over 2 GB, and say the file is too large.
- **Progress:** Show a progress bar while a repair runs, both in the `mesh-repair` command-line tool and on the website. The website bar reads the same snapshot the command prints every 60 seconds: phase, step, elapsed time, and estimated time left when the step has a known total. The self-intersection scan shows pairs tested and pairs per second instead of a countdown.

## Remaining before the original feature set

The six milestones above are in the tree. The original plan also asked for a public repair site and for attribute and CAD coverage this version refuses. Those are the gaps, not unfinished milestone tasks.

- **Attributes the importers do not keep:** OBJ `.mtl`, UVs, and textures; PLY vertex or face color; glTF materials, UVs, textures, external buffers, and extra meshes; vertex colors and per-corner colors on any format.
- **Shapes this version refuses:** SVG curves, transforms, holes, and `viewBox`; analytic STEP solids and any `POLY_LOOP` that is not already a triangle.
- **Repairs the profiles leave in place:** thin walls; holes that are large, bent, pinched, or past the edge cap; non-manifold edges that are not a three-face fin; coplanar overlaps; crossings that are not two closed shells; skinny triangles on an already watertight solid. Mixed paint trees are cleared and marked uncertain.
- **Service and scale:** no browser page, no public host, and no `wasm32` build. The slicer check is OrcaSlicer `--info` on a package it exported. It does not slice G-code and it does not launch Bambu Studio. The large-mesh check is a 12,288-face box, not a mesh at the 10 million triangle cap.
