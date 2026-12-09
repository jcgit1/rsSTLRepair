# Testing

## Running Checks

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

## Coverage Summary

- **`mesh-core`:** canonical `EdgeKey`, unit cube signed volume, surface area, bounding box.
- **`mesh-attributes`:** TriangleSelector nibble decoding (`4`, `8`, `0C`, `1C`, `2C`, split-tree detection), uniform split replay, mixed-tree `Uncertain` clearing, sRGB filament palette resolution, boundary inheritance vs conflict -> `Uncertain`.
- **`mesh-analysis`:** clean watertight cube, valid open surface distinction, 3-face non-manifold edge, bowtie vertex, NaN vertex, zero-area and duplicate faces, crossing triangles, and a T-junction.
- **`mesh-formats`:** binary/ASCII STL cube parity, truncated binary STL rejection, excessive header triangle count rejection before allocation, OBJ `g`/`usemtl` preservation, PLY/AMF/glTF/GLB roundtrips, SVG rect extrusion plus curve/transform/DOCTYPE refusal, triangular STEP `POLY_LOOP` load plus analytic-solid refusal, random-byte parser fuzz, Bambu/Orca Production-extension 3MF parsing and surgical XML splicing, ZIP path-traversal / decompression-bomb / XML `DOCTYPE` rejection, and sliced `.gcode.3mf` refusal.
- **`mesh-repair`:** clean mesh no-op, Conservative vs Standard small-hole behavior, inverted winding + 3-face fin + bowtie repair, crossing split and T-junction stitch, overlapping-box union, conflicting boundary attributes marked `Uncertain`, Aggressive sliver remesh with spatial-transfer warnings, a 12,288-face grid analyze/repair bound, `proptest` non-regression on non-manifold edges and non-finite coordinates.
- **`mesh-validation`:** export-to-temp, reimport, and reanalysis roundtrip verification for STL (`cube.stl`, `broken_hole.stl`) and 3MF (`painted_two_object.3mf`, `basematerials_cube.3mf`) including byte-for-byte verification of untouched archive entries and `Identity` triangle paint attributes. When `orca-slicer` is on `PATH`, it reloads a package it exported, both unchanged and after the Standard hole repair.
- **`mesh-cli`:** CLI repair integration and refusal to overwrite the input path.
- **`mesh-desktop`:** headless `AppViewModel` tests (Conservative default, painted 3MF load/repair/export, lossy 3MF->STL export refusal, overwrite guard) plus Wayland/wgpu smoke launch.
- **`mesh-web`:** `GET /health`, conservative STL repair roundtrip, and HTTP 429 when the concurrency semaphore is full.
