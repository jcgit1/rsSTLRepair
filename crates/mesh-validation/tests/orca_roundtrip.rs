//! Reload a package OrcaSlicer wrote, then the same package after a repair.
//!
//! The hand-written fixtures cover paint splicing. This check uses a project
//! the installed slicer produced, so a mesh rewrite Orca cannot open fails here.
//! The test skips when `orca-slicer` is not on `PATH`.

use mesh_analysis::analyze;
use mesh_core::{RepairProfile, ResourceLimits};
use mesh_formats::{RepairedThreeMfPart, ThreeMfKind, ThreeMfPackage};
use mesh_repair::repair_mesh;
use std::path::{Path, PathBuf};
use std::process::Command;

#[test]
fn orca_reloads_a_package_after_standard_hole_repair() {
    let Some(orca) = orca_bin() else {
        eprintln!("orca-slicer is not on PATH; skipping the slicer reload check");
        return;
    };
    let dir = tempfile::tempdir().expect("temp");
    let exported = dir.path().join("cube.3mf");
    let cube = repo_root().join("tests/fixtures/valid/cube.stl");
    let status = Command::new(&orca)
        .current_dir(dir.path())
        .arg("--export-3mf")
        .arg(&exported)
        .arg(&cube)
        .status()
        .expect("run orca export");
    assert!(status.success(), "Orca failed to export {cube:?}");
    assert!(exported.is_file(), "Orca did not write {exported:?}");

    let limits = ResourceLimits::default();
    let pkg = ThreeMfPackage::load_path(&exported, &limits).expect("load orca package");
    assert_eq!(pkg.kind, ThreeMfKind::SlicerProject);
    assert_eq!(pkg.parts.len(), 1);
    let part = &pkg.parts[0];
    let before = analyze(&part.mesh);
    assert!(
        before.is_watertight,
        "Orca cube should load as a closed shell"
    );

    let noop = repair_mesh(
        &part.mesh,
        &part.attributes,
        RepairProfile::Conservative,
        None,
    )
    .expect("noop");
    assert!(noop.report.was_noop);
    let untouched = dir.path().join("untouched.3mf");
    pkg.write_repaired_path(
        &untouched,
        &[RepairedThreeMfPart {
            archive_path: &part.archive_path,
            object_id: &part.object_id,
            was_noop: true,
            mesh: &part.mesh,
            attributes: &part.attributes,
        }],
    )
    .expect("write noop");
    let info = orca_info(&orca, dir.path(), &untouched);
    assert!(
        info.contains("manifold = yes"),
        "Orca rejected the preserved package:\n{info}"
    );
    assert!(
        info.contains("number_of_facets = 12"),
        "Orca facet count changed on a no-op:\n{info}"
    );

    let broken_stl = repo_root().join("tests/fixtures/corrupted/broken_hole.stl");
    let broken_3mf = dir.path().join("broken.3mf");
    let status = Command::new(&orca)
        .current_dir(dir.path())
        .arg("--export-3mf")
        .arg(&broken_3mf)
        .arg(&broken_stl)
        .status()
        .expect("run orca export");
    assert!(status.success(), "Orca failed to export {broken_stl:?}");
    let broken = ThreeMfPackage::load_path(&broken_3mf, &limits).expect("load holed package");
    assert_eq!(broken.parts.len(), 1);
    let part = &broken.parts[0];
    assert!(
        !analyze(&part.mesh).is_watertight,
        "Orca closed the hole while exporting, so this would not test a repair"
    );
    let repaired =
        repair_mesh(&part.mesh, &part.attributes, RepairProfile::Standard, None).expect("repair");
    assert!(
        repaired.report.after.is_watertight,
        "notes {:?}",
        repaired.report.unresolved_notes
    );
    let fixed = dir.path().join("repaired.3mf");
    broken
        .write_repaired_path(
            &fixed,
            &[RepairedThreeMfPart {
                archive_path: &part.archive_path,
                object_id: &part.object_id,
                was_noop: false,
                mesh: &repaired.mesh,
                attributes: &repaired.attributes,
            }],
        )
        .expect("write repair");
    let info = orca_info(&orca, dir.path(), &fixed);
    assert!(
        info.contains("manifold = yes"),
        "Orca rejected the repaired package:\n{info}"
    );
    assert!(
        info.contains("number_of_facets = 20"),
        "Orca facet count after the hole repair:\n{info}"
    );
}

fn orca_info(orca: &Path, workdir: &Path, model: &Path) -> String {
    let output = Command::new(orca)
        .current_dir(workdir)
        .arg("--info")
        .arg(model)
        .output()
        .expect("run orca info");
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    assert!(
        output.status.success(),
        "Orca --info failed on {model:?}\n{stdout}\n{stderr}"
    );
    stdout
}

fn orca_bin() -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    for dir in std::env::split_paths(&path) {
        for name in ["orca-slicer", "OrcaSlicer"] {
            let candidate = dir.join(name);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
    }
    None
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates")
        .parent()
        .expect("repo root")
        .to_path_buf()
}
