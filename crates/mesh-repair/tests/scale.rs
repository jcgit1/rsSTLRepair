//! Scale check beyond the 12-triangle fixtures.
//!
//! A grid box is large enough to exercise the BVH and the repair pipeline, and
//! small enough to stay in the normal test run.

use mesh_analysis::analyze;
use mesh_attributes::AttributeStore;
use mesh_core::{RepairProfile, TriangleMesh};
use mesh_repair::repair_mesh;
use nalgebra::Point3;
use std::collections::HashMap;
use std::time::{Duration, Instant};

#[test]
fn large_grid_analyzes_quickly_and_standard_closes_one_hole() {
    let closed = grid_box(32, false);
    assert_eq!(closed.faces.len(), 6 * 32 * 32 * 2);
    let started = Instant::now();
    let report = analyze(&closed);
    let analyze_time = started.elapsed();
    assert!(report.is_watertight, "grid box should be a closed shell");
    assert!(report.self_intersections.is_empty());
    assert!(
        (closed.signed_volume() - 32.0_f64.powi(3)).abs() < 1e-6,
        "volume {}",
        closed.signed_volume()
    );
    assert!(
        analyze_time < Duration::from_secs(20),
        "analyzing {} faces took {analyze_time:?}",
        closed.faces.len()
    );

    let attrs = AttributeStore::new_for_mesh(closed.faces.len());
    let noop = repair_mesh(&closed, &attrs, RepairProfile::Conservative, None).expect("noop");
    assert!(noop.report.was_noop);

    let open = grid_box(32, true);
    let before = analyze(&open);
    assert_eq!(before.boundary_edges.len(), 4, "one quad hole");
    let attrs = AttributeStore::new_for_mesh(open.faces.len());
    let started = Instant::now();
    let repaired = repair_mesh(&open, &attrs, RepairProfile::Standard, None).expect("repair");
    let repair_time = started.elapsed();
    assert!(
        repaired.report.after.is_watertight,
        "notes {:?}",
        repaired.report.unresolved_notes
    );
    assert!(repaired.report.after.self_intersections.is_empty());
    assert!(
        (repaired.mesh.signed_volume() - 32.0_f64.powi(3)).abs() < 1e-4,
        "volume {}",
        repaired.mesh.signed_volume()
    );
    assert!(
        repair_time < Duration::from_secs(30),
        "repairing {} faces took {repair_time:?}",
        open.faces.len()
    );
}

/// Closed box on the integer lattice `0..=n`. `hole` omits one top quad.
fn grid_box(n: i32, hole: bool) -> TriangleMesh {
    let mut ids: HashMap<(i32, i32, i32), u32> = HashMap::new();
    let mut vertices = Vec::new();
    let mut vert = |x: i32, y: i32, z: i32| -> u32 {
        *ids.entry((x, y, z)).or_insert_with(|| {
            let id = vertices.len() as u32;
            vertices.push(Point3::new(f64::from(x), f64::from(y), f64::from(z)));
            id
        })
    };
    let mut faces = Vec::new();
    let mut quad = |a: [i32; 3], b: [i32; 3], c: [i32; 3], d: [i32; 3]| {
        let a = vert(a[0], a[1], a[2]);
        let b = vert(b[0], b[1], b[2]);
        let c = vert(c[0], c[1], c[2]);
        let d = vert(d[0], d[1], d[2]);
        faces.push([a, b, c]);
        faces.push([b, d, c]);
    };

    for i in 0..n {
        for j in 0..n {
            let skip = hole && i == 0 && j == 0;
            if !skip {
                quad([i, j, n], [i + 1, j, n], [i, j + 1, n], [i + 1, j + 1, n]);
            }
            quad([i, j, 0], [i, j + 1, 0], [i + 1, j, 0], [i + 1, j + 1, 0]);
            quad([i, n, j], [i, n, j + 1], [i + 1, n, j], [i + 1, n, j + 1]);
            quad([i, 0, j], [i + 1, 0, j], [i, 0, j + 1], [i + 1, 0, j + 1]);
            quad([n, i, j], [n, i + 1, j], [n, i, j + 1], [n, i + 1, j + 1]);
            quad([0, i, j], [0, i, j + 1], [0, i + 1, j], [0, i + 1, j + 1]);
        }
    }
    TriangleMesh::from_parts(vertices, faces)
}
