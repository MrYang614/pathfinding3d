//! Test suite for the Web and headless browsers.

#![cfg(target_arch = "wasm32")]

use js_sys::{Float32Array, Float64Array};
use pathfinding3d::PathfindingWasm;
use wasm_bindgen_test::{wasm_bindgen_test, wasm_bindgen_test_configure};

wasm_bindgen_test_configure!(run_in_browser);

const ZONE: &str = "test-mesh";
const SENTINEL: f32 = -99.0;

fn mesh_with_island() -> PathfindingWasm {
    // The first two triangles share an edge. The third is a separate island.
    let vertices = [
        [0.0, 2.0, 0.0],
        [1.0, 2.0, 0.0],
        [0.0, 2.0, 1.0],
        [1.0, 2.0, 1.0],
        [4.0, 2.0, 0.0],
        [5.0, 2.0, 0.0],
        [4.0, 2.0, 1.0],
    ];
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            vec![0, 1, 2, 1, 3, 2, 4, 5, 6],
            0.0001,
        )
        .expect("the test mesh should build");
    pathfinding
}

#[wasm_bindgen_test]
fn reachable_route_writes_target_and_preserves_unused_capacity() {
    let pathfinding = mesh_with_island();
    let group = pathfinding
        .get_group(ZONE.to_owned(), 0.25, 2.0, 0.25, true)
        .expect("start lies on the square");
    let find_route = |output: &Float32Array| {
        pathfinding.find_path(
            ZONE.to_owned(),
            group as usize,
            0.25,
            2.0,
            0.25,
            0.875,
            2.0,
            0.75,
            output,
        )
    };

    let short = Float32Array::from([SENTINEL; 2].as_slice());
    assert_eq!(find_route(&short), 1, "return the required point count");
    assert_eq!(short.to_vec(), [SENTINEL; 2], "avoid a partial point write");

    let output = Float32Array::from([SENTINEL; 6].as_slice());
    assert_eq!(find_route(&output), 1);
    assert_eq!(
        output.to_vec(),
        [0.875, 2.0, 0.75, SENTINEL, SENTINEL, SENTINEL]
    );
    assert_eq!(find_route(&short), 1);
    assert_eq!(short.to_vec(), [SENTINEL; 2]);
    let repeated = Float32Array::from([SENTINEL; 6].as_slice());
    assert_eq!(find_route(&repeated), 1);
    assert_eq!(repeated.to_vec(), output.to_vec());
}

#[wasm_bindgen_test]
fn replacing_zone_discards_cached_paths() {
    let mut pathfinding = mesh_with_island();
    let find_route = |pathfinding: &PathfindingWasm, output: &Float32Array| {
        pathfinding.find_path(
            ZONE.to_owned(),
            0,
            0.25,
            2.0,
            0.25,
            0.875,
            2.0,
            0.75,
            output,
        )
    };

    let output = Float32Array::from([SENTINEL; 6].as_slice());
    assert_eq!(find_route(&pathfinding, &output), 1);
    assert_eq!(
        output.to_vec(),
        [0.875, 2.0, 0.75, SENTINEL, SENTINEL, SENTINEL]
    );

    // Group zero still exists, but the triangle containing the target is gone.
    pathfinding
        .create_zone(
            ZONE.to_owned(),
            vec![0.0, 2.0, 0.0, 1.0, 2.0, 0.0, 0.0, 2.0, 1.0],
            vec![0, 1, 2],
            0.0001,
        )
        .expect("the replacement triangle should build");

    let output = Float32Array::from([SENTINEL; 6].as_slice());
    assert_eq!(find_route(&pathfinding, &output), 0);
    assert_eq!(output.to_vec(), [SENTINEL; 6]);
}

fn mesh_with_square_hole() -> PathfindingWasm {
    let vertices = [
        [-4.0, 2.0, -4.0],
        [4.0, 2.0, -4.0],
        [4.0, 2.0, 4.0],
        [-4.0, 2.0, 4.0],
        [-1.0, 2.0, -1.0],
        [1.0, 2.0, -1.0],
        [1.0, 2.0, 1.0],
        [-1.0, 2.0, 1.0],
    ];
    let sides = [
        [0, 1, 4, 1, 5, 4],
        [1, 2, 5, 2, 6, 5],
        [2, 3, 6, 3, 7, 6],
        [3, 0, 4, 3, 4, 7],
    ];
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(ZONE.to_owned(), vertices.concat(), sides.concat(), 0.0001)
        .expect("the ring mesh should build");
    pathfinding
}

#[wasm_bindgen_test]
fn route_endpoint_inside_a_hole_leaves_the_output_untouched() {
    let pathfinding = mesh_with_square_hole();
    let on_ring = [-3.5, 2.0, 2.0];
    let in_hole = [0.0, 2.0, 0.0];
    let output = Float32Array::from([SENTINEL; 6].as_slice());
    for ([sx, sy, sz], [tx, ty, tz]) in [(on_ring, in_hole), (in_hole, on_ring)] {
        let count = pathfinding.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, &output);
        assert_eq!(count, 0);
        assert_eq!(output.to_vec(), [SENTINEL; 6]);
    }
}

#[wasm_bindgen_test]
fn portal_costs_keep_the_route_on_the_near_side_of_a_hole() {
    // The ring's diagonals make the centroid route favor z = -1,
    // even though both endpoints have z = 2.
    let pathfinding = mesh_with_square_hole();
    let group = pathfinding
        .get_group(ZONE.to_owned(), -3.5, 2.0, 2.0, true)
        .expect("start lies on the ring");

    let output = Float32Array::from([SENTINEL; 9].as_slice());
    let count = pathfinding.find_path(
        ZONE.to_owned(),
        group as usize,
        -3.5,
        2.0,
        2.0,
        3.5,
        2.0,
        2.0,
        &output,
    );
    assert_eq!(count, 1, "the route across the near side is straight");
    assert_eq!(
        output.to_vec(),
        [3.5, 2.0, 2.0, SENTINEL, SENTINEL, SENTINEL, SENTINEL, SENTINEL, SENTINEL]
    );
}

#[wasm_bindgen_test]
fn target_cost_uses_the_candidate_entry_portal() {
    let pathfinding = mesh_with_square_hole();
    let group = pathfinding
        .get_group(ZONE.to_owned(), 1.5, 2.0, 1.25, true)
        .expect("start lies on the ring");

    let output = Float32Array::from([SENTINEL; 9].as_slice());
    let count = pathfinding.find_path(
        ZONE.to_owned(),
        group as usize,
        1.5,
        2.0,
        1.25,
        -1.5,
        2.0,
        -0.5,
        &output,
    );
    assert_eq!(count, 2);
    assert_eq!(
        output.to_vec(),
        [[-1.0, 2.0, 1.0], [-1.5, 2.0, -0.5], [SENTINEL; 3]].concat()
    );
}

#[wasm_bindgen_test]
fn route_cost_distinguishes_entries_where_corridors_rejoin() {
    // Both sides of the rectangular hole reach the same triangle before
    // entering the target triangle, which is attached to the east edge.
    let vertices = [
        [-5.0, 2.0, -8.5],
        [5.0, 2.0, -8.5],
        [5.0, 2.0, 8.5],
        [-5.0, 2.0, 8.5],
        [-1.0, 2.0, -5.5],
        [2.5, 2.0, -5.5],
        [2.5, 2.0, 8.0],
        [-1.0, 2.0, 8.0],
        [9.0, 2.0, 0.0],
    ];
    let triangles = [
        [0, 1, 4],
        [1, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 6],
        [3, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
        [1, 8, 2],
    ];
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            triangles.concat(),
            0.0001,
        )
        .expect("the ring with an attached target triangle should build");
    let group = pathfinding
        .get_group(ZONE.to_owned(), -4.0, 2.0, 0.0, true)
        .expect("start lies on the ring");

    let output = Float32Array::from([SENTINEL; 12].as_slice());
    let count = pathfinding.find_path(
        ZONE.to_owned(),
        group as usize,
        -4.0,
        2.0,
        0.0,
        6.0,
        2.0,
        -3.5,
        &output,
    );
    assert_eq!(count, 3);
    assert_eq!(
        output.to_vec(),
        [
            [-1.0, 2.0, -5.5],
            [2.5, 2.0, -5.5],
            [6.0, 2.0, -3.5],
            [SENTINEL; 3],
        ]
        .concat()
    );
}

#[wasm_bindgen_test]
fn disconnected_route_returns_zero_and_preserves_output() {
    let pathfinding = mesh_with_island();
    let start_group = pathfinding
        .get_group(ZONE.to_owned(), 0.25, 2.0, 0.25, true)
        .expect("start lies on the square");
    let target_group = pathfinding
        .get_group(ZONE.to_owned(), 4.25, 2.0, 0.25, true)
        .expect("target lies on the island");
    assert_ne!(start_group, target_group);

    let output = Float32Array::from([SENTINEL; 6].as_slice());
    let count = pathfinding.find_path(
        ZONE.to_owned(),
        start_group as usize,
        0.25,
        2.0,
        0.25,
        4.25,
        2.0,
        0.25,
        &output,
    );
    assert_eq!(count, 0);
    assert_eq!(output.to_vec(), [SENTINEL; 6]);
}

fn assert_surface_point(point: &Float64Array, expected: [f64; 3]) {
    assert_eq!(point.length(), 3);
    for (coordinate, expected) in point.to_vec().into_iter().zip(expected) {
        assert!(
            (coordinate - expected).abs() < 1e-12,
            "{coordinate} != {expected}"
        );
    }
}

#[wasm_bindgen_test]
fn projects_onto_the_nearest_surface_across_groups() {
    // The smaller island's centroid is closer to the first query, but its surface is farther.
    let vertices = [
        [0.0, 4.0, 0.0],
        [2.0, 4.0, 0.0],
        [0.0, 4.0, 2.0],
        [0.0, 0.0, 0.0],
        [32.0, 32.0, 0.0],
        [0.0, 0.0, 32.0],
    ];
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            vec![0, 1, 2, 3, 4, 5],
            0.0001,
        )
        .expect("the two disconnected triangles should build");

    let face = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 0.0, 2.0, 1.0)
        .expect("the sloped triangle has a closest face point");
    let edge = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 16.0, 16.0, -4.0)
        .expect("the sloped triangle has a closest edge point");

    assert_surface_point(&edge, [16.0, 16.0, 0.0]);
    // The caller retains the first result across subsequent queries.
    assert_surface_point(&face, [1.0, 1.0, 1.0]);
}

#[wasm_bindgen_test]
fn far_above_coplanar_triangles_projects_onto_the_nearer_island() {
    let vertices = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [4.0, 0.0, 0.0],
        [5.0, 0.0, 0.0],
        [4.0, 0.0, 1.0],
    ];
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            vec![0, 1, 2, 3, 4, 5],
            0.0001,
        )
        .expect("the two disconnected triangles should build");

    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 4.25, 1e160, 0.25)
        .expect("a finite query above the second island has a projection");
    assert_surface_point(&point, [4.25, 0.0, 0.25]);
}

#[wasm_bindgen_test]
fn missing_surface_or_nonfinite_query_returns_none() {
    let mut pathfinding = mesh_with_island();
    pathfinding
        .create_zone("empty".to_owned(), vec![], vec![], 0.0001)
        .expect("an empty mesh is a valid zone");

    for (zone, x, y, z) in [
        ("missing", 0.0, 0.0, 0.0),
        ("empty", 0.0, 0.0, 0.0),
        (ZONE, f64::NAN, 0.0, 0.0),
        (ZONE, 0.0, f64::INFINITY, 0.0),
        (ZONE, 0.0, 0.0, f64::NEG_INFINITY),
    ] {
        assert!(pathfinding
            .get_closest_point_on_navmesh_surface(zone, x, y, z)
            .is_none());
    }
}
