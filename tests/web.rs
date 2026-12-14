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
fn direct_route_stays_on_the_near_side_of_a_hole() {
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
fn interval_search_takes_the_shorter_route_even_when_midpoints_favour_the_other_side() {
    let mesh = mesh_with_square_hole();
    // The midpoint search went via both corners at z = 1. Only (1, -1)
    // blocks the straight line on the shorter side of the square.
    let a = [-3.5, 2.0, -1.5];
    let b = [1.5, 2.0, 0.0];
    for ([sx, sy, sz], [tx, ty, tz]) in [(a, b), (b, a)] {
        let find = |output: &Float32Array| {
            mesh.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, output)
        };
        let short = Float32Array::from([SENTINEL; 5].as_slice());
        assert_eq!(find(&short), 2);
        assert_eq!(short.to_vec(), [SENTINEL; 5]);
        let output = Float32Array::from([SENTINEL; 9].as_slice());
        assert_eq!(find(&output), 2);
        assert_eq!(
            output.to_vec(),
            [1.0, 2.0, -1.0, tx as f32, ty as f32, tz as f32, SENTINEL, SENTINEL, SENTINEL]
        );
    }
}

#[wasm_bindgen_test]
fn collinear_face_does_not_trap_a_route_around_a_vertex() {
    // Face [3, 0, 1] lies on z = 0. The start is both vertex 3 and a point
    // on edge [0, 1], so the same interval can come back around vertex 3.
    let vertices = [
        [-8.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
        [4.0, 0.0, -2.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 4.0],
        [8.0, 0.0, -2.0],
    ];
    for face in [[3, 0, 1], [3, 1, 0]] {
        let mut mesh = PathfindingWasm::new();
        let triangles = [[1, 0, 2], face, [3, 1, 4], [3, 4, 0], [4, 1, 5]];
        mesh.create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            triangles.concat(),
            0.001,
        )
        .expect("the collinear face connects both sides of the mesh");

        for (a, b) in [
            ([0.0, 0.0, 0.0], [6.0, 0.0, -1.0]),
            ([1.0, 0.0, -1.0], [6.0, 0.0, -0.5]),
        ] {
            for ([sx, sy, sz], [tx, ty, tz]) in [(a, b), (b, a)] {
                let output = Float32Array::from([SENTINEL; 9].as_slice());
                let count = mesh.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, &output);
                assert_eq!(count, 2, "face {face:?}, from ({sx}, {sz}) to ({tx}, {tz})");
                assert_eq!(
                    output.to_vec(),
                    [
                        [4.0, 0.0, 0.0],
                        [tx as f32, ty as f32, tz as f32],
                        [SENTINEL; 3]
                    ]
                    .concat()
                );
            }
        }
    }
}

fn assert_direct_route_both_ways(mesh: &PathfindingWasm, a: [f64; 3], b: [f64; 3]) {
    for ([sx, sy, sz], [tx, ty, tz]) in [(a, b), (b, a)] {
        let output = Float32Array::from([SENTINEL; 6].as_slice());
        let count = mesh.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, &output);
        assert_eq!(count, 1, "from ({sx}, {sz}) to ({tx}, {tz})");
        assert_eq!(
            output.to_vec(),
            [tx as f32, ty as f32, tz as f32, SENTINEL, SENTINEL, SENTINEL]
        );
    }
}

#[wasm_bindgen_test]
fn welding_a_thin_triangle_preserves_the_route_and_local_node_ids() {
    // The three triangles tile a unit square. Welding vertex 4 to vertex 2
    // collapses the thin triangle onto the diagonal between its neighbours.
    let vertices = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [0.0001, 0.0, 1.0],
    ];
    let a = [0.125, 0.0, 0.125];
    let b = [0.875, 0.0, 0.875];
    for (triangles, start_id, target_id) in [
        ([[1, 2, 4], [0, 1, 2], [1, 3, 4]], 1, 2),
        ([[0, 1, 2], [1, 4, 2], [1, 3, 4]], 0, 2),
        ([[0, 1, 2], [1, 3, 4], [1, 4, 2]], 0, 1),
    ] {
        for tolerance in [0.001, 0.00001] {
            let mut mesh = PathfindingWasm::new();
            mesh.create_zone(
                ZONE.to_owned(),
                vertices.concat(),
                triangles.concat(),
                tolerance,
            )
            .expect("the triangulated square builds at either tolerance");
            assert_eq!(mesh.group_count(ZONE.to_owned()), Some(1));
            assert_eq!(mesh.group_node_count(ZONE.to_owned(), 0), Some(3));
            for ([x, y, z], id) in [(a, start_id), (b, target_id)] {
                assert_eq!(mesh.get_group(ZONE.to_owned(), x, y, z, true), Some(0));
                assert_eq!(
                    mesh.get_closest_node_id(ZONE.to_owned(), x, y, z, true),
                    Some(id)
                );
            }
            assert_direct_route_both_ways(&mesh, a, b);
            // On the diagonal the nearest centroid can be the collapsed
            // face's. Queries must still enter and leave either side.
            let on_diagonal = [0.375, 0.0, 0.625];
            assert_direct_route_both_ways(&mesh, a, on_diagonal);
            assert_direct_route_both_ways(&mesh, b, on_diagonal);
        }
    }
}

#[wasm_bindgen_test]
fn collinear_bridge_keeps_the_height_change_at_a_ramp() {
    let mut mesh = PathfindingWasm::new();
    let vertices = [
        [-2.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.0, 0.0, -2.0],
        [0.0, 0.0, 0.0],
        [0.0, 2.0, 2.0],
    ];
    mesh.create_zone(
        ZONE.to_owned(),
        vertices.concat(),
        vec![1, 0, 2, 3, 1, 0, 3, 1, 4],
        0.001,
    )
    .expect("the collinear face joins the floor to the ramp");
    let a = [1.0, 0.0, -1.0];
    let b = [1.0, 0.5, 0.5];
    for ([sx, sy, sz], [tx, ty, tz]) in [(a, b), (b, a)] {
        let output = Float32Array::from([SENTINEL; 9].as_slice());
        let count = mesh.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, &output);
        assert_eq!(count, 2);
        assert_eq!(
            output.to_vec(),
            [
                [1.0, 0.0, 0.0],
                [tx as f32, ty as f32, tz as f32],
                [SENTINEL; 3]
            ]
            .concat()
        );
    }
}

#[wasm_bindgen_test]
fn a_tangent_route_survives_projection_near_a_portal_endpoint() {
    let vertices = [
        [0.0, 0.0, 0.0],
        [-1.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 2.0],
        [0.0, 0.0, 2.0],
        [0.0, 0.0, 3.0],
        [1.0, 0.0, 3.0],
    ];
    let mut mesh = PathfindingWasm::new();
    mesh.create_zone(
        ZONE.to_owned(),
        vertices.concat(),
        vec![0, 1, 2, 1, 2, 3, 2, 3, 4, 3, 4, 5, 4, 5, 6],
        0.001,
    )
    .expect("the five triangles form a connected strip");

    // Both segments graze the corner at (0, 0, 2). Keep the inputs in f64.
    for (sx, tx) in [(0.00005, -0.00015), (0.0013, -0.0039)] {
        assert_direct_route_both_ways(&mesh, [sx, 0.0, 2.5], [tx, 0.0, 0.5]);
    }
}

#[wasm_bindgen_test]
fn a_tangent_route_survives_translation_in_both_directions() {
    // The line from (0, 0.5) to the last vertex passes exactly through (2, 3).
    for offset in [0.0, 10_000.0, -10_000.0] {
        let vertices = [
            [-1.0, -1.0],
            [2.0, 3.0],
            [2.0, 4.0],
            [5.0, 3.0],
            [4.0, 6.0],
            [4.25, 5.8125],
        ]
        .map(|[x, z]| [offset + x, 0.0, offset + z]);
        let mut mesh = PathfindingWasm::new();
        mesh.create_zone(
            ZONE.to_owned(),
            vertices.concat(),
            vec![0, 1, 2, 1, 2, 3, 2, 3, 4, 3, 4, 5],
            0.001,
        )
        .expect("the four triangles form a connected strip");

        let a = [offset, 0.0, offset + 0.5];
        assert_direct_route_both_ways(&mesh, a.map(f64::from), vertices[5].map(f64::from));
    }
}

#[wasm_bindgen_test]
fn ramp_keeps_both_height_changes_in_a_straight_horizontal_path() {
    let mut mesh = PathfindingWasm::new();
    let vertices = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 1.0],
        [2.0, 1.0, 0.0],
        [2.0, 1.0, 1.0],
        [3.0, 1.0, 0.0],
        [3.0, 1.0, 1.0],
    ];
    // Mixed face winding must not change the directions of interval projections.
    mesh.create_zone(
        ZONE.to_owned(),
        vertices.concat(),
        vec![0, 2, 1, 1, 3, 2, 2, 4, 3, 3, 5, 4, 4, 6, 5, 5, 7, 6],
        0.001,
    )
    .expect("connected ramp builds");
    let output = Float32Array::from([SENTINEL; 12].as_slice());
    let count = mesh.find_path(
        ZONE.to_owned(),
        0,
        0.25,
        0.0,
        0.25,
        2.75,
        1.0,
        0.25,
        &output,
    );
    assert_eq!(count, 3);
    assert_eq!(
        output.to_vec(),
        [
            [1.0, 0.0, 0.25],
            [2.0, 1.0, 0.25],
            [2.75, 1.0, 0.25],
            [SENTINEL; 3]
        ]
        .concat()
    );
}

#[wasm_bindgen_test]
fn full_turn_ramp_reaches_both_ends_through_the_central_vertex() {
    let vertices = [
        [0.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
        [0.0, 1.0, 4.0],
        [-4.0, 2.0, 0.0],
        [0.0, 3.0, -4.0],
        [4.0, 4.0, 0.0],
    ];
    let mut mesh = PathfindingWasm::new();
    mesh.create_zone(
        ZONE.to_owned(),
        vertices.concat(),
        vec![0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5],
        0.001,
    )
    .expect("the ramp builds");

    let a = [1.0, 0.25, 1.0];
    let b = [1.0, 1.75, -1.0];
    for ([sx, sy, sz], [tx, ty, tz]) in [(a, b), (b, a)] {
        let output = Float32Array::from([SENTINEL; 9].as_slice());
        let count = mesh.find_path(ZONE.to_owned(), 0, sx, sy, sz, tx, ty, tz, &output);
        assert_eq!(count, 2);
        assert_eq!(
            output.to_vec(),
            [[0.0; 3], [tx as f32, ty as f32, tz as f32], [SENTINEL; 3]].concat()
        );
    }
}

#[wasm_bindgen_test]
fn nearly_parallel_route_only_writes_interior_crease_crossings() {
    let mut mesh = PathfindingWasm::new();
    let vertices = [
        [0.0, 0.0, 0.0],
        [20.0, 0.0, 0.0],
        [20.0, 10.0, 20.0],
        [0.0, 0.0, 20.0],
    ];
    mesh.create_zone(
        ZONE.to_owned(),
        vertices.concat(),
        vec![0, 1, 2, 0, 2, 3],
        0.001,
    )
    .expect("the folded square builds");

    for z in [0.1251, 0.125000000000002] {
        let output = Float32Array::from([SENTINEL; 6].as_slice());
        let count = mesh.find_path(ZONE.to_owned(), 0, 7.0, 3.5, 7.0, 0.125, 0.0625, z, &output);
        assert_eq!(count, 1);
        assert_eq!(
            output.to_vec(),
            [[0.125, 0.0625, z as f32], [SENTINEL; 3]].concat()
        );
    }

    // A shallow crossing strictly between the endpoints still changes slope.
    let delta = 1.0 / 1024.0;
    let output = Float32Array::from([SENTINEL; 9].as_slice());
    let count = mesh.find_path(
        ZONE.to_owned(),
        0,
        6.0,
        (6.0 - delta) / 2.0,
        6.0 - delta,
        14.0,
        7.0,
        14.0 + delta,
        &output,
    );
    assert_eq!(count, 2);
    assert_eq!(
        output.to_vec(),
        [
            [10.0, 5.0, 10.0],
            [14.0, 7.0, (14.0 + delta) as f32],
            [SENTINEL; 3]
        ]
        .concat()
    );
}

#[wasm_bindgen_test]
fn overlapping_floors_follow_the_connected_ramps_in_both_directions() {
    // A spiral of unit squares. The first and last square share the same XZ footprint.
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for [x, z, near, far] in [
        [0, 0, 0, 0],
        [1, 0, 0, 0],
        [2, 0, 0, 0],
        [2, 1, 0, 1],
        [2, 2, 1, 1],
        [1, 2, 1, 1],
        [0, 2, 1, 1],
        [0, 1, 2, 1],
        [0, 0, 2, 2],
    ] {
        let i = (vertices.len() / 3) as u32;
        vertices.extend(
            [x, near, z, x + 1, near, z, x, far, z + 1, x + 1, far, z + 1].map(|n| n as f32),
        );
        indices.extend([i, i + 1, i + 2, i + 1, i + 3, i + 2]);
    }
    let mut mesh = PathfindingWasm::new();
    mesh.create_zone(ZONE.to_owned(), vertices, indices, 0.001)
        .expect("the spiral builds");
    let mut path = [
        [0.5, 0.0, 0.5],
        [2.0, 0.0, 1.0],
        [2.0, 1.0, 2.0],
        [1.0, 1.0, 2.0],
        [2.0 / 3.0, 2.0, 1.0],
        [0.5, 2.0, 0.5],
    ];
    for _ in 0..2 {
        let output = Float32Array::from([SENTINEL; 18].as_slice());
        let count = mesh.find_path(
            ZONE.to_owned(),
            0,
            0.5,
            path[0][1] as f64,
            0.5,
            0.5,
            path[5][1] as f64,
            0.5,
            &output,
        );
        assert_eq!(count, 5);
        let mut expected = path[1..].concat();
        expected.extend([SENTINEL; 3]);
        assert_eq!(output.to_vec(), expected);
        path.reverse();
    }
}

#[wasm_bindgen_test]
fn starts_on_a_portal_and_keeps_the_exact_target_near_a_corner() {
    let mesh = mesh_with_square_hole();
    let output = Float32Array::from([SENTINEL; 9].as_slice());
    let count = mesh.find_path(ZONE.to_owned(), 0, -3.5, 2.0, -3.5, 1.5, 2.0, -2.5, &output);
    assert_eq!(count, 1);
    assert_eq!(
        output.to_vec(),
        [[1.5, 2.0, -2.5], [SENTINEL; 3], [SENTINEL; 3]].concat()
    );
    let count = mesh.find_path(
        ZONE.to_owned(),
        0,
        -3.5,
        2.0,
        -1.5,
        1.001,
        2.0,
        -0.999,
        &output,
    );
    assert_eq!(count, 2);
    assert_eq!(
        output.to_vec(),
        [[1.0, 2.0, -1.0], [1.001, 2.0, -0.999], [SENTINEL; 3]].concat()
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
