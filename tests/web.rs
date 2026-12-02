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

fn surface_test_mesh(vertices: &[[f32; 3]], indices: &[u32]) -> PathfindingWasm {
    let mut pathfinding = PathfindingWasm::new();
    pathfinding
        .create_zone(ZONE.to_owned(), vertices.concat(), indices.to_vec(), 0.0001)
        .expect("the surface test mesh should build");
    pathfinding
}

#[wasm_bindgen_test]
fn rounds_an_interior_ramp_projection_to_the_nearest_f64() {
    let vertices = [[0.0; 3], [4.0, 1.0, 0.0], [0.0, 0.0, 4.0]];
    let mesh = surface_test_mesh(&vertices, &[0, 1, 2]);
    let point = mesh
        .get_closest_point_on_navmesh_surface(ZONE, 0.5, 1.0, 1.0)
        .expect("the query projects onto the ramp's interior");
    assert_eq!(point.to_vec(), [12.0 / 17.0, 3.0 / 17.0, 1.0]);

    for (height, expected_z) in [(0.125, -0.0_f64), (1.0, 0.0)] {
        let edge = mesh
            .get_closest_point_on_navmesh_surface(ZONE, 0.5, height, -0.0)
            .expect("the query projects onto the ramp's edge");
        assert_eq!(edge.get_index(2).to_bits(), expected_z.to_bits());
    }
}

#[wasm_bindgen_test]
fn returns_the_zone_box_projection_from_a_face_beyond_the_centroid_seed() {
    let vertices = [
        [0.0, -0.0, 0.0],
        [40.0, -0.0, 0.0],
        [0.0, -0.0, 40.0],
        [2.0, -0.0, 2.0],
        [3.0, -0.0, 2.0],
        [2.0, -0.0, 3.0],
    ];
    let mesh = surface_test_mesh(&vertices, &[0, 1, 2, 3, 4, 5]);
    // The smaller face has the nearer centroid. Only the large face contains
    // the zone box projection. Its zero sign depends on the query's height.
    for height in [-0.0, 1.0] {
        let point = mesh
            .get_closest_point_on_navmesh_surface(ZONE, 0.25, height, 0.25)
            .expect("the projection lies on the larger face");
        assert_eq!(point.to_vec(), [0.25, 0.0, 0.25]);
        assert_eq!(
            point.get_index(1).is_sign_negative(),
            height.is_sign_negative()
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
fn projects_a_distant_normal_query_onto_the_sloped_face_centroid() {
    let vertices = [[1.0, 1.0, 1.0], [-1.0, 1.0, 0.0], [0.0, -2.0, -1.0]];
    let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2]);
    // The origin is the centroid and (-1, -1, 2) is perpendicular to this face.
    for distance in [2.0_f64.powi(50), 2.0_f64.powi(60)] {
        let point = pathfinding
            .get_closest_point_on_navmesh_surface(ZONE, -distance, -distance, 2.0 * distance)
            .expect("the normal projects onto the triangle's interior");
        assert_surface_point(&point, [0.0; 3]);
    }
}

#[wasm_bindgen_test]
fn preserves_on_surface_queries_for_each_starting_vertex_of_a_slender_triangle() {
    let length = 2.0_f32.powi(60);
    for (vertices, query) in [
        (
            [[1e8, 1e8, 0.0], [0.0; 3], [1.0, 0.0, 0.0]],
            [1.0, 0.5, 0.0],
        ),
        ([[length; 3], [0.0; 3], [0.0, 1.0, 0.0]], [0.0, 0.5, 0.0]),
    ] {
        for indices in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
            let pathfinding = surface_test_mesh(&vertices, &indices);
            let [x, y, z] = query;
            let point = pathfinding
                .get_closest_point_on_navmesh_surface(ZONE, x, y, z)
                .expect("the query lies on the slender triangle");
            assert_surface_point(&point, query);
        }
    }
}

#[wasm_bindgen_test]
fn finds_the_nearer_island_in_either_group_order_for_a_distant_query() {
    let vertices = [
        [-4.0, 2.0, 2.0],
        [-5.0, 2.0, 2.0],
        [-4.0, 1.0, 2.0],
        [-3.0, 3.0, 0.0],
        [-4.0, 3.0, 0.0],
        [-3.0, 2.0, 0.0],
    ];
    let q = 2.0_f64.powi(28);
    // The nearest vertices have exact squared distances 3q² + 24 and 3q² + 18.
    for indices in [[0, 1, 2, 3, 4, 5], [3, 4, 5, 0, 1, 2]] {
        let pathfinding = surface_test_mesh(&vertices, &indices);
        let point = pathfinding
            .get_closest_point_on_navmesh_surface(ZONE, q, q, q)
            .expect("both islands have a closest surface point");
        assert_surface_point(&point, [-3.0, 3.0, 0.0]);
    }
}

#[wasm_bindgen_test]
fn compares_distant_coplanar_surfaces_before_rounding_their_projections() {
    let vertices = [
        [0.0, 0.0, 0.0],
        [-1.0, 0.0, 1.0],
        [0.0, -1.0, 1.0],
        [1.0, -2.0, 1.0],
        [2.0, -1.0, -1.0],
        [2.0, 1.0, -3.0],
    ];
    // Both islands lie on x + y + z = 0. The normal through the origin
    // meets the first island there. Rounding the other island's nearest
    // point, (35, -25, -10) / 26, moves it slightly off that plane.
    let q = 2.0_f64.powi(60);
    for indices in [[0, 1, 2, 3, 4, 5], [3, 4, 5, 0, 1, 2]] {
        let pathfinding = surface_test_mesh(&vertices, &indices);
        let point = pathfinding
            .get_closest_point_on_navmesh_surface(ZONE, q, q, q)
            .expect("the query projects onto the first island");
        assert_surface_point(&point, [0.0; 3]);
    }
}

#[wasm_bindgen_test]
fn preserves_small_tangential_displacements_when_projecting_onto_a_face() {
    let length = 2.0_f32.powi(60);
    let vertices = [[0.0; 3], [length; 3], [-length, length, -length]];
    let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2]);
    // The face lies in x = z. Only the y displacement survives projection.
    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, f64::from(length), 1.0, -f64::from(length))
        .expect("the query projects onto the face");
    assert_eq!(point.to_vec(), [0.0, 1.0, 0.0]);
}

#[wasm_bindgen_test]
fn preserves_small_displacements_when_projecting_onto_an_edge() {
    let length = 2.0_f32.powi(55);
    let vertices = [
        [-1.0, -1.0, 0.0],
        [length, length, 0.0],
        [-length, length, 0.0],
    ];
    let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2]);
    // The perpendicular from (L, -L) meets the edge y = x at the origin.
    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, f64::from(length), -f64::from(length), 0.0)
        .expect("the query projects onto the edge");
    assert_eq!(point.to_vec(), [0.0; 3]);
}

#[wasm_bindgen_test]
fn retains_an_on_surface_query_far_from_every_vertex() {
    let length = 2.0_f32.powi(60);
    let vertices = [
        [0.0, -4.0 * length, 0.0],
        [length, 0.0, 0.0],
        [0.0, 4.0 * length, 0.0],
    ];
    let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2]);
    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 1.0, 0.0, 0.0)
        .expect("the query is inside the triangle");
    assert_eq!(point.to_vec(), [1.0, 0.0, 0.0]);
}

#[wasm_bindgen_test]
fn chooses_the_closer_face_before_rounding_its_projection() {
    let vertices = [
        [1.5, 1.5, 0.0],
        [1.5, 17.5, 0.0],
        [1.5, 17.5, 1.0],
        [8.5, 7.5, 0.0],
        [1.5, 1.5, 1.0],
    ];
    // At 1.5, u is one ULP. The sloping edge is closer, but its rounded
    // projection appears farther away.
    let u = f64::EPSILON;
    for indices in [[1, 0, 2, 0, 3, 4], [0, 3, 4, 1, 0, 2]] {
        let pathfinding = surface_test_mesh(&vertices, &indices);
        let point = pathfinding
            .get_closest_point_on_navmesh_surface(ZONE, 1.5 + u, 1.5 + 2.0 * u, 0.0)
            .expect("the sloping edge has a closest point");
        assert_eq!(point.to_vec(), [1.5 + 2.0 * u, 1.5 + u, 0.0]);
    }
}

#[wasm_bindgen_test]
fn retains_the_closer_face_when_two_projections_round_to_the_same_point() {
    let vertices = [
        [1.5, 1.5, 0.0],
        [1.5, 1.5, 1.0],
        [2.5, 1.5, 0.0],
        [4.5, 2.5, 0.0],
        [2.5, 5.5, 0.0],
    ];
    let u = f64::EPSILON;
    // The squared edge distances in ULPs squared are 1, 2/5 and 9/17.
    // The nearest edge and the first edge have the same rounded projection.
    let pathfinding = surface_test_mesh(&vertices, &[0, 2, 1, 0, 3, 1, 0, 4, 1]);
    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 1.5 + u, 1.5 + u, 0.0)
        .expect("all three edges have a closest point");
    assert_eq!(point.to_vec(), [1.5 + u, 1.5, 0.0]);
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

#[wasm_bindgen_test]
fn axis_aligned_surface_projections_return_the_expected_zero_sign() {
    for (mesh_z, query_z, expected_z) in [(0.0, -0.0, -0.0_f64), (-0.0, 3.0, 0.0)] {
        let vertices = [[0.0, 0.0, mesh_z], [4.0, 0.0, mesh_z], [0.0, 4.0, mesh_z]];
        let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2]);
        let point = pathfinding
            .get_closest_point_on_navmesh_surface(ZONE, 1.0, 1.0, query_z)
            .expect("the query projects onto the triangle interior");
        assert_eq!(point.to_vec(), [1.0, 1.0, expected_z]);
        assert_eq!(point.get_index(2).to_bits(), expected_z.to_bits());
    }
}

#[wasm_bindgen_test]
fn resolves_nearly_equal_box_projections_in_mesh_order() {
    // The smaller face has the nearer centroid, even at the point where the
    // two surfaces are equally distant.
    let vertices = [
        [0.0, 0.0, 0.0],
        [0.0, 16.0, 0.0],
        [0.0, 0.0, 16.0],
        [2.0, 0.0, 0.0],
        [2.0, 4.0, 0.0],
        [2.0, 0.0, 4.0],
    ];
    for (indices, first_x) in [([0, 1, 2, 3, 4, 5], 0.0), ([3, 4, 5, 0, 1, 2], 2.0)] {
        let pathfinding = surface_test_mesh(&vertices, &indices);
        for (query_x, expected_x) in [
            (1.0_f64.next_down(), 0.0),
            (1.0, first_x),
            (1.0_f64.next_up(), 2.0),
        ] {
            let point = pathfinding
                .get_closest_point_on_navmesh_surface(ZONE, query_x, 1.0, 1.0)
                .expect("both parallel faces have a surface projection");
            assert_eq!(point.to_vec(), [expected_x, 1.0, 1.0]);
        }
    }
}

#[wasm_bindgen_test]
fn ignores_nonfinite_islands_when_computing_surface_bounds() {
    let vertices = [
        [1.0, 0.0, 0.0],
        [1.0, 40.0, 0.0],
        [1.0, 0.0, 40.0],
        [f32::NAN, 10.0, 10.0],
        [f32::NAN, 20.0, 10.0],
        [f32::NAN, 10.0, 20.0],
        [2.0, 0.0, 0.0],
        [2.0, 4.0, 0.0],
        [2.0, 0.0, 4.0],
    ];
    let pathfinding = surface_test_mesh(&vertices, &[0, 1, 2, 3, 4, 5, 6, 7, 8]);
    // The third island's centroid is closest, but the query lies on the first.
    let point = pathfinding
        .get_closest_point_on_navmesh_surface(ZONE, 1.0, 1.0, 1.0)
        .expect("the zone contains two finite triangles");
    assert_eq!(point.to_vec(), [1.0, 1.0, 1.0]);

    let invalid_only = surface_test_mesh(&vertices, &[3, 4, 5]);
    assert!(invalid_only
        .get_closest_point_on_navmesh_surface(ZONE, 1.0, 1.0, 1.0)
        .is_none());
}
