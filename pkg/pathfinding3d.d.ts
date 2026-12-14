/* tslint:disable */
/* eslint-disable */

export class PathfindingWasm {
    free(): void;
    [Symbol.dispose](): void;
    create_zone(zone_id: string, positions: Float32Array, indices: Uint32Array, tolerance: number): void;
    create_zone_handle(positions: Float32Array, indices: Uint32Array, tolerance: number): number;
    /**
     * Finds a path within a group using Polyanya in the XZ plane (world units).
     * Paths follow connected triangles and include height changes at surface bends.
     * The distance optimized is horizontal, not the 3D length along slopes.
     * Writes packed `x, y, z` waypoints after the start and returns their count.
     * If the buffer is too short, returns the required waypoint count without writing.
     * Returns zero for a missing path or `i32::MIN` for a count above `i32::MAX`,
     * leaving the buffer untouched in either case.
     */
    find_path(zone_id: string, group_id: number, start_x: number, start_y: number, start_z: number, target_x: number, target_y: number, target_z: number, output: Float32Array): number;
    get_closest_node_id(zone_id: string, x: number, y: number, z: number, check_polygon: boolean): number | undefined;
    /**
     * Returns the nearest point on any triangle in the zone, using 3D Euclidean distance.
     * The input and the returned `[x, y, z]` coordinates use the mesh's world units.
     * Returns `None` (JavaScript `undefined`) for a missing zone, a zone without
     * finite triangles, or a query with a non-finite coordinate.
     */
    get_closest_point_on_navmesh_surface(zone_id: string, x: number, y: number, z: number): Float64Array | undefined;
    get_group(zone_id: string, x: number, y: number, z: number, check_polygon: boolean): number | undefined;
    get_group_by_handle(zone_handle: number, x: number, y: number, z: number, check_polygon: boolean): number | undefined;
    group_count(zone_id: string): number | undefined;
    group_count_by_handle(zone_handle: number): number | undefined;
    group_node_centers(zone_id: string, group_id: number): Float64Array | undefined;
    group_node_count(zone_id: string, group_id: number): number | undefined;
    group_node_ids(zone_id: string, group_id: number): Uint32Array | undefined;
    constructor();
    node_center(zone_id: string, group_id: number, node_id: number): Float64Array | undefined;
}
