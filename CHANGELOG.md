# Changelog

[简体中文](CHANGELOG.zh-CN.md) · [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)

## [1.2.0] - 2026-12-14

### Changed

- `find_path` now uses **Polyanya**. It searches visible intervals on shared edges and minimizes horizontal distance in XZ. Triangle centroids still support spatial queries. The previous A* and funnel pipeline used a fixed point per triangle or portal to choose a corridor.
- Paths follow connected triangles across ramps and overlapping floors. The search handles collinear bridge faces and faces collapsed by vertex welding while preserving group-local node IDs.
- Paths can have additional waypoints where the slope changes. A shorter horizontal route can still be longer in 3D.
- Repeated calls reuse search buffers and a per-zone cache keyed by the group and exact endpoint coordinates. Rebuilding a named zone clears its cache.

### Added

- `get_closest_point_on_navmesh_surface` finds the closest point across all groups in a zone by 3D Euclidean distance. [#4](https://github.com/MrYang614/pathfinding3d/issues/4)

### Upgrading

The JavaScript signature and output format are unchanged. `find_path` skips the start and returns a waypoint count. If the buffer is short, allocate `3 * count` floats and retry before reading it. See the [API guide](pkg/README.md), [path quality comparison](docs/polyanya-benchmark.md) and [Chrome and Node.js benchmarks](docs/three-pathfinding-benchmark.md).

## [1.1.0] - 2026-07-14

### Changed

- **Node IDs are group-local.** `get_closest_node_id`, `group_node_ids` and `node_center` use indices from `0` to `group_node_count(zoneId, groupId) - 1` within each group.
- The A* implementation in this release used Euclidean distances between triangle centroids for both edge costs and the heuristic.

### Migration

Resolve the group with `get_group(zoneId, x, y, z, checkPolygon)`. Store `(zoneId, groupId, nodeId)` together and pass the matching group to `find_path` and the metadata APIs. Recompute IDs after rebuilding a zone.

## [1.0.1] - 2026-03-01

Initial npm release with WASM pathfinding API.

## License

[MIT](LICENSE)
