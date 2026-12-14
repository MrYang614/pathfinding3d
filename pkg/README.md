# pathfinding3d

[![npm version](https://img.shields.io/npm/v/pathfinding3d)](https://www.npmjs.com/package/pathfinding3d)

[Live demo](https://mryang614.github.io/pathfinding3d/) · [Algorithm (中文)](https://github.com/MrYang614/pathfinding3d/blob/main/docs/algorithm.md) · [Changelog](https://github.com/MrYang614/pathfinding3d/blob/main/CHANGELOG.md) · [简体中文](https://github.com/MrYang614/pathfinding3d/blob/main/pkg/README.zh-CN.md)

**pathfinding3d** finds routes on triangle navigation meshes in browsers and Node.js. The Rust core runs in WebAssembly. Supply vertices and triangle indices from Three.js, Babylon.js, PlayCanvas or your own engine.

Version **1.2.0** uses **Polyanya**. At each shared edge, it considers the whole interval visible from the last turn. This lets the route cross a long edge near either end without paying for a detour to its midpoint. Triangle centroids are used for spatial lookups.

The search minimizes distance in **XZ** within one connected group. It restores **Y** along the crossed triangles, adding waypoints at changes of slope. Overlapping floors connect only through the mesh. On ramps, the shortest horizontal route can differ from the shortest 3D route.

## Installation

```bash
npm install pathfinding3d
# pnpm add pathfinding3d
# yarn add pathfinding3d
```

The package ships ES modules and TypeScript declarations. Importing `PathfindingWasm` initializes WASM automatically. Use a runtime or bundler that loads `.wasm` modules. For Webpack 5, enable `experiments.asyncWebAssembly`.

<details>
<summary>Vite configuration</summary>

```bash
npm install -D vite-plugin-wasm vite-plugin-top-level-await
```

```ts
// vite.config.ts
import { defineConfig } from "vite";
import wasm from "vite-plugin-wasm";
import topLevelAwait from "vite-plugin-top-level-await";

export default defineConfig({
  build: { target: "esnext" },
  plugins: [wasm(), topLevelAwait()],
});
```

</details>

## Quick start

The two triangles below form a unit square. The path crosses their shared edge in a straight line, so the only output waypoint is the target.

```js
import { PathfindingWasm } from "pathfinding3d";

const nav = new PathfindingWasm();
const zone = "floor";
const positions = new Float32Array([
  0, 0, 0,   1, 0, 0,
  0, 0, 1,   1, 0, 1,
]);
const indices = new Uint32Array([0, 2, 1, 1, 2, 3]);
nav.create_zone(zone, positions, indices, 0.001);

let output = new Float32Array(3 * 64);
function route(start, target) {
  const group = nav.get_group(zone, ...start, true);
  if (group === undefined) return output.subarray(0, 0);

  while (true) {
    const count = nav.find_path(zone, group, ...start, ...target, output);
    if (count < 0) throw new RangeError("Too many waypoints");
    if (3 * count <= output.length) return output.subarray(0, 3 * count);
    output = new Float32Array(3 * count);
  }
}

const path = route([0.25, 0, 0.25], [0.75, 0, 0.75]);
console.log([...path]); // [0.75, 0, 0.75]
nav.free();
```

`find_path` returns a **waypoint count**. It skips the start and writes packed `x, y, z` triples, leaving the unused tail intact. A short buffer receives no writes. The example grows it to `3 * count` floats and retries. A missing route or identical endpoints return `0` without writing. If the count exceeds `2,147,483,647`, the call returns `-2,147,483,648` without writing.

`route` returns a view of the reusable buffer. Call `path.slice()` before the next query if you need to keep the result. Free the WASM instance after the last query.

## PathfindingWasm API

[TypeScript declarations](https://github.com/MrYang614/pathfinding3d/blob/main/pkg/pathfinding3d.d.ts) · [Repository and local build](https://github.com/MrYang614/pathfinding3d/blob/main/README.md)

### Zones and coordinates

Create one `new PathfindingWasm()` and reuse it across queries. Supply world-space vertices in `Float32Array([x, y, z, ...])` and zero-based triangle indices in `Uint32Array([a, b, c, ...])`. Both lengths must be multiples of three. Invalid lengths or out-of-range indices throw. Use the same units and Y-up convention for all inputs.

- `create_zone(zoneId, positions, indices, tolerance)` builds a named zone. Reusing the string ID replaces the mesh and clears its path cache. Resolve group and node IDs again after replacement.
- `create_zone_handle(positions, indices, tolerance)` returns a numeric handle for `group_count_by_handle` and `get_group_by_handle`. Use a named zone for `find_path`.
- `tolerance` controls vertex welding in world units. Each coordinate is scaled by the reciprocal of the tolerance and truncated toward zero. Vertices with the same three integer keys merge. Start with `0.001` and check that narrow gaps remain open.

### Spatial queries

These methods return `undefined` if the zone or a matching result is missing. Zero is a valid group or node ID.

| Method | Result |
|---|---|
| `get_group(zoneId, x, y, z, checkPolygon)` | Connected group ID. With `true`, prefer a triangle containing the point in XZ with plane distance below 0.01. Fall back to the nearest centroid if this fails. With `false`, go directly to the centroid search. Both searches require a centroid within 50 world units. |
| `get_group_by_handle(handle, x, y, z, checkPolygon)` | Same lookup by numeric handle. |
| `get_closest_node_id(zoneId, x, y, z, checkPolygon)` | Local node ID in the selected group. With `true`, the triangle must contain the point in XZ and pass the height check. With `false`, the closest centroid wins. |
| `get_closest_point_on_navmesh_surface(zoneId, x, y, z)` | `Float64Array([x, y, z])` for the closest surface point by **3D Euclidean distance** across all groups. Non-finite input or a zone without finite triangles yields `undefined`. |

The nearest surface point can be on another floor or island. Check the projected position before using it as an endpoint. A group lookup alone does not snap the position to the mesh.

### Path queries

`find_path(zoneId, groupId, sx, sy, sz, tx, ty, tz, output)` searches only the requested group. Both endpoints must pass the XZ triangle test and fall inside the triangle’s Y range expanded by 0.5 units at either end. Provide positions on the surface. The method keeps your input coordinates.

| Return value | Effect on `output` |
|---|---|
| `count > 0` and `3 * count <= output.length` | Writes the first `3 * count` floats through the target. Leaves the tail intact. |
| `count > 0` and `3 * count > output.length` | Returns the required waypoint count. No writes. |
| `0` | No route or identical endpoints. No writes. |
| `-2147483648` | Count exceeds the signed 32-bit maximum. No writes. |

Each zone caches up to 2,048 results, including unsuccessful searches. Paths with more than 64 waypoints skip the cache. A hit requires the same group and bit-identical start and target coordinates in the same order.

### Metadata and lifetime

Keep `(zoneId, groupId, nodeId)` together. Node IDs range from `0` to `group_node_count(zoneId, groupId) - 1`. Missing metadata returns `undefined`.

| Method | Result |
|---|---|
| `group_count(zoneId)` / `group_count_by_handle(handle)` | Number of connected groups. |
| `group_node_count(zoneId, groupId)` | Number of triangles in the group. |
| `group_node_ids(zoneId, groupId)` | `Uint32Array` of group-local triangle IDs. |
| `group_node_centers(zoneId, groupId)` | `Float64Array` of centroid triples in local ID order. |
| `node_center(zoneId, groupId, nodeId)` | One centroid as `Float64Array([x, y, z])`. |
| `free()` / `[Symbol.dispose]()` | Releases the instance and its zones. |

## Three.js integration

This helper loads a self-contained GLB such as the [demo mesh](https://github.com/MrYang614/pathfinding3d/blob/main/demo/public/level.nav.glb). It applies the world transform, reads interleaved positions and converts indices to `Uint32Array`. For another asset, replace `Navmesh_Mesh` with the walkable mesh’s name.

```js
import { Vector3 } from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

async function loadZone(nav, zone, url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error("Cannot load navmesh");
  const { scene } = await new GLTFLoader().parseAsync(await response.arrayBuffer(), "");
  const mesh = scene.getObjectByName("Navmesh_Mesh");
  if (!mesh?.isMesh) throw new Error("Missing Navmesh_Mesh");
  mesh.updateWorldMatrix(true, false);

  const position = mesh.geometry.getAttribute("position");
  const vertices = new Float32Array(3 * position.count);
  const point = new Vector3();
  for (let i = 0; i < position.count; i++) {
    point.fromBufferAttribute(position, i)
      .applyMatrix4(mesh.matrixWorld)
      .toArray(vertices, 3 * i);
  }
  const index = mesh.geometry.getIndex();
  const triangles = index
    ? Uint32Array.from(index.array)
    : Uint32Array.from({ length: position.count }, (_, i) => i);
  nav.create_zone(zone, vertices, triangles, 0.001);
}
```

In the quick start, replace the sample square and its `create_zone` call with `await loadZone(nav, zone, "/level.nav.glb")`. In Node.js, use an absolute URL. Serve the file at that URL and choose start and target points on the loaded mesh.

## Benchmarks

**First queries against `three-pathfinding`** (commit [`b55cd7e`](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127)). The timing columns show **pathfinding3d / three-pathfinding** in **μs per query**. Speedup is JS time divided by WASM time. Each value is the median of seven round averages on a Ryzen 7 7800X3D with Chrome 158 and Node.js 26.1.0. Each pair was queried once per round with the group already known. Only pairs that returned paths in both libraries were timed.

| Mesh | Triangles | Pairs | Chrome μs | Speedup | Node.js μs | Speedup |
|---|---:|---:|---:|---:|---:|---:|
| Level | 552 | 5,937 | 8.86 / 47.01 | 5.31× | 9.29 / 77.68 | 8.36× |
| Tower | 1,274 | 1,972 | 53.60 / 199.75 | 3.73× | 57.37 / 341.02 | 5.94× |
| Ring | 2,000 | 1,200 | 10.17 / 235.75 | 23.19× | 10.92 / 345.76 | 31.65× |
| Obstacle grid | 13,276 | 600 | 320.83 / 1497.50 | 4.67× | 274.36 / 2026.80 | 7.39× |

[Full report and reproduction steps](https://github.com/MrYang614/pathfinding3d/blob/main/docs/three-pathfinding-benchmark.md) · [Per-round CSV](https://github.com/MrYang614/pathfinding3d/blob/main/docs/three-pathfinding-benchmark.csv)

**Path quality against the previous WASM implementation** (`6a28a11`, portal-midpoint A* and funnel). Of 6,600 routes, 2,826 were shorter in XZ, 3,774 were unchanged within tolerance and none were longer. First queries took 10.5% more time on the level and 35.0% less on the obstacle grid. [Path lengths and timings](https://github.com/MrYang614/pathfinding3d/blob/main/docs/polyanya-benchmark.md)

The [interactive benchmark](https://mryang614.github.io/pathfinding3d/benchmark.html) compares a different package, `three-pathfinding-3d@1.0.9`. Repeated pairs can hit the path cache.

## License

[MIT](https://github.com/MrYang614/pathfinding3d/blob/main/LICENSE)
