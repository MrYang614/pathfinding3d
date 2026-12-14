# pathfinding3d

[![npm version](https://img.shields.io/npm/v/pathfinding3d)](https://www.npmjs.com/package/pathfinding3d)

[Live demo](https://mryang614.github.io/pathfinding3d/) · [Algorithm (中文)](docs/algorithm.md) · [Changelog](CHANGELOG.md) · [简体中文](README.zh-CN.md)

**pathfinding3d** finds routes on triangle navigation meshes in browsers and Node.js. The Rust core runs in WebAssembly. Supply vertices and triangle indices from Three.js, Babylon.js, PlayCanvas or your own engine.

Version **1.2.0** uses **Polyanya**. At each shared edge, it considers the whole interval visible from the last turn. This lets the route cross a long edge near either end without paying for a detour to its midpoint. Triangle centroids are used for spatial lookups.

The search minimizes distance in **XZ** within one connected group. It restores **Y** along the crossed triangles, adding waypoints at changes of slope. Overlapping floors connect only through the mesh. On ramps, the shortest horizontal route can differ from the shortest 3D route.

## Benchmarks

**First queries against `three-pathfinding`** (commit [`b55cd7e`](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127)). The timing columns show **pathfinding3d / three-pathfinding** in **μs per query**. Speedup is JS time divided by WASM time. Each value is the median of seven round averages on a Ryzen 7 7800X3D with Chrome 158 and Node.js 26.1.0. Each pair was queried once per round with the group already known. Only pairs that returned paths in both libraries were timed.

| Mesh | Triangles | Pairs | Chrome μs | Speedup | Node.js μs | Speedup |
|---|---:|---:|---:|---:|---:|---:|
| Level | 552 | 5,937 | 8.86 / 47.01 | 5.31× | 9.29 / 77.68 | 8.36× |
| Tower | 1,274 | 1,972 | 53.60 / 199.75 | 3.73× | 57.37 / 341.02 | 5.94× |
| Ring | 2,000 | 1,200 | 10.17 / 235.75 | 23.19× | 10.92 / 345.76 | 31.65× |
| Obstacle grid | 13,276 | 600 | 320.83 / 1497.50 | 4.67× | 274.36 / 2026.80 | 7.39× |

[Full report and reproduction steps](docs/three-pathfinding-benchmark.md) · [Per-round CSV](docs/three-pathfinding-benchmark.csv)

**Path quality against the previous WASM implementation** (`6a28a11`, portal-midpoint A* and funnel). Of 6,600 routes, 2,826 were shorter in XZ, 3,774 were unchanged within tolerance and none were longer. First queries took 10.5% more time on the level and 35.0% less on the obstacle grid. [Path lengths and timings](docs/polyanya-benchmark.md)

The [interactive benchmark](https://mryang614.github.io/pathfinding3d/benchmark.html) compares a different package, `three-pathfinding-3d@1.0.9`. Repeated pairs can hit the path cache.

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

## Working with a navmesh

- Build a named zone with `create_zone` using world-space `Float32Array` positions and zero-based `Uint32Array` triangle indices. Convert Z-up data to Y-up before querying.
- Use `get_group` to select one connected component. With `checkPolygon = true` it first checks the surface, then falls back to a nearby centroid. A group ID alone does not guarantee a route.
- For off-mesh positions, `get_closest_point_on_navmesh_surface` finds the nearest point in 3D across all groups. Check the result before moving an agent between floors.
- Node IDs are **local to a group**. Keep the zone and group with each node ID when calling `node_center` or reading group metadata.

See the [API guide and Three.js example](pkg/README.md) and [TypeScript declarations](pkg/pathfinding3d.d.ts).

## Build and run locally

With [Rust](https://rustup.rs/), [wasm-pack](https://rustwasm.github.io/wasm-pack/), Node.js and pnpm installed, run these commands from the repository root.

```sh
wasm-pack build --release --target bundler --out-dir target/wasm-pkg
pnpm --dir demo install --frozen-lockfile
node demo/check-paths.mjs target/wasm-pkg
pnpm --dir demo run dev
```

The path check loads the fresh build from `target/wasm-pkg`. The demo and its `/benchmark.html` page load the tracked `pkg/`. GitHub Pages also uses `pkg/`. Building into `target/` leaves that package untouched.

## License

[MIT](LICENSE)
