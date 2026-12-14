# pathfinding3d

[![npm version](https://img.shields.io/npm/v/pathfinding3d)](https://www.npmjs.com/package/pathfinding3d)

[在线演示](https://mryang614.github.io/pathfinding3d/) · [算法说明](https://github.com/MrYang614/pathfinding3d/blob/main/docs/algorithm.md) · [更新日志](https://github.com/MrYang614/pathfinding3d/blob/main/CHANGELOG.zh-CN.md) · [English](https://github.com/MrYang614/pathfinding3d/blob/main/pkg/README.md)

**pathfinding3d** 是用于浏览器和 Node.js 的三维导航网格寻路库，核心由 Rust 实现并编译为 WebAssembly。只需提供顶点和三角形索引即可接入 Three.js、Babylon.js、PlayCanvas 或自研引擎。

**1.2.0** 使用 **Polyanya**。搜索时，算法考虑从上一个拐点能看到的整段共享边。即使路径从一条长边的端点附近穿过，也无需把绕到中点的距离算入代价。三角形质心仍用于空间查询。

算法在同一连通分组内优化 **XZ 水平距离**，沿经过的三角形恢复 **Y 高度**，在坡度变化处补充航点。投影重叠的楼层需要通过网格实际连通。坡道上，水平最短路线与三维最短路线可能不同。

## 安装

```bash
npm install pathfinding3d
# pnpm add pathfinding3d
# yarn add pathfinding3d
```

包内提供 ES 模块和 TypeScript 类型声明，导入 `PathfindingWasm` 时自动初始化 WASM。运行环境或打包工具需要支持加载 `.wasm` 模块。Webpack 5 可启用 `experiments.asyncWebAssembly`。

<details>
<summary>Vite 配置</summary>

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

## 快速开始

下面用两个三角形拼成单位正方形。路径可以直线穿过共享边，所以输出只有终点。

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

`find_path` 返回**航点数**。它跳过起点，按 `x, y, z` 三元组写入结果，保留缓冲区未使用的尾部。容量不足时不写入，只返回所需航点数，示例将缓冲区扩至 `3 * count` 个浮点数后重试。无路可达或起终点相同时返回 `0`，航点数超过 `2,147,483,647` 时返回 `-2,147,483,648`，两种情况都不会写入缓冲区。

`route` 返回复用缓冲区的视图。如果需要保留结果，请在下次查询前调用 `path.slice()`。最后一次查询完成后再释放 WASM 实例。

## PathfindingWasm API

[TypeScript 类型声明](https://github.com/MrYang614/pathfinding3d/blob/main/pkg/pathfinding3d.d.ts) · [仓库与本地构建](https://github.com/MrYang614/pathfinding3d/blob/main/README.zh-CN.md)

### 区域与坐标

通过 `new PathfindingWasm()` 创建实例并在各次查询间复用。传入世界坐标顶点 `Float32Array([x, y, z, ...])` 和从 0 开始的三角形索引 `Uint32Array([a, b, c, ...])`。数组长度都必须是 3 的倍数。长度不合法或索引越界会抛出异常。所有输入使用相同的单位，Y 轴向上。

- `create_zone(zoneId, positions, indices, tolerance)` 创建命名区域。复用字符串 ID 会替换网格并清空该区域的路径缓存。替换后请重新查询分组和节点 ID。
- `create_zone_handle(positions, indices, tolerance)` 返回数字句柄，供 `group_count_by_handle` 和 `get_group_by_handle` 使用。调用 `find_path` 需要命名区域。
- `tolerance` 以世界坐标单位控制顶点焊接。每个坐标乘以容差的倒数后向零截断，三个整数键都相同的顶点合并。可先尝试 `0.001`，并检查狭窄缝隙是否仍然保留。

### 空间查询

区域不存在或找不到匹配结果时，以下方法返回 `undefined`。分组 ID 和节点 ID 都可能为 `0`。

| 方法 | 结果 |
|---|---|
| `get_group(zoneId, x, y, z, checkPolygon)` | 返回连通分组 ID。传 `true` 时优先选择 XZ 投影包含查询点且点到平面距离小于 0.01 的三角形，未命中则回退到最近质心。传 `false` 时直接查最近质心。两次搜索都要求质心距离小于 50 个世界单位。 |
| `get_group_by_handle(handle, x, y, z, checkPolygon)` | 用数字句柄执行相同的分组查询。 |
| `get_closest_node_id(zoneId, x, y, z, checkPolygon)` | 返回所选分组内的局部节点 ID。传 `true` 时要求 XZ 投影包含查询点且通过高度检查，传 `false` 时取质心最近的三角形。 |
| `get_closest_point_on_navmesh_surface(zoneId, x, y, z)` | 在所有分组中按**三维欧氏距离**查找最近的表面点，返回 `Float64Array([x, y, z])`。输入坐标非有限值或区域内没有坐标有限的三角形时返回 `undefined`。 |

最近表面点可能在另一个楼层或岛屿上，用作起终点前请确认位置。查询分组不会自动将坐标吸附到网格上。

### 寻路

`find_path(zoneId, groupId, sx, sy, sz, tx, ty, tz, output)` 只搜索指定分组。两个端点都要通过 XZ 投影包含测试，高度要落在对应三角形 Y 范围上下各扩展 0.5 个单位的区间内。请传入网格表面坐标，方法会保留输入的起终点位置。

| 返回值 | 对 `output` 的影响 |
|---|---|
| `count > 0` 且 `3 * count <= output.length` | 写入前 `3 * count` 个浮点数，最后一组为终点，尾部保持原样。 |
| `count > 0` 且 `3 * count > output.length` | 只返回所需航点数，不写入。 |
| `0` | 无路可达或起终点相同，不写入。 |
| `-2147483648` | 航点数超过 32 位有符号整数上限，不写入。 |

每个区域最多缓存 2,048 条结果，包括未找到路径的搜索。超过 64 个航点的路径跳过缓存。只有分组相同、起终点顺序一致且坐标逐位匹配时才命中。

### 元数据与生命周期

请一起保存 `(zoneId, groupId, nodeId)`。节点 ID 从 `0` 到 `group_node_count(zoneId, groupId) - 1`。查不到元数据时返回 `undefined`。

| 方法 | 结果 |
|---|---|
| `group_count(zoneId)` / `group_count_by_handle(handle)` | 连通分组数量。 |
| `group_node_count(zoneId, groupId)` | 分组内三角形数量。 |
| `group_node_ids(zoneId, groupId)` | `Uint32Array`，包含组内局部三角形 ID。 |
| `group_node_centers(zoneId, groupId)` | `Float64Array`，按组内 ID 排列的质心坐标三元组。 |
| `node_center(zoneId, groupId, nodeId)` | 单个质心 `Float64Array([x, y, z])`。 |
| `free()` / `[Symbol.dispose]()` | 释放实例及其所有区域。 |

## Three.js 集成

下列函数加载自包含的 GLB 文件（例如[示例网格](https://github.com/MrYang614/pathfinding3d/blob/main/demo/public/level.nav.glb)），应用世界变换，支持交错存储的顶点属性，并将索引转换成 `Uint32Array`。使用其他模型时，请将 `Navmesh_Mesh` 替换为可走网格的名称。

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

将快速开始中的正方形数据和 `create_zone` 调用替换为 `await loadZone(nav, zone, "/level.nav.glb")`，确保该地址能加载模型，再从加载的网格上选取起终点。Node.js 中请传入完整 URL。

## 基准测试

**与 `three-pathfinding` 的首次查询对比**（提交 [`b55cd7e`](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127)）。耗时列按 **pathfinding3d / three-pathfinding** 排列，单位为 **μs/次**。加速比为 JS 耗时除以 WASM 耗时。测试使用 Ryzen 7 7800X3D、Chrome 158 和 Node.js 26.1.0，取 7 轮平均单次耗时的中位数。分组已知，每对起终点每轮只查一次，仅统计双方都返回路径的点对。

| 场景 | 三角形 | 点对 | Chrome μs | 加速比 | Node.js μs | 加速比 |
|---|---:|---:|---:|---:|---:|---:|
| 示例关卡 | 552 | 5,937 | 8.86 / 47.01 | 5.31× | 9.29 / 77.68 | 8.36× |
| 多层塔楼 | 1,274 | 1,972 | 53.60 / 199.75 | 3.73× | 57.37 / 341.02 | 5.94× |
| 圆环 | 2,000 | 1,200 | 10.17 / 235.75 | 23.19× | 10.92 / 345.76 | 31.65× |
| 障碍网格 | 13,276 | 600 | 320.83 / 1497.50 | 4.67× | 274.36 / 2026.80 | 7.39× |

[完整报告与复现步骤](https://github.com/MrYang614/pathfinding3d/blob/main/docs/three-pathfinding-benchmark.md) · [逐轮数据 CSV](https://github.com/MrYang614/pathfinding3d/blob/main/docs/three-pathfinding-benchmark.csv)

**与旧版 WASM 的路径质量对比**（`6a28a11`，共享边中点 A* 加漏斗算法）。6,600 条路径中，2,826 条的 XZ 长度缩短，3,774 条在误差范围内持平，0 条变长。首次查询耗时在示例关卡增加 10.5%，在障碍网格下降 35.0%。[查看路径长度与耗时](https://github.com/MrYang614/pathfinding3d/blob/main/docs/polyanya-benchmark.md)

[在线基准页](https://mryang614.github.io/pathfinding3d/benchmark.html)使用另一个对照包 `three-pathfinding-3d@1.0.9`，重复点对可能命中路径缓存。

## 许可

[MIT](https://github.com/MrYang614/pathfinding3d/blob/main/LICENSE)
