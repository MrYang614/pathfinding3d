# pathfinding3d

[![npm version](https://img.shields.io/npm/v/pathfinding3d)](https://www.npmjs.com/package/pathfinding3d)

[在线演示](https://mryang614.github.io/pathfinding3d/) · [算法说明](docs/algorithm.md) · [更新日志](CHANGELOG.zh-CN.md) · [English](README.md)

**pathfinding3d** 是用于浏览器和 Node.js 的三维导航网格寻路库，核心由 Rust 实现并编译为 WebAssembly。只需提供顶点和三角形索引即可接入 Three.js、Babylon.js、PlayCanvas 或自研引擎。

**1.2.0** 使用 **Polyanya**。搜索时，算法考虑从上一个拐点能看到的整段共享边。即使路径从一条长边的端点附近穿过，也无需把绕到中点的距离算入代价。三角形质心仍用于空间查询。

算法在同一连通分组内优化 **XZ 水平距离**，沿经过的三角形恢复 **Y 高度**，在坡度变化处补充航点。投影重叠的楼层需要通过网格实际连通。坡道上，水平最短路线与三维最短路线可能不同。

## 基准测试

**与 `three-pathfinding` 的首次查询对比**（提交 [`b55cd7e`](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127)）。耗时列按 **pathfinding3d / three-pathfinding** 排列，单位为 **μs/次**。加速比为 JS 耗时除以 WASM 耗时。测试使用 Ryzen 7 7800X3D、Chrome 158 和 Node.js 26.1.0，取 7 轮平均单次耗时的中位数。分组已知，每对起终点每轮只查一次，仅统计双方都返回路径的点对。

| 场景 | 三角形 | 点对 | Chrome μs | 加速比 | Node.js μs | 加速比 |
|---|---:|---:|---:|---:|---:|---:|
| 示例关卡 | 552 | 5,937 | 8.86 / 47.01 | 5.31× | 9.29 / 77.68 | 8.36× |
| 多层塔楼 | 1,274 | 1,972 | 53.60 / 199.75 | 3.73× | 57.37 / 341.02 | 5.94× |
| 圆环 | 2,000 | 1,200 | 10.17 / 235.75 | 23.19× | 10.92 / 345.76 | 31.65× |
| 障碍网格 | 13,276 | 600 | 320.83 / 1497.50 | 4.67× | 274.36 / 2026.80 | 7.39× |

[完整报告与复现步骤](docs/three-pathfinding-benchmark.md) · [逐轮数据 CSV](docs/three-pathfinding-benchmark.csv)

**与旧版 WASM 的路径质量对比**（`6a28a11`，共享边中点 A* 加漏斗算法）。6,600 条路径中，2,826 条的 XZ 长度缩短，3,774 条在误差范围内持平，0 条变长。首次查询耗时在示例关卡增加 10.5%，在障碍网格下降 35.0%。[查看路径长度与耗时](docs/polyanya-benchmark.md)

[在线基准页](https://mryang614.github.io/pathfinding3d/benchmark.html)使用另一个对照包 `three-pathfinding-3d@1.0.9`，重复点对可能命中路径缓存。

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

## 接入导航网格

- 用 `create_zone` 创建命名区域。传入世界坐标下的 `Float32Array` 顶点和从 0 开始的 `Uint32Array` 三角形索引。使用 Z 轴向上的引擎时，先把数据转换到 Y 轴向上的坐标系。
- 用 `get_group` 选择连通分组。启用 `checkPolygon` 时优先判定点是否落在面上，未命中会回退到附近的质心。取得分组 ID 仍可能找不到路径。
- 对网格外的点，可用 `get_closest_point_on_navmesh_surface` 在所有分组中查找三维距离最近的表面点。多层场景中，移动角色前请确认投影落在预期楼层。
- 节点 ID 是**组内局部下标**。调用 `node_center` 或查询分组元数据时，请保留对应的区域和分组。

详见 [API 指南与 Three.js 示例](pkg/README.zh-CN.md)和 [TypeScript 类型声明](pkg/pathfinding3d.d.ts)。

## 本地构建与运行

安装 [Rust](https://rustup.rs/)、[wasm-pack](https://rustwasm.github.io/wasm-pack/)、Node.js 和 pnpm 后，在仓库根目录运行以下命令。

```sh
wasm-pack build --release --target bundler --out-dir target/wasm-pkg
pnpm --dir demo install --frozen-lockfile
node demo/check-paths.mjs target/wasm-pkg
pnpm --dir demo run dev
```

路径检查读取新构建的 `target/wasm-pkg`。Demo、`/benchmark.html` 和 GitHub Pages 使用仓库跟踪的 `pkg/`。构建到 `target/` 会保留该包原样。

## 许可

[MIT](LICENSE)
