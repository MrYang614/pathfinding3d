# pathfinding3d 与 three-pathfinding 性能对比

2026-12-14 在 Windows 11 x64、AMD Ryzen 7 7800X3D 上实测。两个运行环境使用同一份 Vite 产物和 Three.js 0.179.1。所有耗时单位均为 **μs/次**，取预热后 7 轮平均单次耗时的中位数。加速比为上游 JS 耗时除以当前分支 WASM 耗时。可下载[逐轮数据 CSV](three-pathfinding-benchmark.csv)。

- **WASM** 使用 `codex/optimize-navmesh-queries` 的工作区代码，含基于 `6a28a11` 的已暂存 Polyanya 改动。Rust 源码目录的 Git 树为 `2562833bb31f6bc3b01b4f6e4df8f305b173f026`。使用 Rust 1.92.0 和 wasm-pack 0.14.0 构建 release。
- **JS** 使用 [donmccurdy/three-pathfinding 的 main 提交 b55cd7e](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127) 中的 `src/Pathfinding.js`。运行环境分别为 Headless Chrome 158.0.8127.109 和 Node.js 26.1.0。

## 首次寻路

每轮重建区域，每个点对只查一次。分组已知，计时包括公开接口调用和结果输出。每秒查询数按 1,000,000 除以未取整的单次耗时估算。

| 环境 | 场景 | 三角形 | 点对/轮 | WASM μs | JS μs | 加速比 | WASM 次/秒 | JS 次/秒 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Chrome | 示例关卡 | 552 | 5,937 | 9.69 | 58.53 | 6.04× | 103,252 | 17,085 |
| Chrome | 多层塔楼 | 1,274 | 1,920 | 50.16 | 243.12 | 4.85× | 19,938 | 4,113 |
| Chrome | 圆环 | 2,000 | 1,200 | 10.83 | 259.92 | 23.99× | 92,308 | 3,847 |
| Chrome | 障碍网格 | 13,276 | 600 | 263.17 | 1720.67 | 6.54× | 3,800 | 581 |
| Node.js | 示例关卡 | 552 | 5,937 | 10.47 | 78.63 | 7.51× | 95,555 | 12,718 |
| Node.js | 多层塔楼 | 1,274 | 1,920 | 45.50 | 421.53 | 9.26× | 21,977 | 2,372 |
| Node.js | 圆环 | 2,000 | 1,200 | 10.77 | 368.01 | 34.16× | 92,833 | 2,717 |
| Node.js | 障碍网格 | 13,276 | 600 | 278.05 | 2437.56 | 8.77× | 3,596 | 410 |

## 建区与分组查询

建区包含 WASM 的 `create_zone` 或 JS 的 `createZone` 加 `setZoneData`。分组查询调用 `get_group` 或 `getGroup`，均启用 `checkPolygon`。

| 环境 | 场景 | 建区 WASM μs | 建区 JS μs | 加速比 | 分组 WASM μs | 分组 JS μs | 加速比 |
|---|---|---:|---:|---:|---:|---:|---:|
| Chrome | 示例关卡 | 343.33 | 606.67 | 1.77× | 0.500 | 6.822 | 13.65× |
| Chrome | 多层塔楼 | 873.33 | 1620.00 | 1.85× | 0.729 | 21.146 | 29.00× |
| Chrome | 圆环 | 1270.00 | 2020.00 | 1.59× | 0.548 | 41.917 | 76.54× |
| Chrome | 障碍网格 | 8033.33 | 18800.00 | 2.34× | 0.846 | 303.667 | 359.08× |
| Node.js | 示例关卡 | 364.10 | 1090.72 | 3.00× | 0.649 | 7.622 | 11.75× |
| Node.js | 多层塔楼 | 866.21 | 2536.87 | 2.93× | 0.768 | 23.361 | 30.43× |
| Node.js | 圆环 | 1222.20 | 4251.96 | 3.48× | 0.548 | 47.388 | 86.48× |
| Node.js | 障碍网格 | 8909.37 | 32549.33 | 3.65× | 1.087 | 304.174 | 279.84× |

## 重复寻路

轮换前 256 对起终点，预热两遍。当前分支命中路径缓存，上游每次重新计算。下表只适用于完全相同的查询重复出现的场景。

| 环境 | 场景 | WASM μs | JS μs | 加速比 |
|---|---|---:|---:|---:|
| Chrome | 示例关卡 | 0.198 | 52.734 | 265.85× |
| Chrome | 多层塔楼 | 0.217 | 240.234 | 1108.73× |
| Chrome | 圆环 | 0.208 | 287.891 | 1387.29× |
| Chrome | 障碍网格 | 0.201 | 1843.359 | 9152.00× |
| Node.js | 示例关卡 | 0.226 | 69.434 | 307.80× |
| Node.js | 多层塔楼 | 0.196 | 372.462 | 1896.07× |
| Node.js | 圆环 | 0.205 | 381.392 | 1864.15× |
| Node.js | 障碍网格 | 0.229 | 2867.390 | 12543.20× |

## 测量条件与复现

- 使用上游 `level.nav.glb` 和 `tower-big.glb` 的世界坐标。圆环采用[上游基准](https://github.com/donmccurdy/three-pathfinding/blob/b55cd7e825c5bd01965083f2543b13048a7d4127/benchmark/index.benchmark.js)的参数 `RingGeometry(5, 20, 50, 20)`，旋转到 XZ 平面。96 × 80 网格包含三个矩形障碍。顶点合并容差为 0.001。
- 固定种子 62，等概率选三角形并在其内部采样。用独立实例筛选双方均能完成的同组查询。两边各自取得分组 ID，共用 Float32 精度的坐标。计时排除采样、模型解码和模块加载。WASM 复用 `Float32Array(3072)`，JS 复用输入 `Vector3` 并返回航点数组。
- 每个场景先预热一轮，随后交替执行两种实现。为降低计时器精度对短操作的影响，分组查询在 WASM 端整批循环至至少 16,000 次，JS 端一遍。重复寻路分别循环 128 遍和 2 遍。CSV 给出各项每轮调用次数和实测值。

从仓库根目录运行。基准直接加载仓库的 `pkg/`。首次准备时将上游检出到 `target/three-pathfinding`，已有该目录可跳过克隆并核对提交。

```sh
git clone https://github.com/donmccurdy/three-pathfinding.git target/three-pathfinding
git -C target/three-pathfinding checkout --detach b55cd7e825c5bd01965083f2543b13048a7d4127
pnpm --dir demo install --frozen-lockfile
node demo/benchmark-three-pathfinding.mjs
node demo/benchmark-three-pathfinding.mjs --browser
```

Node.js 将结果写到 `target/three-benchmark/node.json`。用 Chrome 打开最后一条命令打印的本地地址即可运行浏览器基准，页面完成后显示 JSON。
