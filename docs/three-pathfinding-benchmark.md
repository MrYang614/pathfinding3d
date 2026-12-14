# pathfinding3d 1.2.0 与 three-pathfinding 性能对比

2026-12-14 在四张导航网格上复测。**首次查询**中，`three-pathfinding` 与 `pathfinding3d` 的耗时比分别为 Chrome **3.73–23.19×**、Node.js **5.94–31.65×**。同一场景下，两库接收相同的起终点。只统计双方都返回路径的查询，因此这些数据反映执行时间，不能用来比较可达率或路径长度。

[逐轮数据 CSV](three-pathfinding-benchmark.csv) · [与旧版 WASM 的路径质量对比](polyanya-benchmark.md) · [Polyanya 实现](algorithm.md)

## 测试版本与读表方法

- **WASM** 使用 [`dc8d5af` 的 `pkg/`](https://github.com/MrYang614/pathfinding3d/tree/dc8d5af80641ce30cdb91d508d5da28880b13729/pkg)，即 `pathfinding3d@1.2.0`。`pathfinding3d_bg.wasm` 为 96,967 字节，SHA-256 为 `54db28e1f494cd9c1733a21a3747df52e93054902badc078ff73fdb1aec7e853`。
- **JS** 使用 [donmccurdy/three-pathfinding 的提交 `b55cd7e`](https://github.com/donmccurdy/three-pathfinding/tree/b55cd7e825c5bd01965083f2543b13048a7d4127) 中的 `src/Pathfinding.js`。[在线基准页](https://mryang614.github.io/pathfinding3d/benchmark.html) 使用另一个 npm 包 `three-pathfinding-3d`，结果见[浏览器 Demo 对比](polyanya-benchmark.md#浏览器-demo)。
- **环境** 为 Windows 11 x64、AMD Ryzen 7 7800X3D、Headless Chrome 158.0.8127.109 和 Node.js 26.1.0。两个运行环境使用同一份 Vite 产物和 Three.js 0.179.1。
- **耗时** 为每轮平均单次耗时的中位数，单位为 μs/次。每个场景先预热一轮，再计时 7 轮，逐轮交换两库的执行顺序。加速比用未舍入的 JS 中位数除以 WASM 中位数。每秒查询数用 1,000,000 除以对应的微秒数估算。数值会随设备、运行环境和网格形状变化。

## 首次寻路

每轮从新建区域开始，每对起终点只查一次。分组已知，计时只覆盖 `find_path` 或 `findPath` 及结果输出。WASM 复用 `Float32Array(3072)`，JS 复用输入 `Vector3` 并返回航点数组。加载模块、解码模型、采样、建区和分组查询均在计时范围外。

| 环境 | 场景 | 三角形 | 点对/轮 | WASM μs | JS μs | 加速比 | WASM 次/秒 | JS 次/秒 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Chrome | 示例关卡 | 552 | 5,937 | 8.86 | 47.01 | 5.31× | 112,871 | 21,272 |
| Chrome | 多层塔楼 | 1,274 | 1,972 | 53.60 | 199.75 | 3.73× | 18,657 | 5,006 |
| Chrome | 圆环 | 2,000 | 1,200 | 10.17 | 235.75 | 23.19× | 98,361 | 4,242 |
| Chrome | 障碍网格 | 13,276 | 600 | 320.83 | 1497.50 | 4.67× | 3,117 | 668 |
| Node.js | 示例关卡 | 552 | 5,937 | 9.29 | 77.68 | 8.36× | 107,612 | 12,873 |
| Node.js | 多层塔楼 | 1,274 | 1,972 | 57.37 | 341.02 | 5.94× | 17,431 | 2,932 |
| Node.js | 圆环 | 2,000 | 1,200 | 10.92 | 345.76 | 31.65× | 91,543 | 2,892 |
| Node.js | 障碍网格 | 13,276 | 600 | 274.36 | 2026.80 | 7.39× | 3,645 | 493 |

## 建区与分组查询

建区包含 WASM 的 `create_zone` 或 JS 的 `createZone` 加 `setZoneData`。分组查询调用 `get_group` 或 `getGroup`，均启用 `checkPolygon`。

| 环境 | 场景 | 建区 WASM μs | 建区 JS μs | 加速比 | 分组 WASM μs | 分组 JS μs | 加速比 |
|---|---|---:|---:|---:|---:|---:|---:|
| Chrome | 示例关卡 | 253.33 | 463.33 | 1.83× | 0.410 | 6.333 | 15.45× |
| Chrome | 多层塔楼 | 680.00 | 1193.33 | 1.75× | 0.541 | 19.422 | 35.91× |
| Chrome | 圆环 | 1000.00 | 1710.00 | 1.71× | 0.399 | 38.250 | 95.91× |
| Chrome | 障碍网格 | 7166.67 | 17000.00 | 2.37× | 0.796 | 275.833 | 346.40× |
| Node.js | 示例关卡 | 262.50 | 812.25 | 3.09× | 0.462 | 6.941 | 15.02× |
| Node.js | 多层塔楼 | 777.57 | 2053.27 | 2.64× | 0.666 | 21.062 | 31.61× |
| Node.js | 圆环 | 1010.01 | 3115.92 | 3.09× | 0.437 | 41.622 | 95.19× |
| Node.js | 障碍网格 | 7117.90 | 23812.60 | 3.35× | 0.753 | 277.149 | 368.09× |

## 重复寻路

取前 256 个点对，预热两遍再循环计时。所有样本均在 64 个航点的缓存上限内。WASM 命中精确坐标缓存，JS 每次重新计算。下表只适用于完全相同的查询反复出现的场景。角色移动后，坐标变化就会导致缓存未命中。

| 环境 | 场景 | WASM μs | JS μs | 加速比 |
|---|---|---:|---:|---:|
| Chrome | 示例关卡 | 0.162 | 46.094 | 284.98× |
| Chrome | 多层塔楼 | 0.159 | 197.656 | 1245.54× |
| Chrome | 圆环 | 0.168 | 229.883 | 1369.60× |
| Chrome | 障碍网格 | 0.214 | 1558.398 | 7295.09× |
| Node.js | 示例关卡 | 0.178 | 69.703 | 390.61× |
| Node.js | 多层塔楼 | 0.176 | 337.928 | 1923.77× |
| Node.js | 圆环 | 0.200 | 371.956 | 1862.57× |
| Node.js | 障碍网格 | 0.161 | 2364.373 | 14643.22× |

## 场景与采样

- 使用上游 `level.nav.glb` 和 `tower-big.glb` 的世界坐标。圆环使用[上游基准](https://github.com/donmccurdy/three-pathfinding/blob/b55cd7e825c5bd01965083f2543b13048a7d4127/benchmark/index.benchmark.js)的参数 `RingGeometry(5, 20, 50, 20)`，旋转到 XZ 平面。96 × 80 网格包含三个矩形障碍。焊接容差为 0.001。
- [测试脚本](../demo/three-pathfinding-suite.mjs)用固定种子 62 等概率选三角形，并在其内部采样。坐标转为 Float32 精度，两库各自查询分组。示例关卡、塔楼、圆环、障碍网格分别生成 6,000、2,000、1,200、600 个不重复的同组点对。用独立实例筛出双方均能返回路径的点对，避免提前填充计时实例的缓存。每轮实际计时共 9,709 对。
- 为降低计时器精度对短操作的影响，分组查询在 WASM 端整批循环至至少 16,000 次，JS 端一遍。重复寻路分别循环 128 遍和 2 遍。CSV 中 `build`、`group`、`unique`、`repeat` 分别对应建区、分组、首次和重复查询，`calls_per_round` 是单轮调用次数。

## 复现

从仓库根目录运行[基准入口](../demo/benchmark-three-pathfinding.mjs)。脚本直接加载当前 `pkg/`。要复测表中版本，请使用上述提交的包。首次准备时将上游检出到 `target/three-pathfinding`，已有目录时先核对提交并保留本地修改。

```sh
git clone https://github.com/donmccurdy/three-pathfinding.git target/three-pathfinding
git -C target/three-pathfinding checkout --detach b55cd7e825c5bd01965083f2543b13048a7d4127
pnpm --dir demo install --frozen-lockfile
node demo/benchmark-three-pathfinding.mjs
node demo/benchmark-three-pathfinding.mjs --browser
```

Node.js 将结果写到 `target/three-benchmark/node.json`。用 Chrome 打开最后一条命令打印的本地地址，页面完成后显示 JSON。`samplesUs` 保存逐轮耗时，`medianUs` 保存各项中位数和加速比。
