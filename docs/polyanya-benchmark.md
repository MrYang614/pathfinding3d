# Polyanya 路径质量与耗时

2026-12-14 复测了两个 WASM 构建。**6,600 对查询全部返回路径，其中 2,826 条的 XZ 长度缩短，3,774 条持平，0 条变长。** 首次查询耗时在示例关卡增加 10.5%，在障碍网格下降 35.0%。这两张网格的结果不能保证其他场景也有同样的变化。

- **旧版** 为 [`6a28a11` 的 `pkg/`](https://github.com/MrYang614/pathfinding3d/tree/6a28a11/pkg)，WASM 为 86,628 字节。该提交用共享边中点计算 A* 的通道代价，再用漏斗算法拉直路径。更早的 `1.1.0` 发布提交用三角形质心计算代价，本表未测该提交。
- **新版** 为 [`1.2.0` 发布提交 `dc8d5af` 的 `pkg/`](https://github.com/MrYang614/pathfinding3d/tree/dc8d5af80641ce30cdb91d508d5da28880b13729/pkg)，WASM 为 96,967 字节。[Polyanya](algorithm.md) 在共享边的可见区间上搜索，优化 XZ 距离，随后恢复路径高度。
- **环境** 为 Windows 11 x64、AMD Ryzen 7 7800X3D、Node.js 26.1.0。与 JavaScript 库 `three-pathfinding` 的四场景对比另见 [Chrome 与 Node.js 报告](three-pathfinding-benchmark.md)及[逐轮数据](three-pathfinding-benchmark.csv)。

## 路径质量

长度从起点算到相同的 Float32 终点，单位沿用网格世界坐标。两版 XZ 长度之差的绝对值不超过 `0.00001` 时记为持平。旧版在示例中有 2 条路径停在距终点不足 0.01 的拐点，脚本补上末段后再比较长度。新版全部输出终点。

| 网格 | 旧版平均 XZ 长度 | 新版平均 XZ 长度 | 平均降幅 | 缩短 | 持平 | 变长 |
|---|---:|---:|---:|---:|---:|---:|
| `level.nav.glb` | 6.60817 | 6.42938 | 2.71% | 2,252 | 3,748 | 0 |
| 障碍网格 | 53.55598 | 51.86333 | 3.16% | 574 | 26 | 0 |

示例关卡的平均三维长度从 7.04904 降至 6.93271。由于在坡度变化处补充高度交点，平均航点数从 8.53 增至 10.39。平面障碍网格的平均航点数从 4.63 降至 1.78。航点数量不能直接衡量路径长短，单条路径的三维长度也可能增加。

## 首次查询与缓存命中

| 网格 | 三角形 | 不重复点对 | 旧版首次 μs | 新版首次 μs | 旧版缓存 μs | 新版缓存 μs |
|---|---:|---:|---:|---:|---:|---:|
| `level.nav.glb` | 552 | 6,000 | 8.039 | 8.882 | 0.161 | 0.166 |
| 96 × 80 网格，含三个矩形障碍 | 13,276 | 600 | 395.957 | 257.541 | 0.157 | 0.148 |

[测试脚本](../demo/benchmark-paths.mjs)使用固定种子 62，随机选取三角形并在其内部采样，按第一个包的分组保留同组、不重复的起终点。两版共用输入，焊接容差为 0.001。每轮重建区域，计时只覆盖 `find_path` 调用，包括跨 WASM 边界和写入复用的 `Float32Array(3072)`。

首次查询每对调用一次。缓存测试取前 256 对，预热 3 遍后轮换 100 遍，命中时跳过区间搜索。两版逐轮交换执行顺序，丢弃首轮预热，取随后 7 轮平均单次耗时的中位数。表中单位为 μs/次。

## 复现 WASM 对比

从仓库根目录运行。下列命令将旧包单独提取到 `target/`，保留当前 `pkg/`。

```sh
pnpm --dir demo install --frozen-lockfile
node -e "require('node:fs').mkdirSync('target', { recursive: true })"
git archive --format=tar --prefix=polyanya-baseline/ --output=target/polyanya-baseline.tar 6a28a11:pkg
tar -xf target/polyanya-baseline.tar -C target
node demo/benchmark-paths.mjs target/polyanya-baseline pkg
```

不传路径时，脚本只测当前 `pkg/`。要验证本地 Rust 改动，可先构建到独立目录，再把该目录作为第二个参数。

```sh
wasm-pack build --release --target bundler --out-dir target/wasm-pkg
node demo/benchmark-paths.mjs target/polyanya-baseline target/wasm-pkg
```

## 浏览器 Demo

[在线基准页](https://mryang614.github.io/pathfinding3d/benchmark.html)使用 `three-pathfinding-3d@1.0.9` 作为对照。以下数据来自本地构建的 `1.2.0` Demo。Headless Chrome 158.0.8127.109 使用默认参数，预热一轮后取 7 轮中位数。寻路在 `level.nav.glb` 上轮换 305 对顶点，共调用 1,000 次，包含重复查询和缓存命中。评估不重复查询请看[四场景报告](three-pathfinding-benchmark.md)。

| 操作 | 每轮次数 | Polyanya WASM μs/次 | three-pathfinding-3d μs/次 |
|---|---:|---:|---:|
| 创建区域 | 20 | 270 | 425 |
| 获取分组 | 2,000 | 0.40 | 12.90 |
| 寻路 | 1,000 | 3.40 | 68.70 |

安装 Demo 依赖后运行 `pnpm --dir demo run preview`，打开打印地址下的 `/benchmark.html`。每次启动预览都会重新打包。`pnpm --dir demo run dev` 则启动开发服务，监听 WASM 文件变化。两种模式都直接使用仓库 `pkg/` 中的包，构建到 `target/wasm-pkg` 不会改变页面使用的版本。
