# Polyanya 寻路基准

本地实测于 2026-12-13。环境为 Windows x64、AMD Ryzen 7 7800X3D、Node.js 26.1.0、Rust 1.92.0。两版使用相同的 JS 接口和同一组输入。旧版为提交 `6a28a11` 中的 `pkg/`，使用共享边中点 A* 和漏斗算法。新版为本次 Polyanya 的 release 构建。

## 首次查询与缓存命中

在仓库根目录执行以下命令。默认运行 `node demo/benchmark-paths.mjs` 只测当前的 `pkg/`，以下命令额外提取旧包进行对比。

```sh
pnpm --dir demo install --frozen-lockfile
node -e "require('node:fs').mkdirSync('target', { recursive: true })"
git archive --format=tar --prefix=polyanya-baseline/ --output=target/polyanya-baseline.tar 6a28a11:pkg
tar -xf target/polyanya-baseline.tar -C target
node demo/benchmark-paths.mjs target/polyanya-baseline pkg
```

脚本接受两个 bundler 包路径，第一个作为基准。当前 `pkg/` 已更新为 Polyanya，以上命令将旧版单独提取到 `target/`。表中数据采集时两个 WASM 文件分别为 86,628 和 94,526 字节，后续修复会改变构建大小和计时。

每轮重建区域，计时仅覆盖 `find_path` 调用，包含跨 WASM 边界和写入结果。用固定种子 62 在随机三角形内采样，保留同组、不重复的点对。首次查询每对调用一次。缓存测试选前 256 对，预热后轮换 100 次。两版交替运行，去掉首轮预热，取后续 7 轮每次调用平均耗时的中位数。

| 网格 | 三角形 | 不重复点对 | 旧版首次 μs | 新版首次 μs | 旧版缓存 μs | 新版缓存 μs |
|---|---:|---:|---:|---:|---:|---:|
| `level.nav.glb` | 552 | 6,000 | 9.172 | 9.298 | 0.187 | 0.183 |
| 96 × 80 网格，含三个矩形障碍 | 13,276 | 600 | 435.521 | 255.422 | 0.161 | 0.168 |

示例网格首次查询耗时增加 1.4%，大网格下降 41.4%。小幅差异可能受运行环境波动影响。缓存命中不执行区间搜索。

## 路径质量

6,600 对查询均返回路径。长度包含起点到首个输出点的距离，单位为网格世界坐标单位。两版都计到相同的 Float32 终点。旧版在示例中有 2 条路径停在距终点不足 0.01 的拐点，比较长度时补上了末段。新版全部输出终点。按 XZ 长度比较，差异不超过 0.00001 计为相等。

| 网格 | 旧版平均 XZ 长度 | 新版平均 XZ 长度 | 缩短 | 持平 | 变长 |
|---|---:|---:|---:|---:|---:|
| 示例 | 6.60817 | 6.42938 | 2,252 | 3,748 | 0 |
| 障碍网格 | 53.55598 | 51.86333 | 574 | 26 | 0 |

示例的三维平均长度由 7.04904 降至 6.93271。新版在坡度变化处补充高度交点，平均航点从 8.53 增至 10.39。平面障碍网格的平均航点从 4.63 降至 1.78。Polyanya 在此实现中优化水平距离，单条路径的三维长度可能增加。

## Chrome 的 Demo 对比

运行 `pnpm --dir demo run dev`，访问开发服务的 `/benchmark.html`。Demo 和基准页直接导入仓库的 `pkg/pathfinding3d.js`。本地开发禁用依赖预打包，更新 `pkg/pathfinding3d_bg.wasm` 时页面自动刷新。开发和预览服务均返回 `Cache-Control: no-store`。运行 `pnpm --dir demo run preview` 会先从当前 `pkg/` 重新打包。

修改 Rust 后需要将新构建产物同步到 `pkg/`。GitHub Pages 使用提交到仓库的 `pkg/`，只改 Rust 源码不会触发部署。

Headless Chrome 158 使用默认参数，预热一轮后取 7 轮中位数。下表的对照是 `three-pathfinding-3d@1.0.9`。寻路轮换 305 对网格顶点，共调用 1,000 次，包含重复查询和缓存命中，不能据此推断首次搜索的加速比。

| 操作 | 每轮次数 | Polyanya WASM μs/次 | three-pathfinding-3d μs/次 |
|---|---:|---:|---:|
| 创建区域 | 20 | 315 | 465 |
| 获取分组 | 2,000 | 0.45 | 14.00 |
| 寻路 | 1,000 | 3.60 | 80.00 |
