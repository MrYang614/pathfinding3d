# pathfinding3d 寻路算法与实现概览

本文从**性能特征**、**底层模块实现**与**三维引擎兼容性**三方面，说明 `pathfinding3d` 中 NavMesh 式三维寻路的算法结构与工程取舍。实现语言为 **Rust**，通过 **WebAssembly** 暴露给 JavaScript/TypeScript。

---

## 1. 整体管线

库采用经典的 **导航网格（NavMesh）** 工作流：将可走区域表示为三角面片及其邻接图，在图上做 **A\*** 搜索得到多边形序列，再用 **漏斗算法（String Pulling / Funnel）** 把多边形通道拉直为空间折线。

```mermaid
flowchart LR
  subgraph build [构建阶段]
    Mesh[顶点 positions + 索引 indices]
    Weld[容差焊接顶点]
    Tri[三角面与邻接/Portal]
    Group[连通分量分组]
    Idx[GroupData + KD 树 + AABB]
    Mesh --> Weld --> Tri --> Group --> Idx
  end
  subgraph query [查询阶段]
    Pos[世界坐标]
    KD1[KD 最近邻 + 可选多边形判定]
    Astar[A* 在分组内图上搜索]
    Portals[Portal 序列]
    Funnel[3D 漏斗拉直]
    Out[Float32Array 路径点]
    Pos --> KD1 --> Astar --> Portals --> Funnel --> Out
  end
  Idx --> query
```

同一 **Zone** 内可能包含多个 **Group**（互不相连的三角面子图）；`get_group` 决定点落在哪一组，`find_path` 仅在给定 `group_id` 内寻路。

---

## 2. 算法性能：为何快、快在哪里

### 2.1 执行环境与语言层

- **Rust + WASM**：热点路径（网格构建、空间查询、A\*、漏斗）在原生机器码或 WASM 中执行，避免纯 JavaScript 解释执行与频繁装箱的开销。项目 README 中与 `three-pathfinding-3d` 的对比属于**同量级场景下的经验性描述**；具体倍数随网格规模、图密度与硬件变化，应以实际基准测试为准。

![基准测试：pathfinding3d vs three-pathfinding-3d](../benchmark.png)

*Demo navmesh（`level.nav.glb`）：`findPath` **10.4x**，三项合计 **7.3x** vs `three-pathfinding-3d`。可于 [`demo/benchmark.html`](../demo/benchmark.html) 复现。*

- **数值类型**：内部大量使用 `f64`（`glam::DVec3`）做几何与搜索，与 JS 侧 `number` 精度衔接自然；输出写入 `Float32Array` 时再做 `f32` 截断，减小返回路径的内存与带宽。

### 2.2 内存与垃圾回收

- 每个分组复用 `AstarScratch` 和 `PathScratch`。A\* 用位图记录已发现的入口状态，位图按机器字分配，末尾不足一个字时向上取整。
- 一个字中的首个状态被发现时，A\* 将该字的索引加入 `dirty_words`。下次搜索只清零这些字。在 Wasm32 上，每个字覆盖 32 个状态。
- 同次搜索中找到进入同一状态的更低代价时，A\* 更新 `g_score` 和父指针。旧堆项出队时按当前 `g_score` 跳过。
- 每个区域缓存最多 2,048 个近期路径查询，单条缓存路径最多含 64 个航点。缓存按分组和起终点的完整坐标匹配。用同名区域替换网格时会清空该区域的缓存。

### 2.3 查询复杂度（定性）

| 环节 | 典型结构 | 说明 |
|------|----------|------|
| 最近三角形 / 分组 | 三维 KD 树 + AABB 剪枝 | 最近邻平均接近 \(O(\log n)\)，predicate 会过滤无效候选 |
| A\* | 二叉堆 + 邻接表 | 与展开节点数相关；边数约为三角网格邻接规模 |
| 漏斗 | 线性于 Portal 数量 | 对每个 Portal 常数次方向与交点判断 |

---

## 3. 底层模块与具体实现

以下按源码模块对应说明（路径相对于仓库根目录 `src/`）。

### 3.1 `builder.rs`：从原始网格到 Zone

1. **校验**：`positions` 长度为 3 的倍数，`indices` 为三角形索引三元组，且索引不越界。
2. **容差焊接**：用 `tolerance` 将顶点量化到整数格点 `(x/tol, y/tol, z/tol)`，合并近似重合顶点，得到压缩后的 `vertices` 与 `remapped_indices`。
3. **三角形对象**：每个三角形记录 `vertex_indices`、**质心** `center`、`neighbours`、`portals`（共享边上的两个顶点索引）。
4. **邻接与 Portal**：遍历每条无向边 `HashMap<(min,max), tri_idx>`，若同一条边被两个三角形使用则 `bind_neighbour`，双向记录邻接三角形 id 与共享边的顶点对。
5. **分组（Group）**：对 `group_id == -1` 的三角形做 BFS（`VecDeque`）扩散，将连通分量标为 `0..G-1`，再按 `group_id` 聚合成 `ZoneInput.groups`。
6. **组内 ID 重映射**：将三角形 `id` 与 `neighbours` 从构建阶段的全局序号改为各分组内的局部下标 `0..n-1`。

### 3.2 `impls.rs`：分组内图结构 `GroupData`

- `PolygonInput.id` 与邻接表中的邻居下标均为 **分组内局部索引**（`0..nodes.len()-1`）。
- `links` 连续存储有向邻接 `NeighborLink { index, portal, source }`。`neighbour_offsets` 标记每个三角形的出边范围。每条有向邻接的下标对应一个 A\* 入口状态。
- 树形分组记录每个三角形的父边和深度。包含环路的分组在构建时计算各 Portal 的中点，供后续 A\* 查询复用。

### 3.3 `pathfinding.rs`：运行时索引与查询编排

- **`GroupSpatialData`**：每个分组维护全体三角形 **AABB**、每个三角形的 **AABB**、以三角形 **质心** 为点集的 **KD 树**（项为分组内下标）。
- **全局 `node_tree`**：所有分组的 `(group_idx, node_idx)` 挂在同一棵 KD 树上，用于跨分组挑选最近三角形（如 `get_group`）。
- **`compute_group`**：  
  - `check_polygon == true`：在最大距离平方阈值内，KD 搜索 + AABB + **到三角形平面距离** + **点是否在三角形内**（`math` 模块）。  
  - 否则：最近质心 + 分组整体 AABB 约束。
- **`get_closest_node_index`**：分组内 KD + AABB 距离剪枝；可选 `is_vector_in_polygon`（带 **y 方向条带** + 三角形内测试）判定是否落在当前三角形上。
- **`compute_path_points`**：  
  1. 起点、终点各求最近三角形下标；  
  2. `astar_search` 返回按通行顺序排列的 Portal 顶点索引。
  3. 用共享边两端的世界坐标构造 `Portal3` 列表。起点位于首条边上时跳过该边，最后以目标点闭合通道。
  4. 用 `judge_dir`（叉积的 **y 分量**）统一 Portal 左右顺序；  
  5. `funnel3d_into` 生成平滑折线到 `path_scratch.points`；  
  6. `find_path` **跳过第一个点**（起点），将后续点写入调用方 `Float32Array`。命中缓存时直接写入已打包的航点。

### 3.4 `astar.rs`：分组内 A\*

- 树形分组中的任意两个三角形只有一条通道。查询沿父边向上找到共同祖先，拼接两段 Portal 序列。
- 同一个三角形的不同入口分别计价。`BinaryHeap` 优先弹出 `f = g + h` 最小的状态，分数相等时按状态下标决定次序。
- 起始状态使用查询起点，其余状态使用实际入口的 Portal 中点。代价 `g` 累加状态位置之间的三维欧氏距离。
- 对未进入目标三角形的状态，启发式 `h` 取状态位置到实际终点的三维欧氏距离乘以 `0.999`。目标状态的优先级计入入口中点到实际终点的完整距离。
- 沿 `parent` 链从终点回溯，将实际经过的 Portal 逆序整理后交给漏斗算法。

### 3.5 `channel.rs`：三维漏斗与辅助插点

- **`funnel3d_into`**：在 Portal 序列上维护 apex、左右边界点与索引，用 `judge_dir` 判断“右转/左转”约束；必要时 `insert` 在一段 Portal 间按 **线段最近点** 在边上插值（`distance_sq_segment_to_segment`），并在 **xz 平面**上算交点参数 `segment_fraction_xz`，再 `lerp` 出三维点，减少拐角处路径贴边生硬的问题。
- **退化**：无 Portal 时路径退化为起点—终点直线。

### 3.6 `math.rs`：几何原语

- **三角形内点**：三边叉积的 **y 分量** 同号（与水平面 NavMesh 假设一致：可走面大致水平或判定主要依赖 xz 投影与 y 条带）。
- **`is_vector_in_polygon`**：先限制查询点 `y` 在三角形 `y` 范围加 ±0.5，再调用 `is_point_in_triangle`。
- **`point_to_plane_distance`**：点到三角形所在平面的有符号距离，用于分组时“落在面上”的数值容差（如 `0.01`）。
- **`distance_sq_segment_to_segment`**：两线段最近距离的平方及最近点，供漏斗 `insert` 使用。

### 3.7 `kdtree.rs`：三维 KD 树

- **构建**：按深度循环维度 `x → y → z`，对当前点集按该维排序，取中位点建节点，递归左右子树，同时汇总每棵子树的三角形包围盒。
- **最近邻查询**：仅在 `distance < best_distance` 且谓词为真时更新最优；利用 `delta² < best_distance` 决定是否搜索远侧子树。检查多边形时，整棵子树的包围盒若无法包含查询点，可跳过该子树。

### 3.8 `utils.rs` / `lib.rs`

- **Panic hook**：改善 WASM 中 panic 的可读性（便于调试）。
- **对外类型**：`lib.rs` 仅 `pub use pathfinding::PathfindingWasm`，JS 通过 `wasm-bindgen` 调用。

---

## 4. 三维引擎兼容性

本库 **不依赖任何渲染引擎对象**（无 `THREE.Mesh`、无场景图），只要求调用方提供：

- **`positions`**：`[x,y,z, ...]` 的 `f32` 扁平数组（与 WebGL 属性布局一致即可）。
- **`indices`**：三角形索引 `u32`，每三个一组。

因此只要引擎能导出或拼接 **世界空间** 下的顶点与索引（Three.js、Babylon.js、PlayCanvas、Cesium、自研 WebGL/WebGPU 等），即可使用；坐标系与单位由数据决定，库内部不做左手/右手或 Y-up/Z-up 的强制转换。

**集成时注意：**

1. **可走网格质量**：非流形、重复面、过大容差会影响焊接与邻接；Disconnected 区域会落入不同 `group_id`，跨组需业务层处理（如传送或桥接网格）。
2. **“地面”假设**：`judge_dir` 与部分点在三角形内判定依赖 **y 轴** 与水平投影习惯；若可走面为任意朝向的陡坡，需在业务上评估是否适用或是否应预处理网格。
3. **输出约定**：`find_path` 返回的点数对应 `output` 中写入的三元组个数；若缓冲区不足，返回值表示所需长度（见 README API 说明），需调用方扩容后重试。
4. **节点 ID**：对外 API（`get_closest_node_id`、`group_node_ids`、`node_center`）中的三角形 ID 为 **分组内局部下标**，须与 `groupId` 配合使用；详见 [CHANGELOG.zh-CN.md](../CHANGELOG.zh-CN.md)。

---

## 5. 小结

`pathfinding3d` 将 **NavMesh 构建（焊接、邻接、连通分组）**、**KD 树空间查询**、**基于 Portal 中点代价的 A\*** 与 **三维漏斗拉直** 集中在 Rust/WASM 中，并通过 **复用搜索缓冲区** 与 **`Float32Array` 直写** 控制 JS 侧开销，从而在浏览器与 Node 中提供通用的三维寻路后端；与具体三维引擎的耦合点仅有 **网格顶点与索引的序列化格式**。

---

*文档对应实现版本以仓库 `src/` 为准；若后续 API 或几何假设有变更，请同步更新本节。*
