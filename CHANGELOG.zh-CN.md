# 更新日志

[English](CHANGELOG.md) · [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)

## [1.2.0] - 2026-12-14

### 变更

- `find_path` 改用 **Polyanya**，在共享边上搜索可见区间，优化 XZ 平面的水平距离。旧版 A* 先按三角形质心或共享边中点选定通道，再用漏斗算法拉直路径。新版仍使用质心做空间查询。
- 寻路沿相邻三角形穿过坡道和投影重叠的楼层。搜索可通过投影共线的桥接面和顶点焊接造成的折叠面，同时保留组内节点 ID。
- 路径在坡度变化处可能增加航点。水平距离缩短时，三维路径仍可能变长。
- 重复查询复用搜索缓冲区。各区域按分组和起终点的精确坐标缓存结果，重建同名区域会清空对应缓存。

### 新增

- `get_closest_point_on_navmesh_surface` 在区域内所有分组中按三维欧氏距离查找最近的网格表面点。[#4](https://github.com/MrYang614/pathfinding3d/issues/4)

### 升级说明

JavaScript 方法签名和输出格式保持不变。`find_path` 跳过起点，返回航点数。缓冲区不足时，请扩容至 `3 * count` 个浮点数并重试，再读取结果。详见 [API 指南](pkg/README.zh-CN.md)、[路径质量对比](docs/polyanya-benchmark.md)和 [Chrome 与 Node.js 基准](docs/three-pathfinding-benchmark.md)。

## [1.1.0] - 2026-07-14

### 变更

- **节点 ID 改为组内局部索引。** `get_closest_node_id`、`group_node_ids` 和 `node_center` 使用各分组内从 `0` 到 `group_node_count(zoneId, groupId) - 1` 的下标。
- 该版本的 A* 统一使用三角形质心之间的欧氏距离计算边代价和启发值。

### 迁移说明

通过 `get_group(zoneId, x, y, z, checkPolygon)` 获取分组，将 `(zoneId, groupId, nodeId)` 一起保存。调用 `find_path` 和元数据接口时使用对应的分组。重建区域后请重新查询 ID。

## [1.0.1] - 2026-03-01

首个 npm 发布版本，提供 WASM 寻路 API。

## 许可

[MIT](LICENSE)
