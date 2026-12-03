# @ningy/physics-geometry

与物理状态无关的几何算法，按维度分为 `d2` 与 `d3`：

- 包围盒：`Aabb3`（含旋转盒的精确包围）、`Aabb2`。
- 最近点：线段、线段对、三角形（Voronoi 区域）、盒体、平面。
- 射线：球、AABB、胶囊、三角形、平面、圆、线段；起点在实体内部时返回 `t = 0`。
- 支撑映射：球、盒、胶囊、圆柱、点集，供 GJK / EPA / MPR 使用。
- 质量属性：球、盒、胶囊、圆柱、闭合多面体（四面体协方差积分）、组合体（平行轴定理）；2D 圆、凸多边形、胶囊。
- 2D 凸包：单调链算法。
- 3D 凸包 `ConvexHull3`：增量构建、共面面合并、边–面邻接、质量属性与射线；退化输入返回 `undefined`。
- 凸体查询（核心点集 + 半径的代理）：`gjkDistance3` / `gjkDistance2`（最近点与距离）、`epaPenetration3`（穿透深度、法向与见证点）、`timeOfImpact3` / `timeOfImpact2`（保守推进；3D 旋转为 slerp）。设计见 [ADR-0006](../../docs/adr/0006-convex-collision-and-continuous.md)。
