# @ningy/physics-collision

2D 与 3D 碰撞检测。

- 形状（Flyweight）：`SphereShape`、`CapsuleShape`（局部 Y 轴）、`BoxShape`。
- `ColliderStore3`：碰撞体状态的唯一所有者（SoA + 形状数组），结构上满足 ECS 存储契约；`onRemove` 钩子在行删除前释放代理与接触。
- Broad Phase：`DynamicAabbTree`（表面积启发式插入、AVL 旋转、胖包围盒、近端优先射线遍历）与 `TreeBroadPhase`（移动缓冲、每对只报告一次；按维度选择表面积或周长代价）。`BroadPhase` 为策略接口，2D 与 3D 共用。
- Narrow Phase：按形状类型对的分派表（注册一个顺序即可服务两个顺序）。球–球、球–胶囊、球–盒、胶囊–胶囊（平行时两点）、胶囊–盒（精确最近点、平行面裁剪、深穿透 SAT）、盒–盒（15 轴 SAT、面轴偏置、参考面裁剪、边–边）。超过 4 个候选点时按最深点与最大支撑面积约简。
- 接触管理：泛型 `ContactManager`（`ContactManager3` / `ContactManager2` 为具体化）；胖包围盒重叠期间持久存在；按特征 ID 继承累积冲量用于热启动；产生开始 / 结束接触事件，传感器只报告重叠。
- 过滤：层 / 掩码 / 组（Box2D 约定）。
- 查询：`raycastColliders3` 最近命中。
- 参数：`collisionSchema`（胖包围盒边距、推测接触距离、边轴容差）、`materialSchema`（密度（3D 按体积、2D 按面积）、摩擦、恢复系数与组合方式）。

## 2D

- 形状：`CircleShape2`、`PolygonShape2`（凸包，最多 8 个顶点，`PolygonShape2.box`）、`CapsuleShape2`。多边形与胶囊统一视为圆角多边形。
- 接触生成：圆–圆；多边形–圆（面 / 顶点区域）；胶囊–圆（核心线段）；多边形 / 胶囊之间按 Box2D v3 方式做双向 SAT，分离时以线段距离识别顶点–顶点，否则裁剪入射边，最多 2 个点。
- `ColliderStore2`、`ContactStore2`、`ContactManager2`（共享的接触生命周期）、`raycastColliders2`。
- Broad Phase 与 3D 共用 `DynamicAabbTree`（2D 使用周长代价，包围盒 z = 0）。
