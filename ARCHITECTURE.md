# 架构

Ningy Physics 由一组 ESM 包组成，依赖构成有向无环图。TypeScript Project References 与运行时依赖方向一致；数值包只使用 ECMAScript 标准库，不依赖任何平台 API。

## 包与依赖

```text
core ──────────────┬─────────────┬──────────────┐
memory (core)      │             │              │
math               │             │              │
geometry (math)    │             │              │
ecs (core, memory) config (core) │              │
                   │             │              │
dynamics (core, memory, math, geometry, config) │
collision (core, memory, math, geometry, config)┘
constraints (core, memory, collision)
solver (config, constraints)
world (core, math, geometry, ecs, config, collision, dynamics, constraints, solver)
diagnostics (core, math, ecs, config, collision, dynamics, constraints, world)
articulation / vehicle / character (world 及其下层包的公开 API)
particles (core, memory, math, geometry, ecs, config, collision, dynamics, world)
softbody (particles)
compute (core)
fluid (core, compute, particles)
physics (公共入口)
```

| 包           | 职责                                                                  |
| ------------ | --------------------------------------------------------------------- |
| core         | 代际句柄、稀疏集、队列、位集合、哈希、确定性随机数、契约错误          |
| memory       | 对齐的 SoA 缓冲区、稠密表、块 / 线性 / 分块分配器、对象池、实体行索引 |
| math         | 向量、矩阵、四元数、变换、特征分解、线性方程组、求根、积分器          |
| geometry     | 包围盒、最近点、射线、支撑映射、质量属性、凸包、GJK / EPA、撞击时刻   |
| ecs          | 实体、组件存储、缓存查询、系统调度、命令缓冲、资源、事件              |
| config       | 参数 Schema、分层配置、事务、预设、快照                               |
| dynamics     | 刚体存储、质量与惯性、积分内核、力场                                  |
| collision    | 形状、碰撞体存储、Broad / Narrow Phase、持久接触、查询                |
| constraints  | 接触约束行与关节存储（雅可比、有效质量、软约束系数、热启动数据）      |
| solver       | 接触求解策略（顺序冲量）与关节速度 / 位置内核                         |
| world        | 物理世界外观、模拟管线、固定步长、物理岛与休眠、关节图、连续碰撞      |
| diagnostics  | 阶段剖析、误差与守恒指标、监视器、调试绘制、Parameter Lab             |
| articulation | 链条与布娃娃构建器                                                    |
| vehicle      | 射线车辆（悬挂、轮胎摩擦圆、发动机、制动、转向）                      |
| character    | 运动学胶囊角色控制器（collide and slide、台阶、斜坡、贴地）           |
| particles    | XPBD 粒子系统：约束集、空间哈希、碰撞体接触与摩擦、刚体双向耦合       |
| softbody     | 绳、布、软块构建器                                                    |
| compute      | WebAssembly 构建器（标量 / SIMD）、线性内存分配、特性检测、Worker 池  |
| fluid        | Position Based Fluids（密度约束、边界密度、XSPH 粘性、计算后端）      |
| physics      | 统一入口、工厂、公共 API 聚合                                         |

## 公共 API 约定

- `@ningy/physics` 是精选的公共入口；各子包导出自己的构建块（存储、内核、Schema），供高级用法与扩展使用。`docs/api/SURFACE.md` 记录全部导出，`pnpm api:check` 防止无意的 API 变更。
- 命名：世界外观与工厂带 `3D` / `2D`（`PhysicsWorld3D`、`createWorld2D`）；维度相关的构建块带 `3` / `2`（`RigidBodyStore3`、`ParticleSystem3`、`CircleShape2`）；没有 2D 对应物的 3D 形状不带后缀。
- 包内部的框架类型（世界基类与其存储接口、并查集、固定步长累加器）不导出。
- 模拟路径中的超越函数一律使用 core 的 `StrictMath`，不使用 `Math.sin` 等与 `**`：后者在不同引擎之间结果不同（ADR-0012）。

## 多范式分工

- **OOD**：`PhysicsWorld3D` / `PhysicsWorld2D`（Facade），共享 `PhysicsWorldBase`（Template Method：生命周期、配置、管线、物理岛、事件只实现一次，维度相关的积分、约束、求解与质量合成由子类提供）；`ContactSolver3` / `ContactSolver2` / `BroadPhase`（Strategy）、`ContactDispatcher`（泛型分派表）、形状（Flyweight）、组件令牌（Factory Method）、预设（Prototype）、配置快照（Memento）、系统组（Composite）。
- **ECS**：刚体与碰撞体是实体；`RigidBodyStore3`、`ColliderStore3` 作为组件存储注册到 ECS 世界，用户组件可与物理组件联合查询；模拟阶段是按名称约束排序的系统。
- **DOD**：刚体、碰撞体、接触、约束、树节点均为 SoA 列，每种记录一个 64 字节对齐的 `ArrayBuffer`；内核以整数行索引遍历，热路径无对象分配。
- **过程式 / 函数式**：数学、几何、积分与求解内核是显式写入输出缓冲区的函数。

## 数据所有权

- 刚体状态唯一属于 `RigidBodyStore3` / `RigidBodyStore2`，碰撞体状态唯一属于 `ColliderStore3` / `ColliderStore2`，二者均按实体键控、交换删除。存储的 `onRemove` 钩子保证无论通过物理 API 还是 ECS 删除，依赖状态（碰撞体、代理、接触、配置覆盖）都会被释放。
- 接触由 `ContactManager3` / `ContactManager2`（共享泛型 `ContactManager`）持有，生命周期跟随 Broad Phase 的胖包围盒重叠；约束行每步重建，冲量写回接触用于热启动。
- 关节状态唯一属于 `JointStore2` / `JointStore3`（ECS 组件 `Joint2` / `Joint3`）；世界基类维护物体 → 关节列表，物体删除时级联删除关节。
- 外部代码只持有句柄（`BodyId`、`ColliderId`、`JointId` 均为实体句柄的品牌子类型），行号只在单步内使用。
- 模拟状态由持有它的类以备忘录（`saveState` / `loadState`）导出，世界逐层聚合为 `PhysicsWorldState`；`version` 类字段是缓存失效标记，加载时递增而不进入快照。以阶段运行的扩展（粒子、流体、车辆）注册为状态扩展。见 ADR-0010。

## 模拟管线

每个固定（子）步按以下阶段执行，扩展阶段通过 `after` / `before` 插入：

1. 配置更新（应用变更、刷新缓存设置）
2. 力场
3. 速度积分（重力、阻尼、速度上限）
4. 碰撞体位姿与包围盒更新
5. Broad Phase 新候选对
6. Narrow Phase 流形更新、接触事件、唤醒
7. 约束准备
8. 热启动、速度迭代、恢复系数、冲量写回
9. 位置积分
10. 位置迭代（非线性 Gauss–Seidel，关节与接触交错）
11. 连续碰撞（快速物体对静态几何回退到撞击时刻）
12. 物理岛与休眠（接触与关节合并）
13. 收尾（清除力、统计）

速度迭代同样先扫关节、再扫接触。诊断工具以调度观察者（`StageProfiler`）或扩展阶段（`WorldMonitor`，位于收尾之后）接入，不改变模拟。

## 配置

参数按 `默认值 → 预设 → 世界 → 系统 → 分组 → 对象` 分层解析，事务提交并通知观察者；世界在模拟边界应用变更，热路径读取已解析的数值。见 [docs/configuration](docs/configuration/README.md) 与 ADR-0003。

## 维度

二维使用平面转角（存为 cos、sin），三维使用单位四元数。两维共享：

- `PhysicsWorldBase`：生命周期、ECS 注册、配置与预设、模拟管线、物理岛与休眠、事件、查询。
- `DynamicAabbTree` / `TreeBroadPhase`：包围盒统一为 6 个浮点数（2D 时 z = 0），插入代价按维度取表面积或周长。
- 泛型 `ContactDispatcher` 与 `ContactManager`：形状对分派、胖包围盒生命周期、特征 ID 与邻近匹配的冲量继承、开始 / 结束事件。
- `solverSchema` 等参数 Schema 与预设。

维度相关的部分各自实现：刚体与碰撞体存储、形状与接触生成、约束行、求解器（3D 补丁摩擦与对称扫描；2D 逐点摩擦与两点法向块求解）。

## 架构决策

见 [docs/adr](docs/adr/README.md)。
