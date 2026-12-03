# @ningy/physics-world

物理世界外观（Facade）：`PhysicsWorld3D` 与 `PhysicsWorld2D`。

两者继承 `PhysicsWorldBase`（模板方法）：生命周期、配置、预设、管线、物理岛、休眠与事件只实现一次，维度相关的积分、约束准备、求解、质量合成与位姿 API 由子类提供。

- 生命周期：刚体与碰撞体都是 ECS 实体；领域存储（`RigidBodyStore3`、`ColliderStore3`）注册为 ECS 组件存储，经物理 API 或 `world.ecs.despawn` 删除时都会释放碰撞体、代理、接触与配置覆盖。
- 模拟管线：内置阶段（`STAGE`）是按名称约束排序的 ECS 系统，扩展阶段通过 `world.pipeline.add` 插入。顺序：配置更新 → 力场 → 速度积分 → 碰撞包围盒 → Broad Phase → Narrow Phase → 约束准备 → 速度求解 → 位置积分 → 位置求解 → 连续碰撞 → 物理岛与休眠 → 收尾。
- 时间步：`step(frameDelta)` 使用固定步长累加器（时间缩放、单帧上限、最大步数），每个固定步可再分为若干子步；`simulate()` 精确推进一个固定步。
- 物理岛与休眠：每步以并查集按接触分组；岛内全部刚体静止超过 `timeToSleep` 时整岛休眠，运动刚体接触休眠刚体时将其唤醒。
- 运行时配置：`configure`、`applyPreset`、`configureSystem`、`configureBody`、`configureGroup`、`configureCollider`，变更在下一步开始（或按 `immediate` 策略立即）生效；内置预设见 `BUILTIN_PRESETS`。
- 事件与查询：接触开始 / 结束事件（`contactBegan` / `contactEnded`，亦可从 ECS 事件队列读取）、射线、AABB 查询、统计信息。
- 连续碰撞（`collision.continuous`，默认开启）：一步内运动超过 `continuousThreshold` × 最小碰撞体尺度的动态物体，对静态碰撞体求最早撞击时刻并回退到该位姿（保留速度），防止穿透薄墙；`statistics.continuousBodyCount` 记录回退的物体数。设计见 [ADR-0006](../../docs/adr/0006-convex-collision-and-continuous.md)。
- 关节：`createJoint(descriptor)` 以世界坐标的锚点与轴创建关节（2D：`distance`、`revolute`、`prismatic`、`weld`、`mouse`；3D：`spherical`、`revolute`、`prismatic`、`fixed`、`distance`、`mouse`）。`limits`、`motor`、`spring` 出现即启用，运行时用 `setJointLimits` / `setJointMotor` / `setJointSpring` 修改；`getJointAngle`、`getJointTranslation`、`getJointForce`、`getJointTorque` 读取坐标与上一子步的约束反力；`setMouseTarget` 移动鼠标关节目标。相连物体默认不碰撞（`collideConnected: true` 保留碰撞）；关节参与物理岛与唤醒，随任一物体删除。距离关节没有弹簧与限制时为刚性杆，只有限制时为绳。设计见 [ADR-0005](../../docs/adr/0005-joint-solver.md)。

模拟期间（扩展阶段内）不能直接创建或销毁刚体，应使用 `world.ecs.commands`。

## 2D

`PhysicsWorld2D` 使用平面位姿（位置 + 角度）与标量角速度 / 力矩，支持圆、凸多边形（≤ 8 顶点）与胶囊。

- 向量输入接受 `[x, y]` 或 `{ x, y }`；重力配置为 `[x, y]`，存储为 `world.gravity` 的 x、y 分量。
- `fixedRotation: true` 锁定旋转。
- 速度求解默认使用 2×2 法向块求解器（`solver.blockSolving`），两点流形一次迭代即可得到精确的法向冲量；病态流形自动退回顺序扫描。
