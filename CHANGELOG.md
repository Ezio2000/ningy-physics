# 变更记录

## 开发中

- 建立工作区、ESM 包输出与严格类型检查。
- core：打包为数值的代际句柄、稀疏集、环形缓冲、二叉堆与稳定优先队列、位集合、哈希、确定性随机数。
- memory：对齐 SoA 缓冲区、稠密表、块 / 线性 / 分块分配器、对象池、实体行索引。
- math：向量、矩阵、四元数、变换、Jacobi 特征分解、高斯消元、求根、定步长积分器。
- geometry：包围盒、最近点、射线、支撑映射、质量属性（含闭合多面体与组合体）、段–盒精确最近点。
- ecs：稀疏集组件存储、缓存查询、变更 tick、依赖图调度、命令缓冲、资源与事件。
- config：类型化参数 Schema、分层配置、事务与回滚、预设、快照与 JSON 导入导出。
- dynamics：3D 刚体存储、积分内核、力场。
- collision：3D 形状、动态 AABB 树、接触生成、持久流形、过滤、射线。
- constraints / solver：接触约束与顺序冲量求解（补丁摩擦、对称扫描、恢复系数、位置修正）。
- world：3D 物理世界外观、模拟管线、固定步长、物理岛与休眠、运行时配置与预设。
- physics：统一入口、世界 / 形状 / 材质工厂、入门示例。
- 2D：刚体存储与积分、均匀加速度力场；圆、凸多边形、胶囊及其全部形状对的接触生成；2D 射线；平面接触约束与两点法向块求解器（`solver.blockSolving`）；`PhysicsWorld2D`；入口 `createWorld2D`、`Shapes2D` 与 `@ningy/physics/d2` 子路径；2D 示例（`pnpm example:2d`）。
- 共享设施：`DynamicAabbTree` / `TreeBroadPhase` 支持 2D 与 3D；泛型 `ContactDispatcher` 与 `ContactManager`；`PhysicsWorldBase` 模板基类。
- `@ningy/physics` 的材质类型由 `Material3` 改名为 `Material`（两个维度共用）。
- 性能：2D 速度求解在局部变量中保存行内刚体速度，2D 世界单步提速约 3 倍。
- 基准测试工具与基线数据（含 2D 世界与 2D 窄相场景）。
- 关节（ADR-0005）：2D 距离、铰链、滑动、焊接、鼠标；3D 球铰、铰链、滑动、固定、距离、鼠标；限制、马达、弹簧、相连物体碰撞过滤、物理岛与唤醒、随物体级联删除；`createJoint`、`setJointLimits` / `setJointMotor` / `setJointSpring`、角度 / 位移 / 反力查询。求解器新增 `angularSlop`、`maxAngularCorrection`，接触求解器提供单次扫描接口。
- 凸包与连续碰撞（ADR-0006）：`ConvexHull3`、`ConvexHullShape`、`Shapes3D.convexHull`；GJK、EPA、保守推进 TOI（2D 与 3D）；凸包 SAT 接触与球 / 胶囊–凸包接触；`collideConvexGjk`；世界的 `physics.continuous` 阶段（`collision.continuous`、`collision.continuousThreshold`、`statistics.continuousBodyCount`）。
- 形状提供凸代理 `proxy`；刚体存储提供 `massVersion`。
- articulation（新包）：`createChain3` / `createChain2`、`createRagdoll`、`structureGroup`。
- vehicle（新包）：`createVehicle` / `Vehicle`（悬挂、发动机、制动、转向、摩擦圆、侧倾影响、驻车休眠）。
- character（新包）：`createCharacter` / `CharacterController`（collide and slide、台阶、斜坡限制、贴地、推动动态刚体）。
- particles（新包）：`ParticleSystem3`、`ParticleStore`、`DistanceConstraints`、`VolumeConstraints`、`Attachments`、`SpatialHash3`、`pointShapeDistance`。
- softbody（新包）：`createRope`、`createCloth`、`createSoftBlock`。
- fluid（新包）：`PositionBasedFluid`（ADR-0009）。
- 跨引擎确定性（ADR-0012）：core 的 `StrictMath`（sin、cos、atan、atan2、acos、log、hypot、powInt，fdlibm 算法，只用正确舍入运算）；全部模拟代码改用它，`SeededRandom.gaussian` 亦然；math、geometry、solver 依赖 core。`@ningy/physics` 重新导出 `StrictMath`。浏览器对照支持 `--command`（任意浏览器，页面 POST 结果）、WebKitGTK 启动脚本与函数指纹；小游戏冒烟测试项目（`pnpm minigame:build` / `minigame:check`，esbuild 开发依赖）。
- 发布准备：`pnpm api:report` / `api:check` 与 `docs/api/SURFACE.md`；`pnpm test:browser`（无头 Chromium 与 Node 逐位对照）；`pnpm release:check`；各包 `repository`、`keywords`、`publishConfig.access: restricted`；RELEASING.md 与待发布的 0.1.0 变更说明。不再导出 world 的 `PhysicsWorldBase`、`WorldSetup`、`WorldBodyStore`、`WorldColliderStore`、`WorldContacts`、`WorldJointStore`、`UnionFind`、`FixedTimestep`、`SHAPE2_CODEC`、`SHAPE3_CODEC` 与 fluid 的 `buildFluidModule`（不兼容变更）。
- compute（新包，ADR-0011）：`WasmModuleBuilder`、`Code`、`WasmArena`、`detectCompute`、`WasmWorkerPool`。fluid：`FluidKernels` 策略、`ScalarFluidKernels`、`createWasmFluidKernels`（标量、SIMD、Worker）。基准新增 `compute` 套件，基准用例支持异步工厂与 `teardown`。
- 状态管理（ADR-0010）：core 的 `encodeState` / `decodeState`（二进制状态编码，扩展编码器）与 `encodeUtf8` / `decodeUtf8`；`HandleTable`、`SparseSet`、`DenseArray`、`SoaStore`、`EntityRows`、`BlockAllocator`、ECS 存储与 `World`、刚体 / 碰撞体 / 关节 / 接触存储、`ContactManager`、`DynamicAabbTree`、`TreeBroadPhase`、`ChangeTracker`、`FixedTimestep` 的 `saveState` / `loadState`；世界的 `saveState` / `loadState`、`registerStateExtension`、`encodeWorldState` / `decodeWorldState`、`RollbackSession`、`replay`；粒子系统、流体、车辆与角色控制器的状态。`ConvexHullShape.points` 保存构建输入点；`DynamicAabbTree.isProxy`。
- particles：运动碰撞体按子步位姿参与碰撞；与动态刚体的接触双向耦合（`twoWayCoupling`，默认开启）；粒子摩擦系数（`ParticleInit.friction`）按 `material.frictionCombine` 与碰撞体组合；附着粒子不与所附着刚体碰撞；`forEachSurface` 表面查询；`SpatialHash3.neighborLists`。移除未使用的 `ParticleConstraintSet.beginStep`。
- diagnostics（新包）：`StageProfiler`、`maxPenetration`、能量 / 动量 / 关节误差指标（2D 与 3D）、`WorldMonitor`、`DebugDrawBuffer` 与 `drawWorld3D` / `drawWorld2D`、`runParameterLab` 与 `formatLabResults`；示例 `pnpm lab`。ECS 调度器新增 `observer`（`SchedulerObserver`）。
