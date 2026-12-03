# 架构决策记录

每份 ADR 记录一次影响长期结构的决策，包含背景、决策、替代方案、理由、后果与验证。编号递增，已接受的 ADR 只通过新的 ADR 废止。

| 编号                                                     | 标题                                     | 状态   |
| -------------------------------------------------------- | ---------------------------------------- | ------ |
| [0001](0001-packed-generational-handles.md)              | 打包为数值的代际句柄                     | 已接受 |
| [0002](0002-ecs-storage-and-domain-stores.md)            | 稀疏集组件存储与领域存储接入             | 已接受 |
| [0003](0003-hierarchical-transactional-configuration.md) | 分层、事务化的参数配置                   | 已接受 |
| [0004](0004-contact-solver-stabilization.md)             | 接触求解的稳定化策略                     | 已接受 |
| [0005](0005-joint-solver.md)                             | 关节求解策略                             | 已接受 |
| [0006](0006-convex-collision-and-continuous.md)          | 凸包碰撞、GJK / EPA 与连续碰撞           | 已接受 |
| [0007](0007-physics-applications.md)                     | 物理应用层（铰接结构、车辆、角色控制器） | 已接受 |
| [0008](0008-xpbd-deformables.md)                         | XPBD 可变形体                            | 已接受 |
| [0009](0009-fluid-and-two-way-coupling.md)               | PBF 流体与粒子–刚体双向耦合              | 已接受 |
| [0010](0010-state-snapshots-rollback-replay.md)          | 状态快照、序列化、回滚与重放             | 已接受 |
| [0011](0011-compute-backends.md)                         | 计算后端（WebAssembly、SIMD 与 Worker）  | 已接受 |
| [0012](0012-cross-engine-determinism.md)                 | 跨 JavaScript 引擎的确定性（StrictMath） | 已接受 |
