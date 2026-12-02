# @ningy/physics-constraints

约束定义，与求解算法分离。

- `ContactConstraintStore3`：每步由接触流形构建的约束行（SoA）：公共接触点的偏移 rA / rB、法向与切向（连续正交基）、有效质量、准备时的法向相对速度、累积冲量与热启动数据，以及用于位置修正的刚体局部锚点。
- `prepareContactConstraints3` / `storeContactImpulses3`：从持久接触构建约束并回写冲量。
- `SolverBodyColumns3`：求解器读写的刚体列契约，`RigidBodyStore3` 在结构上满足它。
- `ContactConstraintStore2` / `prepareContactConstraints2` / `storeContactImpulses2`：平面约束行，标量叉积雅可比，逐点切向；两点流形额外存储法向块矩阵 K 及其逆，条件数超过 1000 时不标记为块。`SolverBodyColumns2` 为对应的刚体列契约。

关节、马达、弹簧与限制属于 Phase 6。
