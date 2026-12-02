# @ningy/physics-constraints

约束定义，与求解算法分离。

- `ContactConstraintStore3`：每步由接触流形构建的约束行（SoA）：公共接触点的偏移 rA / rB、法向与切向（连续正交基）、有效质量、准备时的法向相对速度、累积冲量与热启动数据，以及用于位置修正的刚体局部锚点。
- `prepareContactConstraints3` / `storeContactImpulses3`：从持久接触构建约束并回写冲量。
- `SolverBodyColumns3`：求解器读写的刚体列契约，`RigidBodyStore3` 在结构上满足它。

关节、马达、弹簧与限制属于 Phase 6。
