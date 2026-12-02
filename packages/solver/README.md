# @ningy/physics-solver

接触求解策略。

- `ContactSolver3`：热启动 → 速度迭代 → 恢复系数 → （位置积分）→ 位置迭代 的求解契约。
- `SequentialImpulseSolver3`：累积冲量的投影 Gauss–Seidel（速度阶段同样以局部变量保存行内刚体速度与世界逆惯量）。先摩擦后法向；圆锥或棱锥摩擦；推测接触只限制超出间隙的接近速度；恢复系数在收敛后单独施加（Box2D v3 方式）；非线性 Gauss–Seidel 位置修正（Baumgarte 比例、允许穿透量、单次最大修正）。
- `ContactSolver2` / `SequentialImpulseSolver2`：平面顺序冲量（Box2D v2.4）。逐点摩擦后，两点流形的法向以 2×2 混合线性互补问题精确求解（枚举四种激活集），病态流形退回交替顺序扫描；恢复系数与位置修正同 3D。速度阶段把一行两个刚体的速度保存在局部变量中，每行写回一次（见源码中的测量数据）。
- 单次扫描接口 `solveVelocityIteration` / `solvePositionIteration`，供世界把关节与接触交错求解。
- 关节内核：`warmStartJoints2/3`、`solveJointVelocities2/3`（刚性行、Box2D v3 软弹簧、力限马达、推测式限制；3D 为点 3×3、角度锁定 3×3、铰链 2×2、滑动 2×2 块）、`solveJointPositions2/3`（非线性 Gauss–Seidel，`JointPositionSettings` 给出容差与单次最大修正）。
- `solverSchema`：迭代次数、热启动、Baumgarte、允许穿透量、最大修正、关节角度容差（`angularSlop`，2°）与单次最大角度修正（`maxAngularCorrection`，8°）、恢复阈值、摩擦模型、2D 块求解开关（`blockSolving`）。
