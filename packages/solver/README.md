# @ningy/physics-solver

接触求解策略。

- `ContactSolver3`：热启动 → 速度迭代 → 恢复系数 → （位置积分）→ 位置迭代 的求解契约。
- `SequentialImpulseSolver3`：累积冲量的投影 Gauss–Seidel。先摩擦后法向；圆锥或棱锥摩擦；推测接触只限制超出间隙的接近速度；恢复系数在收敛后单独施加（Box2D v3 方式）；非线性 Gauss–Seidel 位置修正（Baumgarte 比例、允许穿透量、单次最大修正）。
- `solverSchema`：迭代次数、热启动、Baumgarte、允许穿透量、最大修正、恢复阈值、摩擦模型。
