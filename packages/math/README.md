# @ningy/physics-math

无依赖的数学库。

- `Vector2`、`Vector3`、`Vector4`、`Quaternion`、`Rotation2`、`Matrix2`、`Matrix3`、`Matrix4`、`Transform2`、`Transform3`：可变值类型，方法原地写入并返回自身，便于在热路径中预分配复用。
- `orthonormalBasis`：无奇异方向的正交基构造，用于摩擦切向。
- `symmetricEigen3`：Jacobi 对称特征分解，用于惯性主轴。
- `solveLinearSystem`：带部分主元的高斯消元。
- `findRootBisection`、`findRootIllinois`：有界求根。
- `ExplicitEuler`、`Midpoint`、`RungeKutta4`、`SemiImplicitEuler`、`VelocityVerlet`：无分配的定步长积分器。

刚体与约束内核直接在 SoA 数组上展开标量运算，本包类型用于公共 API、几何算法与非批量计算。
