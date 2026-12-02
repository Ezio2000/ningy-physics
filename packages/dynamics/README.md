# @ningy/physics-dynamics

刚体状态与运动学内核。

- `RigidBodyStore3`：刚体状态的唯一所有者，SoA 列按实体键控；结构上满足 ECS 存储契约，可由世界注册为刚体组件存储。位置为质心，原点 = 质心 − R·局部质心。
- 质量属性：由碰撞体合成后写入，支持局部旋转轴锁定（限制子空间求逆）。
- 积分内核：半隐式欧拉速度更新（隐式阻尼、速度上限）、位置与四元数积分、世界惯性张量更新。
- 力场：均匀加速度、点引力、线性 / 二次阻力、爆炸冲量。
- `RigidBodyStore2` 与 `integrateVelocities2` / `integratePositions2`：平面刚体，转角存为 (cos, sin)，标量惯量，支持固定旋转；力场 `ForceField2` / `UniformAccelerationField2`。
- `bodySchema`：阻尼、重力系数、速度上限、是否允许休眠，可按世界、分组或单个刚体覆盖。
