# 粒子、软体与流体

`ParticleSystem3D` 拥有带质量、半径及寿命的粒子，可独立调用 `step(dt)`。固定粒子的质量倒数为零。扩展在同一批数值列上累加力、积分、投影约束；到期的粒子在子步末尾回收。

`SoftMesh.rope` 和 `SoftMesh.cloth` 在传入的粒子组中创建顶点及 XPBD 约束。固定点、总质量、距离柔度、弯曲柔度及迭代数可指定。布料通过两条对角线抵抗剪切，跨度为两条边的距离约束近似弯曲。销毁网格会移除其顶点和约束。

`new Fluid3D(particles, {method: "pbf"})` 将一个粒子组作为流体材料。`fluid.densities()` 按当前位置返回密度。SPH 或 PBF 的选项通过 `fluid.configuration.update` 调整，在下一粒子步生效。

`connectParticles(world, particles)` 在每个刚体子步里推进粒子，然后处理与球体和半空间的接触。粒子组使用自身重力配置。法向和摩擦冲量对两侧等量反向，刚体可获得角速度。此耦合使用离散检测，每个刚体遍历该粒子组一次。

流体与布料分别使用独立粒子组。用 connectParticles 分别注册 name 为 water 和 cloth 的组，再用 connectParticleGroups(world, "water", "cloth") 连接，支持快照与回滚。移除任一组会解除组间耦合。边界由顶点半径覆盖，间距过大时会出现缝隙。

ParticleEmitter 按固定时间累计每秒发射率。burst 可立即发射指定数量，spread 设置每轴均匀速度偏差。快照保留随机序列、累计发射数和不足一个粒子的余量。

## 二维粒子、流体与弹性体

ParticleSystem2D 以独立的 x、y 列保存点质量，PlanarEmitter 以确定性圆盘采样生成带寿命的粒子。SoftMesh2D 可创建绳索及受拉伸和有向面积约束的三角膜。Fluid2D 的 SPH/PBF 使用面积密度，可选择二维三次样条、Poly6 或 Wendland C2 核。活跃配置控制邻域半径、对称邻居上限、线张力、涡量和边界摩擦。用 fluid.boundaries.replace 设置运动直线壁，通过 fluid.vorticity() 读取有符号的平面涡量。connectParticles2D 接入刚体子步；connectPlanarBoundary 使用线段重心权重传递粒子与整条弹性边之间的冲量。主入口的 openWorld 与 ReplayTimeline 可直接恢复带发射器、弹性体、液体及耦合边界的二维世界。若使用自定义阶段，可传入 extensions2D。
