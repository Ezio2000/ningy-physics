# @ningy/physics-vehicle

3D 射线车辆（参考 Bullet `btRaycastVehicle`）。底盘是普通动态刚体，每个车轮是一条从悬挂点沿 −up 的射线；车辆作为力阶段插在 `physics.forces` 与速度积分之间，因此悬挂冲量与重力在同一步积分，静止时没有虚假的阻尼项。

每个子步：

1. 所有车轮的射线与悬挂力 F = k·压缩量 + c·压缩速率（限制在 [0, 最大值]），由同一底盘状态计算后再统一施加，避免一个车轮的冲量在下一个车轮处产生侧滑；
2. 轮胎：驱动轮平分发动机力（沿投影到地面的车轮前向），制动冲量与滚动速度相反且不超过制动力，侧向冲量消除侧滑；纵向与侧向合成后限制在摩擦圆 μ·F·dt 内（`isSliding` 表示打滑）。`rollInfluence` 把侧向冲量的作用点向质心抬升以减小侧倾（Bullet 的 roll influence）。
3. 反作用力施加到动态地面刚体上。

底盘行驶时没有接触，基于速度的休眠判断看不到未平衡的悬挂力；车辆在合力超过重量 1% 或合力矩超过重量 × 最长轮距 1% 时保持底盘唤醒，平衡后可以休眠，`setEngineForce` / `setBrake` / `setSteering` 会唤醒底盘。

```ts
const vehicle = createVehicle(world, {
  chassis,
  wheels: [
    {
      position: [0.9, -0.25, 1.4],
      radius: 0.35,
      restLength: 0.4,
      stiffness: 25000,
      damping: 4000,
      isSteered: true,
    },
    // …
  ],
});
vehicle.setEngineForce(4000);
vehicle.setSteering(0.2);
```

验收场景（1000 kg、k = 25 kN/m、轴距 2.8 m，`tests/vehicle.test.ts`）：静止压缩量等于 M·g/(4k)；加速度 F/M（±3%）；制动距离 v²/(2a)（±10%）；低速转向横摆角速度 v·tan δ / L（±15%）；超过附着极限时打滑且加速度受 μ·g 限制。

限制：车轮没有转动惯量（转速由滚动速度给出）；射线使用上一步的碰撞体位姿（静态地面精确，运动地面滞后一步）；没有空气阻力、差速器与传动模型。
