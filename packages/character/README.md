# @ningy/physics-character

3D 运动学胶囊角色控制器（collide and slide）。胶囊是世界中的运动学刚体，动态刚体会与它碰撞；它的运动只来自 `move(displacement, dt)`：

1. 沿剩余位移扫掠胶囊（基于 GJK 的保守推进撞击时刻），在首个命中前 `skinWidth` 处停下，剩余位移沿命中平面滑动。着地时，超过 `maxSlope` 的斜面按竖直墙处理（不能爬上）；空中则沿真实表面滑动，不会挂在边缘。
2. 可行走地面需同时满足：接触点不高于起始脚底 `stepHeight`（PhysX 规则，防止圆形底部把台阶边缘当作斜坡爬上），并且法向足够平缓，或是可行走顶面的边缘（在接触点内侧向下的短射线找到平缓顶面；斜坡上只会找到陡峭的斜面）。
3. 着地时侧向受阻会尝试抬升 `stepHeight` 后前进再落下，落在可行走地面上才接受（台阶）。
4. 着地且没有向上移动时向下吸附 `stepHeight` 以内的地面（下坡、下台阶保持着地）。
5. 推出残余重叠。

阻挡路径的动态刚体沿推动方向被加速到角色的接近速度，冲量不超过 `pushForce`·dt（默认 800 N），摩擦与更重的物体会相应抵抗。

每个固定步在世界推进之前调用一次 `move`：刚体保持起始位姿，速度设为 (目标 − 起点)/dt，由该步把它带到目标，接触看到的是真实速度；`getPosition` 立即返回目标位置。

```ts
const character = createCharacter(world, { position: [0, 1, 0], radius: 0.3, height: 1.8 });
let vy = 0;
// 每个固定步：
vy = character.isGrounded ? 0 : vy - 9.81 * dt;
const result = character.move([vx * dt, vy * dt, vz * dt], dt);
world.simulate();
```

验收场景（`tests/character.test.ts`）：平地行走速度与着地；撞墙停在墙前并保留切向分量；25° 斜坡可上、60° 斜坡受阻；0.2 m 台阶可上、0.5 m 台阶受阻（`stepHeight` 0.3 m）；走下 2 m 平台落地；起跳撞到天花板；推动 50 kg 箱子；箱子落在角色头顶并停留。

限制：只有 3D 胶囊；移动平台不会带动角色（需要用户把平台位移加到 `move`）；每次 `move` 的扫掠与地面探测会分配少量临时对象（射线结果）。
