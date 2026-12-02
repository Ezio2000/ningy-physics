# Ningy Physics

Ningy Physics 是使用 TypeScript 实现的物理引擎。当前版本可以运行二维及三维刚体、连续碰撞、距离关节、三维粒子、绳索、布料和流体。18 个 ESM 引擎包使用自研 ECS 与数值内核，运行时第三方依赖为零。

```sh
pnpm install --frozen-lockfile
pnpm check
pnpm example
```

```ts
import { createWorld3D, halfSpace3D, sphere } from "@ningy/physics";

const world = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
const ball = world.createBody({ position: [0, 5, 0], shape: sphere(0.5) });

for (let tick = 0; tick < 240; tick++) world.step();
console.log(world.getBody(ball).position);
```

| 入口                                              | 能做什么                                                               |
| ------------------------------------------------- | ---------------------------------------------------------------------- |
| `@ningy/physics/d2`、`/d3`、`/rigidbody`          | 创建圆盘、球、旋转盒和静态半空间与世界，施力、碰撞、查询及连接距离关节 |
| `@ningy/physics/particles`、`/softbody`、`/fluid` | 构建粒子组、XPBD 网格和 SPH/PBF 流体，与刚体或其他粒子组进行双向耦合   |
| `@ningy/physics/configuration`、`/diagnostics`    | 解析分层参数、恢复配置、采样能量、动量、约束误差和时间分布             |

`pnpm lab` 启动浏览器调参实验室。`pnpm profiler` 在浏览器比较 JS、WASM、SIMD 与真实 Worker，支持导出逐次测量结果。用 `pnpm benchmark` 测常用规模，`pnpm benchmark --full` 测完整矩阵。开发环境使用 Node.js 24 或 25 与仓库锁定的 pnpm。运行条件与兼容性验收记录在项目文档中。

- [刚体公共 API](docs/api/rigid-world.md) · [粒子、软体与流体 API](docs/api/multiphysics.md) · [小游戏接入](docs/guides/mini-games.md)
- [架构](ARCHITECTURE.md) · [开发状态与限制](PROGRESS.md) · [性能数据](BENCHMARKS.md) · [路线图](ROADMAP.md)

关节树、角色与车辆均可通过主入口或独立子路径使用。已提供可执行的[双连杆机械臂](examples/articulation/chain.mjs)、[台阶角色](examples/character/steps.mjs)和[四轮车辆](examples/vehicle/drive.mjs)。
