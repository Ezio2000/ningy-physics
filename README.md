# Ningy Physics

Ningy Physics 是一个用 TypeScript 编写的独立物理引擎：ECS 组织实体与模拟阶段，数据导向的 SoA 内核负责计算，公共 API 面向对象，参数通过分层配置系统管理。运行时只依赖工作区内的引擎包。

```ts
import { Shapes3D, createWorld3D } from "@ningy/physics";

const world = createWorld3D({ gravity: [0, -9.81, 0], timeStep: 1 / 120 });
const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
world.createCollider(ground, { shape: Shapes3D.box(20, 0.5, 20) });
const ball = world.createBody({ position: [0, 5, 0] });
world.createCollider(ball, { shape: Shapes3D.sphere(0.5), restitution: 0.6 });

world.step(1 / 60); // 每帧调用
world.configure({ solver: { velocityIterations: 12 } }); // 运行时调参
world.applyPreset("stable-stacking");
```

关节、凸包与连续碰撞：

```ts
const hinge = world.createJoint({
  type: "revolute",
  bodyA: ground,
  bodyB: ball,
  anchor: [0, 6, 0],
  axis: [0, 0, 1],
  limits: { lower: -Math.PI / 4, upper: Math.PI / 4 },
  motor: { speed: 1, maxForce: 50 },
});
const rock = world.createBody({ position: [2, 3, 0] });
world.createCollider(rock, {
  shape: Shapes3D.convexHull([
    [0.4, 0, 0],
    [-0.3, 0.1, 0.1],
    [0, 0.3, 0],
    [0, -0.2, 0.3],
    [0.1, 0, -0.3],
  ]),
});
world.configure({ collision: { continuous: true } }); // 默认开启：高速物体不穿透静态几何
```

2D 世界使用同一套配置、事件与生命周期：

```ts
import { Shapes2D, createWorld2D } from "@ningy/physics";

const world = createWorld2D({ gravity: [0, -10] });
const box = world.createBody({ position: [0, 4], angle: 0.3 });
world.createCollider(box, { shape: Shapes2D.box(0.5), friction: 0.6 });
world.step(1 / 60);
```

## 开发

```sh
pnpm install --frozen-lockfile
pnpm check       # 类型检查、Lint、格式检查与测试
pnpm example     # 运行 3D 入门示例
pnpm example:2d  # 运行 2D 金字塔示例
pnpm lab         # Parameter Lab：比较预设下的堆叠误差与步长
pnpm benchmark   # 性能基准
```

开发环境使用 Node.js 22 及以上与仓库锁定的 pnpm。架构见 [ARCHITECTURE.md](ARCHITECTURE.md)，进度见 [PROGRESS.md](PROGRESS.md)，路线见 [ROADMAP.md](ROADMAP.md)，性能数据见 [BENCHMARKS.md](BENCHMARKS.md)，架构决策见 [docs/adr](docs/adr/README.md)。
