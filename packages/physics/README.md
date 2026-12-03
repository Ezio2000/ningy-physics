# @ningy/physics

Ningy Physics 的统一入口。

```ts
import { Shapes3D, createWorld3D } from "@ningy/physics";

const world = createWorld3D({
  gravity: [0, -9.81, 0],
  timeStep: 1 / 120,
  solver: { velocityIterations: 12 },
});
const ground = world.createBody({ type: "static" });
world.createCollider(ground, { shape: Shapes3D.box(50, 0.5, 50), position: [0, -0.5, 0] });
const ball = world.createBody({ position: [0, 5, 0] });
world.createCollider(ball, { shape: Shapes3D.sphere(0.5), restitution: 0.5 });
world.step(1 / 60);
```

2D 世界：

```ts
import { Shapes2D, createWorld2D } from "@ningy/physics";

const world = createWorld2D({ gravity: [0, -10] });
const ground = world.createBody({ type: "static", position: [0, -0.5] });
world.createCollider(ground, { shape: Shapes2D.box(50, 0.5) });
const box = world.createBody({ position: [0, 4], angle: 0.3 });
world.createCollider(box, { shape: Shapes2D.box(0.5), friction: 0.6 });
world.step(1 / 60);
```

形状工厂：`Shapes3D`（sphere、box、capsule）、`Shapes2D`（circle、box、polygon、capsule）；`material()` 两个维度通用。

子路径：`@ningy/physics/d3`（3D 世界 API）、`@ningy/physics/d2`（2D 世界 API）、`@ningy/physics/configuration`（参数 Schema 与配置 API）。
