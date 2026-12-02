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

子路径：`@ningy/physics/d3`（3D 世界 API）、`@ningy/physics/configuration`（参数 Schema 与配置 API）。2D 世界尚未实现。
