# Ningy Physics

Ningy Physics 是 TypeScript 物理引擎。当前公共入口可运行二维圆盘、三维球体和静态半空间的固定步长模拟。数值计算使用自研 ECS、Float64 连续存储、解析碰撞检测与顺序冲量求解器。所有运行时依赖都属于 `@ningy` 工作区。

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

`pnpm benchmark` 输出逐次采样，`pnpm test:pack` 离线验证 npm 包，`pnpm test:browser` 在后台 Chromium 运行两个世界。浏览器可执行路径可通过 `CHROME_BIN` 指定。开发环境使用 Node.js 24 或 25 与仓库锁定的 pnpm。

[公共 API](docs/api/rigid-world.md) · [架构](ARCHITECTURE.md) · [开发进度](PROGRESS.md) · [基准](BENCHMARKS.md) · [路线图](ROADMAP.md)
