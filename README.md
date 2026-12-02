# Ningy Physics

Ningy Physics 是自研 TypeScript 物理引擎。21 个 ESM 包提供二维与三维刚体、凸体与网格碰撞、关节、角色和车辆，以及二维和三维的粒子、软体和 SPH/PBF 流体。三维还包含四面体有限元。引擎运行时的第三方依赖为零。当前主入口的本地候选版本为 `0.1.0-rc.1`。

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

| 入口                                              | 能做什么                                                             |
| ------------------------------------------------- | -------------------------------------------------------------------- |
| `@ningy/physics/d2`、`/d3`、`/rigidbody`          | 创建相应维度的刚体、材质和关节，计算离散与连续碰撞，执行场景查询     |
| `@ningy/physics/particles`、`/softbody`、`/fluid` | 构建粒子组、XPBD 网格和 SPH/PBF 流体，与刚体或其他粒子组进行双向耦合 |
| `@ningy/physics/configuration`、`/diagnostics`    | 解析分层参数、恢复配置、采样能量、动量、约束误差和时间分布           |

`pnpm lab` 启动浏览器调参实验室。`pnpm playground` 可播放、暂停和逐步观察四个物理场景。`pnpm sandbox` 在命令行执行 JSON 场景，支持保存、恢复和逐步状态哈希。`pnpm profiler` 在浏览器比较 JS、WASM、SIMD 与真实 Worker，支持导出逐次测量结果。用 `pnpm benchmark` 测常用规模，`pnpm benchmark --full` 测完整矩阵。开发环境使用 Node.js 24 或 25 与仓库锁定的 pnpm。运行条件与兼容性验收记录在项目文档中。

- [刚体公共 API](docs/api/rigid-world.md) · [粒子、软体与流体 API](docs/api/multiphysics.md) · [小游戏接入](docs/guides/mini-games.md)
- [架构](ARCHITECTURE.md) · [开发状态与限制](PROGRESS.md) · [性能数据](BENCHMARKS.md) · [路线图](ROADMAP.md)

执行 `pnpm pack:release` 会在临时工作区从源文件重新编译。干净检出会在 `artifacts/npm/<版本>/<提交>/` 写入 21 个压缩包和 SHA-256 清单。有本地修改时，目录名额外包含产物摘要。在另一个项目里执行 `npm install --offline /绝对路径/到该目录/*.tgz` 即可引用示例中的包。每个子包也经过仅安装自身和必要内部依赖的验收。

三维专用入口 `@ningy/physics/d3` 也提供粒子、软体、液体、关节树、角色及车辆。已提供可执行的[双连杆机械臂](examples/articulation/chain.mjs)、[台阶角色](examples/character/steps.mjs)和[四轮车辆](examples/vehicle/drive.mjs)。
