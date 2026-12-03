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

状态快照、回滚与重放（逐位确定）：

```ts
import { RollbackSession, decodeWorldState, encodeWorldState } from "@ningy/physics";

const bytes = encodeWorldState(world.saveState()); // 存档或网络同步
world.loadState(decodeWorldState(bytes, 3)); // 之后每一步与保存时的世界逐位相同

const session = new RollbackSession(world, { apply: (w, input) => input?.(w) });
session.advance(predictedInput);
session.correct(lateStep, [actualInput]); // 回到过去，用真实输入重新模拟到当前步
```

## 功能

| 领域     | 包                                                           |
| -------- | ------------------------------------------------------------ |
| 公共入口 | `@ningy/physics`（世界、形状、配置、状态 API）               |
| 基础     | core、memory、math、geometry、ecs、config                    |
| 刚体     | dynamics、collision、constraints、solver、world（2D 与 3D）  |
| 应用     | articulation（链条、布娃娃）、vehicle、character             |
| 可变形体 | particles（XPBD、双向耦合）、softbody（绳、布、软块）        |
| 流体     | fluid（PBF；JavaScript、WebAssembly、SIMD、Worker 计算后端） |
| 工具     | diagnostics（剖析、指标、调试绘制、Parameter Lab）、compute  |

运行时零第三方依赖，核心包只使用 ECMAScript 标准库；WebAssembly 与 Worker 通过特性检测与宿主注入使用。全部公共 API 列在 [docs/api/SURFACE.md](docs/api/SURFACE.md)。

## 平台

模拟在 JavaScript 引擎之间逐位一致：超越函数使用 `StrictMath`（ADR-0012），`pnpm test:browser` 比较各宿主与 Node 的世界状态指纹。

| 平台                                                  | 状态                                                                                                                                                                                                                                                                          |
| ----------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Node.js 22（V8）                                      | 全部测试与基准                                                                                                                                                                                                                                                                |
| Chromium 158（V8）                                    | `pnpm test:browser`：3D / 2D、快照、流体四种后端的指纹与 Node 相同；跨源隔离下 SIMD 与 Worker 可用                                                                                                                                                                            |
| Firefox 153.8 ESR（SpiderMonkey）                     | `pnpm test:browser -- --command "firefox --headless {url}"`：全部指纹与 Node 相同，Worker 后端可用                                                                                                                                                                            |
| WebKitGTK 2.52（JavaScriptCore，Safari 同一引擎家族） | `--command "xvfb-run -a python3.12 tools/browser/webkitgtk.py {url}"`：全部指纹与 Node 相同；没有共享 WebAssembly 内存，Worker 后端跳过                                                                                                                                       |
| Safari                                                | 未直接验证（引擎由 WebKitGTK 覆盖）                                                                                                                                                                                                                                           |
| 微信 / 抖音小游戏                                     | `pnpm minigame:build` 生成 `tools/minigame/wechat`、`tools/minigame/douyin` 项目，在开发者工具或真机上显示 PASS / FAIL；打包在去掉 WebAssembly 的 V8 VM（`pnpm minigame:check`）与 JavaScriptCore（WebKitGTK，`--command`）中全部可运行项与 Node 相同；开发者工具与真机待验证 |

## 开发

```sh
pnpm install --frozen-lockfile
pnpm check       # 类型检查、Lint、格式检查与测试
pnpm example     # 运行 3D 入门示例
pnpm example:2d  # 运行 2D 金字塔示例
pnpm lab         # Parameter Lab：比较预设下的堆叠误差与步长
pnpm benchmark   # 性能基准（pnpm benchmark compute：计算后端对照）
pnpm test:browser   # 无头 Chromium 与 Node 的逐位对照
pnpm api:check      # 公共 API 与 docs/api/SURFACE.md 一致
pnpm release:check  # 打包、检查、离线安装与导入全部包（不发布）
pnpm minigame:build # 生成微信 / 抖音小游戏冒烟测试项目
pnpm minigame:check # 在受限 VM 中运行小游戏打包
```

包尚未发布：版本为 0.0.0，许可为 UNLICENSED，`publishConfig.access` 为 restricted。发布需要明确授权，流程见 [RELEASING.md](RELEASING.md)。

开发环境使用 Node.js 22 及以上与仓库锁定的 pnpm。架构见 [ARCHITECTURE.md](ARCHITECTURE.md)，进度见 [PROGRESS.md](PROGRESS.md)，路线见 [ROADMAP.md](ROADMAP.md)，性能数据见 [BENCHMARKS.md](BENCHMARKS.md)，架构决策见 [docs/adr](docs/adr/README.md)。
