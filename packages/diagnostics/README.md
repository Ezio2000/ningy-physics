# @ningy/physics-diagnostics

运行时诊断与参数实验，不影响模拟本身（只读世界状态，或作为扩展阶段 / 调度观察者接入）。

- `StageProfiler`：作为 `world.pipeline` 的观察者（`SchedulerObserver`）记录每个阶段的调用次数、总时间、均值、P50 / P95（最近 `window` 次）与最大值。未接入时调度器只多一次分支判断。
- 指标（纯函数，可组合进监视器或实验）：
  - `maxPenetration`：接触点最深穿透（2D / 3D）；
  - `kineticEnergy3/2`、`potentialEnergy3/2`：动能（含转动，锁定轴不计）与重力势能；
  - `linearMomentum3/2`、`angularMomentum3/2`：总动量与关于原点的角动量；
  - `jointErrors3/2`：关节最大线 / 角约束误差（锚点分离、铰链轴偏差、锁定旋转、滑动垂直偏移、刚性距离误差、超出限制量）。
- `WorldMonitor`：在 `physics.finalize` 之后作为扩展阶段（`diagnostics.monitor`）每个子步采样指标，保存全程最小 / 最大 / 均值与最近 `capacity` 个样本。
- 调试绘制：`DebugDrawBuffer`（打包的 `Float32Array` 线段与点，每个带 RGB 颜色，可复用）、`drawWorld3D` / `drawWorld2D`（碰撞体包围盒按刚体状态着色、接触点与法向、关节锚点）。与渲染器无关。
- Parameter Lab：`runParameterLab({ scene, variants, steps, metrics })` 对同一确定性场景依次应用每个变体（预设和 / 或显式配置），记录指标摘要、步长时间分布与生效的配置文档（可用 `configuration.restore` 复现）；`formatLabResults` 输出 Markdown 表格。指标值可完全复现，时间与机器有关。

示例：`pnpm lab`（`examples/parameter-lab/stacking.ts`）比较 10 层堆叠在四个预设下的穿透、漂移、动能与步长，并打印阶段剖析。
