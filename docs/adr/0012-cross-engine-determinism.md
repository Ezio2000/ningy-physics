# ADR-0012：跨 JavaScript 引擎的确定性（StrictMath）

状态：已接受（补充 ADR-0010 的确定性范围）

## Context

Phase 13 的平台验证在 Firefox 153.8 ESR（SpiderMonkey）与 WebKitGTK 2.52（JavaScriptCore，与 Safari 同一引擎家族）中运行与 Node 22（V8）相同的场景：引擎在每个宿主内部都正确（快照继续、WebAssembly 与标量、Worker 与单线程逐位相同），但三个引擎之间的世界状态哈希不同。ECMAScript 只要求 + − × ÷ 与 `Math.sqrt` 正确舍入，`sin`、`cos`、`atan2`、`acos`、`log`、`hypot` 与 `**` 由实现近似。逐函数指纹显示：相对 V8，SpiderMonkey 的 hypot、sin、cos、pow 不同，JavaScriptCore 的全部超越函数不同；Chromium 158 与 Node 22（两个 V8 版本）的 sin 也不同。跨宿主的回滚网络同步、录像与存档因此无法逐位重现。

## Decision

- 在 core 中提供 `StrictMath`（命名取自 Java 的同名类）：sin、cos、atan、atan2、acos、log 采用 fdlibm（musl）算法，只用正确舍入的运算实现；sin / cos 用三段 π/2 做参数约简（|x| < 2^20·π/2 精确，超出仍确定）；hypot（至多四项）为平方和开方；powInt 为逐次乘法；字访问通过显式小端 DataView。
- 全部包的模拟代码改用 `StrictMath`，整数幂改为 `powInt` 或显式乘积；`SeededRandom.gaussian` 同样改用它。math、geometry、solver 因此依赖 core（最底层，方向不变）。
- 浏览器对照（`pnpm test:browser`）同时比较各函数的指纹：宿主 `Math` 的差异只作信息，`StrictMath` 指纹必须一致。

## Alternatives

- **固定到 V8 的结果**：不可行，不同 V8 版本之间也不同。
- **只在初始化（参数计算）中替换**：每步积分都调用 sin / cos / hypot，仍然发散。
- **查表或低阶多项式**：精度不足或需要额外的误差分析；fdlibm 是经过验证的算法，误差 < 1 ulp。
- **WebAssembly 中实现超越函数**：同样需要自写算法，且只能在有 WebAssembly 的宿主上使用；小游戏不一定支持。

## Rationale

确定性是快照、回滚与重放的前提（ADR-0010）。只依赖正确舍入运算的实现是让所有符合规范的引擎得到相同结果的唯一可移植方法，而这些函数在模拟中的调用量小，替换没有可测的性能代价。

## Consequences

- 收益：Node 22、Chromium 158、Firefox 153.8 ESR、WebKitGTK 2.52 上 3D / 2D 世界与流体（标量、WebAssembly、SIMD）的世界状态指纹相同；小游戏打包在去掉 WebAssembly、crypto、TextEncoder 的 VM 环境中与 Node 相同。
- 代价：同机 A/B 中世界基准没有变慢（平方和 hypot 比 V8 防溢出的 `Math.hypot` 更快，1000 个刚体 p50 5.3 → 5.1–5.3 ms）。`StrictMath.hypot` 不做防溢出缩放（约 1e154 以上溢出）。
- 约束：新代码在模拟路径中不得使用 `Math` 的超越函数与 `**`；评审以 `pnpm test:browser` 的指纹与世界哈希把关。SIMD 后端的结果仍与标量不同（ADR-0011），但在各引擎之间相同。

## Validation

`packages/core/tests/strict-math.test.ts`：与宿主 `Math` 相差 ≤ 1 ulp（atan、atan2、acos 与 V8 逐位相同）、特殊值、固定的黄金值与 6000 个结果的指纹。`pnpm test:browser`（Chromium、`--command` 下的 Firefox 与 WebKitGTK）：世界状态与 `StrictMath` 指纹全部一致。`pnpm minigame:check`：小游戏打包在受限 VM 中全部可运行项通过。
