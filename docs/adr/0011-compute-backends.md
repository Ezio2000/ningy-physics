# ADR-0011：计算后端（WebAssembly、SIMD 与 Worker）

状态：已接受

## Context

Phase 12 要求与标量基线对照的 Worker、WASM 与 SIMD 后端。约束：零第三方运行时依赖；核心包不使用平台 API；性能结论来自同一次运行中的对照测量；计算后端不能破坏 Phase 11 建立的逐位确定性。热点剖析显示 PBF 流体是当前最重的内核（4000 粒子溃坝约 100–140 ms/步，其中密度、修正与粘性三个循环约占一半），而且它们是 Jacobi 循环：每个粒子只写自己的输出。

## Decision

- **新包 `@ningy/physics-compute`**：运行时生成 WebAssembly 二进制的构建器（`WasmModuleBuilder` / `Code`：导入内存、导出函数、标量 i32 / f64、控制流、f64x2 SIMD）、线性内存上的碰撞分配器（`WasmArena`）、特性检测（`detectCompute`）与共享内存上的 fork–join 线程池（`WasmWorkerPool`）。WebAssembly 与 Worker 是宿主 API，通过特性检测与注入的 `WorkerSpawner` 获得，包内不引用任何平台对象。
- **内核策略接口**：流体的三个循环移到 `FluidKernels`（Strategy）之后，在按流体索引打包的缓冲区上运行（位置、速度、边界密度、输出、CSR 邻域）。`ScalarFluidKernels` 是 JavaScript 基线与默认实现；邻域构建、边界密度（查询碰撞体）与回写仍在 JavaScript 中。
- **WebAssembly 标量内核**逐条对应 JavaScript 内核的运算与结合顺序，因此结果逐位相同（IEEE-754 双精度、`sqrt` 正确舍入、无融合乘加）。
- **SIMD 内核**每次迭代处理两个邻居（f64x2，从两个邻居位置收集），以掩码处理半径外、重合与奇数尾部；两条通道的部分和在最后相加，舍入与标量不同（相对误差 ≤ 1e-12 量级）。
- **Worker 后端**把 Jacobi 循环按粒子区间均分给 Worker 与调用线程，每个粒子只由一个线程按相同顺序计算，结果与单线程相同；调用线程执行第一段后自旋等待（浏览器主线程不能阻塞），Worker 中的异常以标志位上报而不是挂起。
- 没有编译工具链或二进制资源：内核以链式调用书写，模块在 `createWasmFluidKernels` 中生成并异步编译（浏览器主线程同步编译有 4 KB 限制）。

## Alternatives

- **用 Rust / C 编译 WebAssembly**：内核更易写、编译器可自动向量化，但引入构建工具链与二进制资源，且需要额外的确定性对照；对本项目数个小内核而言收益不足以抵消。
- **float32 / f32x4 SIMD**：吞吐量翻倍，但精度下降、与双精度基线不可逐位对照，并改变物理结果。
- **在 Worker 中运行 JavaScript 内核**：不需要 WebAssembly，但需要把粒子数据放入 `SharedArrayBuffer`（改变全部存储的分配方式）；WebAssembly 共享内存天然满足。
- **把邻域构建与边界查询也移入 WebAssembly**：Amdahl 定律下溃坝场景的下一步瓶颈，但需要把碰撞体形状与位姿也放入线性内存，留作后续工作。
- **对刚体求解器做后端**：顺序冲量是 Gauss–Seidel，需要图着色才能并行；V8 对已经局部变量化的标量循环优化充分，WebAssembly 标量收益预计有限（流体上为 1.1–1.2 倍）。

## Rationale

流体内核计算密集、访存规则、天然可并行，是验证后端基础设施的最佳对象；逐位相同的标量 WebAssembly 与 Worker 后端可以在不牺牲确定性的前提下直接替换基线，SIMD 作为可选的精度–速度折中。

## Consequences

- 同一次运行（4 核 Xeon 2.1 GHz、Node 22）中的端到端每步时间：8000 粒子静水，标量 175 ms → wasm 142 → wasm-simd 80 → 3 Worker 64 → SIMD + 3 Worker 47（3.7 倍）；4000 粒子溃坝，146 → 130 → 99 → 89 → 101，邻域频繁重建时单线程的 JavaScript 部分成为瓶颈。
- 后端选择属于设置：快照不包含后端，SIMD 后端与其他后端的模拟轨迹不同。
- 内核的线性内存上限为 1 GiB；后端持有 Worker，使用后需要 `dispose()`。
- 浏览器中的共享内存需要跨源隔离；微信 / 抖音小游戏的 WebAssembly 与 Worker 能力需要在真机上验证（Phase 13）。

## Validation

`packages/compute/tests`：标量与 SIMD 模块、内存增长、特性检测、3 Worker 并行循环与逐元素计算完全相同。`packages/fluid/tests/kernels.test.ts`：随机粒子上三个循环的输出，WebAssembly 标量与 Worker 版本与 JavaScript 完全相同，SIMD 版本相对误差 ≤ 1e-12；流体世界 40 步后的快照字节在 WebAssembly 标量与 Worker 后端下与基线相同。重构前后 60 步溃坝的世界状态 SHA-256 相同。`pnpm benchmark compute` 给出上表。
