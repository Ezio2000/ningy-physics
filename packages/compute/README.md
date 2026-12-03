# @ningy/physics-compute

计算后端的基础设施，零第三方依赖、不使用任何平台 API（WebAssembly 与 Worker 由宿主提供并经特性检测获得）：

- `WasmModuleBuilder` / `Code`：在运行时生成 WebAssembly 二进制模块（导入的线性内存、导出函数、标量 i32 / f64 指令、控制流与 f64x2 SIMD 指令）。内核以类似文本格式的链式调用书写，不需要编译工具链或二进制资源。
- `WasmArena`：线性内存上的碰撞指针分配器，按需增长内存；偏移稳定，类型化视图在增长后重新创建。
- `detectCompute()`：探测 WebAssembly、SIMD 与共享内存（浏览器需要跨源隔离）。
- `WasmWorkerPool`：在共享内存上把同一模块的导出函数作为并行循环运行（fork–join）。函数签名为 `(begin, end, ...args)`，每个线程只写自己的索引范围；调用线程执行第一段并自旋等待（浏览器主线程不能阻塞）。Worker 由宿主通过 `WorkerSpawner` 创建（Node 适配示例见 `worker-pool.ts` 的注释与测试）。

验收（`tests/compute.test.ts`）：标量循环内核与内存增长、f64x2 SIMD 内核、特性检测、3 个 Worker 上的并行循环 50 轮结果与逐元素计算完全相同。
