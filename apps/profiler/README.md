# 计算性能分析

运行 `pnpm profiler` 比较同一三维数据集的 JavaScript、WASM、SIMD 与真实浏览器 Worker。每种模式重新创建相同数据，并逐坐标与 JavaScript 参考结果比较。JSON 导出包含原始采样、浏览器版本、线程数、批量大小和分块统计。浏览器 Worker 测试需要本地服务返回跨源隔离响应头，Vite 开发与预览配置均已设置。
