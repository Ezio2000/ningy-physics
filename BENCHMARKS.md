# 性能基准

运行 `pnpm benchmark` 测量常用规模，`pnpm benchmark --full` 加入大规模场景。结果以毫秒记录，每个场景预热 12 次，采样 40 次，包含每次原始耗时。构建和场景创建耗时独立于计时区间。

2026-12-02，本机 Apple M4 Pro、24 GiB、macOS arm64、Node v25.3.0。单组件 ECS 查询遍历 100 万个实体时 P50 为 9.670 ms，P95 为 9.696 ms，P99 为 9.713 ms。[完整采样](benchmarks/ecs/baseline.json)
