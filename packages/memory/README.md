# @ningy/physics-memory

引擎自有数据缓冲区的布局与分配设施：

- `SoaSchema` / `SoaBuffer`：一个记录类型的全部列位于同一个 `ArrayBuffer`，每列按 64 字节对齐；向量字段在列内按行连续存放。
- `SoaStore`：稠密 SoA 表，交换删除，适合按列批量扫描。
- `BlockAllocator`：索引稳定的定长记录，适合树节点等链式结构。
- `LinearAllocator` / `ArenaAllocator`：每步临时数据的线性与分块分配，支持标记与回退。
- `ObjectPool`：热路径对象复用。
- `MemoryStatistics`：由调用方显式持有的字节统计。

增长会替换列视图，调用方在结构变更后重新读取 `columns`。
