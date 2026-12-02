# @ningy/physics-core

引擎最底层的无依赖基础设施：

- 代际句柄：`Handle<Kind>`、`HandleTable`（见 ADR-0001）。
- 容器：`SparseSet`、`DenseArray`、`RingBuffer`、`BinaryHeap`、`PriorityQueue`。
- 位集合：`BitSet` 与 32 位掩码工具。
- 哈希：MurmurHash3 混合、FNV-1a、无序整数对键。
- 确定性随机数：`SeededRandom`（xoshiro128\*\*，状态可保存与恢复）。
- 契约：`assert`、`ContractError`、`ValidationError`。
