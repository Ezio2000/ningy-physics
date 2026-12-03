# @ningy/physics-ecs

独立于物理领域的实体组件系统。

- 实体：代际句柄（`Entity`），删除后句柄立即失效。
- 组件令牌：`defineSoaComponent`（类型化 SoA 列）、`defineObjectComponent`（任意值）、`defineTag`（标记）。令牌是存储工厂，同一令牌可用于多个世界；`registerStorage` 可接入领域自有存储（如刚体 SoA）。
- 查询：`all` / `any` / `none` / `changed` 过滤；结果缓存，按所涉存储的版本号失效。
- 变更追踪：每行记录变更 tick；调度器为每次系统执行分配新 tick。
- 系统：按 `after` / `before` 名称约束拓扑排序（同等条件下保持注册顺序），`SystemGroup` 组合多个系统。
- 命令缓冲：延迟结构变更，调度器在每个系统之后刷新。
- 资源与事件：类型化令牌访问的世界级单例与事件队列。

迭代期间不得直接执行结构变更，应通过 `world.commands` 记录。
