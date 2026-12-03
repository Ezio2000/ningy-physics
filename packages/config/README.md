# @ningy/physics-config

通用的类型化参数配置设施。各物理包定义并注册自己的参数 Schema，本包不包含任何物理参数。

- 参数类型：`boolean`、`integer`、`float`、`enumeration`、`vector`、`range`、`bitmask`、`curve`。每个参数声明默认值、合法范围、推荐范围、显示范围、步长、单位、说明、可覆盖层级与更新策略。
- `defineSchema`：模块的参数组，可声明跨参数不变量。
- `ConfigurationStore`：`默认值 → 预设 → 世界 → 系统 → 分组 → 对象` 分层解析；事务原子提交，失败整体回滚；提交后版本号递增并通知观察者。
- `PresetRegistry`：可继承、可组合的预设。
- `ChangeTracker`：在模拟边界取出累计变更（Dirty Flag）。
- `snapshot()` / `restore()`：配置快照与不可信 JSON 文档的校验导入。

详见 [docs/configuration](../../docs/configuration/README.md)。
