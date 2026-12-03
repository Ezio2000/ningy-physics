# 配置层级与事务

通过 `Configuration.child` 逐层构建 engine、preset、world、system、group、object。参数定义可以限制可写层级。每次修改先验证整个补丁，成功后一次替换该层的覆盖值。清除覆盖会重新继承父层的值。`resolve()` 返回不可变的有效参数，连续读取复用同一个对象。

`snapshot()` 保存当前层的局部覆盖和格式版本。用 JSON 导入、恢复时，所有参数重新经过同一个 Schema。预设按输入顺序合并。参数观察器在本层提交后收到通知。
