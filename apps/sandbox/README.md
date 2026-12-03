# 无界面模拟沙盒

用 JSON 定义场景和按物理步触发的输入。运行 `pnpm sandbox apps/sandbox/scene.json --steps 120 --every 30`，每行输出一次状态、能量、残差和确定性哈希。输入路径 `-` 读取标准输入。

`--save /tmp/ningy-scene.json` 写入世界、对象名称和输入序列。`pnpm sandbox --resume /tmp/ningy-scene.json --steps 60` 在原来的物理步继续执行。动作 tick 从 0 开始，impulse、force、velocity 和 position 使用场景维度的向量。configure 使用世界配置的同一种对象。
