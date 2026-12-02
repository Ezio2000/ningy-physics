# 小游戏接入

运行 `pnpm build:minigames` 生成两个独立项目，可将 `examples/wechat/dist` 或 `examples/douyin/dist` 导入相应平台开发者工具。入口包已构建为单个脚本，启动时取得屏幕画布，用平台动画时钟驱动固定步长世界。示例工程没有绑定开发者账号。

`pnpm test:minigames` 分别加载生成的两个入口，提供各自宿主的画布与帧回调，执行 121 帧并检查最终落点。该项检验在 Node VM 中执行。开发者工具及真机验收列入发布阶段。[微信官方小游戏示例](https://github.com/wechat-miniprogram/minigame-demo) · [抖音小游戏开发指南](https://developer.open-douyin.com/docs/resource/zh-CN/mini-game/develop/guide/dev-guide/bytedance-mini-game)
