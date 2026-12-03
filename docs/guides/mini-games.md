# 微信与抖音小游戏

运行 `pnpm build:minigames`，将 `examples/wechat/dist` 或 `examples/douyin/dist` 导入对应开发者工具。两个单文件入口分别使用 wx 和 tt 的画布，宿主动画时钟驱动 120 Hz 的平面刚体世界。示例工程未绑定账号。[微信小游戏示例](https://github.com/wechat-miniprogram/minigame-demo) · [抖音小游戏开发指南](https://developer.open-douyin.com/docs/resource/zh-CN/mini-game/develop/guide/dev-guide/bytedance-mini-game)

`pnpm build:minigames --acceptance` 生成 `artifacts/mini-games/wechat` 和 `artifacts/mini-games/douyin`。这两个项目先运行二维轴向碰撞、单刚体连续碰撞与持久传感器对、三维旋转刚体、二维液体与弹性网、关节树接触和运动液壁六个场景，每个场景从中点存档恢复。成功时控制台打印 `NINGY_ACCEPTANCE`、连续及恢复后的哈希和观测量，再显示落球。可在设备控制台直接读取结果。

| 验收环境                                               | 做了什么                                                                         | 实际结果                                                                                                                                                                      |
| ------------------------------------------------------ | -------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Node VM 的 wx 和 tt 模拟宿主                           | 禁用 WASM、共享内存及 ES2019 之后新增的三个标准 API。各执行普通版和验收版 121 帧 | 落点符合预期。六个数值场景的哈希和观测量与 Node 基准完全相同。                                                                                                                |
| QuickJS 2020-03-16 与 2021-03-27                       | 同一份 wx、tt 产物在独立 JavaScript 引擎中执行，各运行普通版和验收版的 121 帧    | 六个场景均逐位重放。两版单刚体连续碰撞均精确交换速度，并保留五对传感器。                                                                                                      |
| 微信小游戏开发者助手 0.1.53 的本地预览器，Chromium 158 | 加载真实项目和预览器提供的 wx API，读取控制台及画布像素                          | 六个场景全部逐位重放，跨引擎最大分量差为 3.33×10⁻¹⁶。390×844 画布中，球顶从第 514 行落到第 679 行，预期为 678.465。                                                           |
| 抖音开发者工具 4.5.7 的本地编译器 2.17.7               | 分别将普通版与验收版编译为 ide-simulator 产物                                    | 两次编译均成功。模拟宿主实际加载编译器输出的 game.js，完成画布动画、六个数值场景及状态恢复。官方 IDE 接受连接后，打开项目时返回“抖音开发者工具未登录，请先登录后再打开项目”。 |

`pnpm test:minigames` 重建并回归两个模拟宿主。设置 `NINGY_QUICKJS` 为本地 qjs 可执行文件还会在该引擎加载同一份产物。运行库按 ES2019 标准 API 进行类型检查，小游戏构建会将语法转为 ES2019。在微信开发者助手中用 `minigame-helper preview start --workspace <微信验收项目绝对路径>` 启动本地预览，将命令返回的地址传给 `pnpm test:wechat-preview --url <地址>`。检查会比较六个场景的结果和实际画布像素。[开发者助手说明](https://marketplace.visualstudio.com/items?itemName=WeixinMiniGame.weixin-minigame-helper)

`pnpm test:douyin-compiler` 调用 macOS 抖音开发者工具自带的小游戏编译器。若安装在其他位置，可用 `DOUYIN_GAME_COMPILER` 指定 rspuck 的可执行文件。登录开发者工具后可导入抖音验收项目。两平台手机端的实际结果仍待有权限的测试项目与设备接入。[抖音工具下载](https://developer.open-douyin.com/docs/resource/zh-CN/mini-game/develop/dev-tools/developer-instrument-update-and-download) · [真机调试](https://developer.open-douyin.com/docs/resource/zh-CN/mini-game/develop/dev-tools/game-debug/real-machine-adjust)

Android API 36 的只读虚拟设备还运行了 Chrome 133 和 Chromium 159。两者均实际执行同一组场景，逐位重放成功。可连接有 USB 调试权限的 Android 测试设备，通过 `NINGY_ANDROID_SERIAL` 指定序列号，`NINGY_ANDROID_BROWSERS` 指定逗号分隔的浏览器包名，然后运行 `pnpm test:runtimes`。本机虚拟设备没有安装微信和抖音客户端。[跨运行时数据](../../tests/fixtures/runtime-baseline.json)

在手机端运行验收工程后，保存控制台含 `NINGY_ACCEPTANCE` 的完整一行。命令 `pnpm test:device-receipt <日志文件> --host 微信安卓真机` 会检查场景是否齐全、观测量是否合法、同一宿主恢复是否逐位一致，并计算与 Node 基准的最大绝对误差。可用 `-` 从标准输入读取。
