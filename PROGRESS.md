# 开发状态

首个可运行里程碑贯通了自研数学、ECS、配置、碰撞、动力学、求解器与多物理耦合。当前刚体形状为二维圆、三维球与静态半空间，粒子、软体及流体内核为三维。

| 路线阶段            | 已有可运行实现                                                                                    | 后续验收项                                         |
| ------------------- | ------------------------------------------------------------------------------------------------- | -------------------------------------------------- |
| 0 工程              | pnpm 工作区、严格 TS、ESM 声明、Vitest、ESLint、Prettier、Changesets、CI 工作流、离线打包验收     | 远程 CI 与正式发布                                 |
| 1 基础设施          | 代际身份、稀疏索引、ECS 组合查询与延迟命令、对齐内存、SoA、向量与四元数、几何距离、配置事务与继承 | Archetype、调度依赖图、矩阵谱分解与通用凸几何      |
| 2–5 刚体世界        | 两维独立积分；静态、运动学与动态刚体；扫掠宽相、层过滤、射线、摩擦、恢复、热启动、固定步长及子步  | 一般三维惯性张量、盒和凸体、多点流形、物理岛与休眠 |
| 6 连续碰撞与关节    | 圆球线性 TOI、事件上限诊断、距离关节、柔度、轴向阻尼及破断力                                      | 凸体形状投射、角扫掠、转动关节与马达               |
| 7 诊断与工具        | 接触数、动量、能量、穿透、关节误差、耗时分位数；双世界实时调参、JSON 导入导出                     | 分阶段内存与 GC 分析                               |
| 8 物理应用          | 待开发                                                                                            | 角色、车辆、关节链动力学                           |
| 9–10 可变形体与流体 | 三维粒子、寿命、空间哈希、XPBD 绳布、SPH、PBF、刚体与粒子双向冲量、流体与软体顶点接触             | 体积软体、FEM、自碰撞、连续布面边界与涡量模型      |
| 11 状态             | 配置快照与恢复、同一运行时跨帧分组确定性测试                                                      | 完整物理世界序列化、Replay、Rollback               |
| 12 后端与性能       | 单线程 JavaScript、连续缓冲复用、已测量的字段访问布局优化                                         | Worker、WASM、SIMD 与并行调度                      |
| 13 交付             | Node、真实 Chromium、16 个包离线安装、微信和抖音单文件入口及宿主模拟                              | 两个小游戏平台真机、发行许可与 npm 发布            |

## 验收入口

`pnpm check` 构建并检查引擎、测试与实验室。`pnpm test:pack` 将压缩包离线安装到工作区外并检查声明。`pnpm test:browser` 加载原生浏览器 ESM。`pnpm test:lab` 检查调参交互及手机宽度。`pnpm test:minigames` 为每个构建产物执行 121 个模拟宿主帧。

数值验收包含不同频率下的自由落体、质量不等的弹性与非弹性碰撞、四层堆叠、球体静止后的 2000 步、高速对撞、柔性关节静态伸长量、流体解析密度、压力与黏性动量守恒，以及跨域冲量交换。

下一阶段优先补齐盒体质量属性、非径向接触雅可比和多点流形，用旋转盒体堆叠贯通验收，再加入物理岛与休眠。

## 本地提交

| Hash    | 提交信息                                                                          |
| ------- | --------------------------------------------------------------------------------- |
| 02ec124 | build(workspace): bootstrap strict ESM packages and quality checks                |
| bd85463 | feat(foundation): add dense storage, ECS queries and geometry primitives          |
| 7431217 | feat(config): implement inherited parameter schemas and atomic updates            |
| d202799 | feat(dynamics): integrate planar and spatial rigid bodies in dense columns        |
| 73a8eaf | feat(collision): detect filtered round contacts and cast rays in both dimensions  |
| bd45ace | feat(solver): resolve persistent contacts with friction and warm starting         |
| e777d4b | feat(world): expose configurable fixed-step 2D and 3D simulations                 |
| b8029f9 | feat(ccd): resolve swept round shapes at their first time of impact               |
| e7095c0 | feat(constraints): add compliant breakable distance joints to both worlds         |
| c8081f4 | feat(softbody): simulate particle systems and compliant rope and cloth meshes     |
| 0556ee2 | feat(fluid): implement mass-conserving SPH forces and density projection          |
| 1cd3518 | feat(coupling): exchange contact impulses between rigid and particle domains      |
| c4ed496 | perf(memory): stabilize column property layouts for numerical kernels             |
| 23dd041 | feat(diagnostics): measure energy, momentum, penetration and timing distributions |
| 976b4b9 | feat(lab): compare live world configurations and solver metrics in the browser    |
| 5ef4074 | feat(world): accept independent broad-phase and contact solver strategies         |
| 4bae022 | build(platform): bundle and exercise WeChat and Douyin game entry points          |
| 88f0819 | fix(config): preserve overrides when snapshots contain invalid records            |
| db5a376 | fix(particles): avoid duplicate neighbors beyond exact integer cell range         |
| f178a05 | build(packages): verify entry points, dependency boundaries and release archives  |
