# 开发状态

首个可运行里程碑贯通了自研数学、ECS、配置、碰撞、动力学、求解器与多物理耦合。刚体已支持圆、球、旋转盒、静态半空间、胶囊、柱、锥、凸多边形、凸多面体及三角形，粒子、软体及流体内核为三维。

| 路线阶段            | 已有可运行实现                                                                                           | 后续验收项                              |
| ------------------- | -------------------------------------------------------------------------------------------------------- | --------------------------------------- |
| 0 工程              | pnpm 工作区、严格 TS、ESM 声明、Vitest、ESLint、Prettier、Changesets、CI 工作流、离线打包验收            | 远程 CI 与正式发布                      |
| 1 基础设施          | 代际句柄、对齐内存与三种布局、数值线性代数、凸包与几何分解、ECS 查询和调度、分层配置事务                 | 新增配置和扩展随对应领域验收            |
| 2–5 刚体世界        | 平面转角与空间惯性张量、五种积分策略、多种外力场、一般凸体与网格、六种宽相、PGS/Jacobi/TGS、休眠岛与事件 | 自定义形状与约束扩展验收                |
| 6 连续碰撞与关节    | 预测接触、平移与角扫掠、圆球解析 TOI、网格子形状、受限 D6、齿轮与滑轮、马达与破断                        | 自定义约束注册                          |
| 7 诊断与工具        | 四个可运行工具、实际阶段耗时、十类调试几何、配置对照、缓冲区和 Node GC 采样                              | 纳入最终跨平台验收                      |
| 8 物理应用          | 多刚体关节链、末端逆运动学、浮动人形树、两种角色与车轮、车辆动力学                                       | 更复杂地形及跨平台场景                  |
| 9–10 可变形体与流体 | 三维粒子与发射器、绳布与三角面、自碰撞、四面体 FEM/XPBD、塑性与断裂、SPH/PBF、表面张力与涡量、双向浮力   | 大场景性能与精度对照                    |
| 11 状态             | 刚体与可变形体存档、配置恢复、差分、回滚和逐位重放                                                       | 跨运行时与并行后端的确定性边界          |
| 12 后端与性能       | JavaScript、WASM、SIMD、真实 Worker、共享内存、物理岛及图着色求解                                        | 更多计算内核的吞吐与精度对照            |
| 13 交付             | Node、真实 Chromium、离线安装、微信和抖音单文件入口及宿主模拟                                            | 两个小游戏平台真机、发行许可与 npm 发布 |

## 验收入口

`pnpm check` 构建并检查引擎、测试与实验室。`pnpm test:pack` 将压缩包离线安装到工作区外并检查声明。`pnpm test:browser` 加载原生浏览器 ESM。`pnpm test:lab` 检查调参交互及手机宽度。`pnpm test:minigames` 为每个构建产物执行 121 个模拟宿主帧。

数值验收包含不同频率下的自由落体、质量不等的弹性与非弹性碰撞、四层堆叠、球体静止后的 2000 步、高速对撞、柔性关节静态伸长量、流体解析密度、压力与黏性动量守恒，以及跨域冲量交换。

旋转盒体已贯通质量属性、非径向接触雅可比、特征匹配、射线、连续碰撞及粒子耦合。五层堆叠在 120 Hz、两子步下运行 1200 步，两维分别保持 10 和 20 个有效接触点。块求解可在一次迭代中恢复平面撞击的解析速度。物理岛按接触和关节连接，休眠与唤醒已通过支撑移除、运动学碰撞和柔性关节平衡测试。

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

## 原始 41 项验收索引

原始开发指令第 1–41 项是总验收范围。下表记录实现边界与检验方法，后续提交随实现更新。工程规范在每次功能迭代复查。

| 项  | 范围           | 当前证据与后续验收                                                                                                                                                                                                                                                                                                           |
| --- | -------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | 项目定义       | 公共入口已运行两种维度刚体及三维多物理场景；各子领域仍需达到下列功能范围                                                                                                                                                                                                                                                     |
| 2   | 技术栈与平台   | 工作区、ESM、TS 引用、零外部运行依赖已有包测试；小游戏真机与并行后端待验                                                                                                                                                                                                                                                     |
| 3   | 编程范式       | World、ECS、数值列、过程式求解与泛型配置已有调用者；随每个新计算后端复核所有权                                                                                                                                                                                                                                               |
| 4   | 设计原则与扩展 | 宽相、接触求解、粒子阶段可扩展；形状分派、积分器、材质、约束、场和后端尚需独立注册与替换测试                                                                                                                                                                                                                                 |
| 5   | 模式           | 门面、组合、句柄、策略、共享形状、命令与配置已使用；复合形状、阶段图、状态快照等随对应功能验收                                                                                                                                                                                                                               |
| 6   | 仓库结构       | 引擎有 21 个包及 Parameter Lab、Profiler；playground、sandbox 与示例工具需有可运行入口                                                                                                                                                                                                                                       |
| 7   | 包契约         | 已有包检查直接依赖、导出、类型声明和离线安装；验收到 21 个具备实质功能的指定包                                                                                                                                                                                                                                               |
| 8   | Core           | 句柄与槽回收快照、稀疏集、密集数组、自由表、环形队列、堆、稳定优先队列、位集、掩码、随机数、增量哈希和生命周期均有独立单测                                                                                                                                                                                                   |
| 9   | Memory         | 线性与块分配、嵌套 scratch、缓冲池、对象池、chunk、对齐的混合精度 SoA/AoS/AoSoA、预算、扩容和统计均有独立单测                                                                                                                                                                                                                |
| 10  | Math           | 向量、矩阵、四元数、张量谱分解、线性方程、刚性变换、插值和有界求根已测；Euler、半隐式 Euler、两种 Verlet 和 RK4 已通过解析解对照                                                                                                                                                                                             |
| 11  | Geometry       | 圆球、盒、半空间、胶囊、柱、锥、三角形、平面与空间凸包、局部支撑、距离、裁剪、区域见证点及平面凹多边形分解已测；已实现网格 BVH、地形网格遍历、复合体局部层级及闭合凹体的平面分割与体积守恒验收；网格、地形、复合体和子形状过滤已接入世界、CCD、粒子、角色及存档                                                              |
| 12  | ECS            | 实体、组合查询、稀疏存储和延迟结构修改已测；命名 Schema、Tag/共享/缓冲组件、chunk/archetype、缓存查询、变更追踪、系统图、资源与 ECS 世界快照均有独立测试                                                                                                                                                                     |
| 13  | 动态配置       | 层级、补丁、事务、快照、部分预设和实验室已测；逐个领域接入明确定义的参数，补齐类型、作用域、更新策略、预设、版本与工具页                                                                                                                                                                                                     |
| 14  | Collision      | 树、BVH、哈希、网格与静动态分区已测。SAT、GJK/EPA、MPR、凸形与旋转 CCD、表面中相、子形状过滤、点/射线/形状/批量查询与持久多点流形已接入。待补推测式 CCD、接触修改与完整材质配置。 材质共享、局部覆盖、静动摩擦、方向性、滚动、自旋、柔度、传送带和接触修改已贯通。 已验收预测接触、按刚体选择的扫掠球与旋转重入。            |
| 15  | Dynamics       | 平面与空间质量积分、完整惯性张量、回转效应及角动量已测。五种平移积分器已贯通世界、CCD 与存档，支持注册力场及积分器、点重力、方向/径向/涡旋、风阻、浮力和径向冲量。待补对象锁轴、速度限制与成组参数管理。 已验证参数组、按轴锁定、速度上限、局部休眠与求解迭代预算。 运行时质量、密度、质心、六分量惯性及材质驱动质量已验证。 |
| 16  | Constraints    | 共享关节句柄，二维/三维锚点雅可比、限位、马达、伺服、弹簧、反馈、力/力矩破断已测。固定、铰链、滑轨、球窝、圆柱、万向、锥摆、平面、齿轮、滑轮、绳和 D6 已接入。                                                                                                                                                               |
| 17  | Solver         | 顺序冲量/PGS、互补块求解、Jacobi、TGS、PBD 与 XPBD 已测。热启动、动量/位置分开校正、Baumgarte、冲击传播、摩擦模型、软接触、收敛统计及图着色均有实际入口。                                                                                                                                                                    |
| 18  | World          | 两维世界、时钟、子步与阶段钩子已测；物理岛、睡眠唤醒已测；补可注册阶段调度、结构同步与事件队列 具名阶段依赖图、同步与异步共用管线、接触和触发器事件、休眠与关节破断分发已经验证。                                                                                                                                            |
| 19  | Particles      | 三维粒子、寿命、邻域、积分和耦合已测；可恢复的固定速率发射器、组级双向接触与约束组合已测                                                                                                                                                                                                                                     |
| 20  | Softbody       | 绳布、体积四面体、共旋 FEM、PBD/XPBD、弹簧与形状匹配已测。塑性基底、断裂后表面、非邻接自碰撞、三角面双向接触及存档已验收。任意三角布面、二面角弯曲、剪切柔度、面压力与撕裂已验证。表面与 SPH/PBF 粒子组连接、偏心刚体附件、顶点到期清理及完整存档续算均已测。                                                                |
| 21  | Fluid          | SPH、PBF、三种归一化核、压力、黏性、表面张力、涡量约束、运动边界密度修正及对称邻域上限已测。排水体积浮力、流体与刚体或连续软体表面的双向作用及存档重放已验收。                                                                                                                                                               |
| 22  | Articulation   | 独立包已实现空间代数、浮动基座、单轴与球关节、Featherstone ABA、递归逆动力学、正逆运动学、末端冲量与人形树；解析双摆及带外力的分支树已测                                                                                                                                                                                     |
| 23  | Character      | 独立包已验证运动学与动力学胶囊、滑墙、贴地、斜坡、台阶、移动平台、起跳、推物、穿透恢复与存档重放                                                                                                                                                                                                                             |
| 24  | Vehicle        | 独立车辆包已接入两种轮接触、悬架与防倾、轮胎摩擦椭圆、阿克曼转向、引擎、变速箱、差速器、制动及牵引控制；静载、转弯、制停、活动平台反冲与存档测试已通过                                                                                                                                                                       |
| 25  | Serialization  | 刚体世界、算法缓存与配置已通过二进制/JSON 恢复、差分、迁移、状态哈希、输入重放和回滚验收；具名粒子、发射器、PBF、绳布拓扑和组间边界也已通过逐位恢复测试                                                                                                                                                                      |
| 26  | Diagnostics    | 已验证十类平台无关调试几何、阶段耗时和分位数、解算残差、能量与两种动量漂移、数值缓冲使用量与分配次数。Node 基准另采集 V8 堆和实际 GC 暂停。                                                                                                                                                                                  |
| 27  | Compute        | 独立计算包的 JS、WASM、WASM SIMD 已在真实刚体和粒子入口对照；作业图、真实 Node Worker、SharedArrayBuffer、原子窃取、物理岛及着色距离求解均已验证；Chromium 三条 Worker 对照的最大坐标误差为零                                                                                                                                |
| 28  | Physics 入口   | 已有刚体、配置、诊断和可变形体子路径；全部模块完成后验收公共工厂、查询与扩展导出                                                                                                                                                                                                                                             |
| 29  | 依赖图         | 当前 21 包静态导入与项目引用匹配；新增包逐个检查方向、干净安装与平台边界                                                                                                                                                                                                                                                     |
| 30  | 维度边界       | 刚体平面转角与空间四元数分开；新增形状、约束和求解策略需分别进行维度适用性测试                                                                                                                                                                                                                                               |
| 31  | 代码规范       | strict 及指定约束、Lint、格式检查已接入；新增公共契约同步检查声明、命名与注释                                                                                                                                                                                                                                                |
| 32  | 契约与退化     | 参数、过期句柄和部分退化情形已测；各新几何与数值算法需补奇异、退化、精度及失败原子性检查                                                                                                                                                                                                                                     |
| 33  | 性能架构       | 已验证刚体与粒子的 Float32、Float64 与混合列、真实字节、按块扩容、世界级数值预算、重启切换及存档。大坐标精度与速度见三种实测基准。                                                                                                                                                                                           |
| 34  | 测试体系       | 已有单元、数值、集成、随机与确定性覆盖；新领域需补参考解、压力、长时稳定性及真实平台验收                                                                                                                                                                                                                                     |
| 35  | 性能基准       | 已有 45 场景原始采样；补各策略吞吐、收敛、漂移、分配及 GC 的场景，分设备记录                                                                                                                                                                                                                                                 |
| 36  | Git 与版本     | 本地原子提交与 Changesets 已用；正式版本、外部推送与发布遵守原指令的授权边界                                                                                                                                                                                                                                                 |
| 37  | 工具链         | 统一命令、CI/benchmark/release 工作流已建立；最终检出需跑全套命令与独立包验证                                                                                                                                                                                                                                                |
| 38  | 文档           | 已有架构、数学、配置、算法、API 和指南；随实现维护 ADR、原始基准、例程与状态                                                                                                                                                                                                                                                 |
| 39  | 路线           | Phase 0–13 仍是完整范围；逐项按实际实现及验收推进                                                                                                                                                                                                                                                                            |
| 40  | 自主流程       | 每批检查代码、运行测试及必要的基准，审查后更新文档并本地提交                                                                                                                                                                                                                                                                 |
| 41  | 执行结果       | 首版可构建、安装、运行；总目标保持进行中，最终以全部功能和平台验收为准                                                                                                                                                                                                                                                       |
