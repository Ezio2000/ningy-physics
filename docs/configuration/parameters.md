## 更新边界与碰撞配置

世界的 configuration.resolve() 返回请求值，configuration.current() 返回生效值。调参事务按最严格的更新策略统一提交。更换宽相、单元大小及 GJK/EPA 容差在下一安全步边界重建相应资源。world.configureSystem("collision", patch) 覆盖碰撞系统层。world.broadPhaseDescription 给出实际采用的策略和参数。正静止偏移建立间隙，负偏移允许几何相交。减少流形点数时单点支撑取接触斑质心。

configuration.snapshot() 用于手动导入导出。物理世界存档还记录待生效事务和当前执行配置。configuration.savePreset(name) 保存当前有效组合，可按名称组合预设或实时切换。

## 接触材质

`world.createMaterial(settings)` 创建共享材质。`collider.materialOverride` 只覆盖指定字段，同一材质上的其他字段继续继承。密度决定创建时的质量，显式质量优先。二维图形按面积，三维实体按体积，三角形壳按面积计算。

静摩擦与动摩擦分别限制起滑和滑动冲量。局部三轴系数生成切平面摩擦椭圆。滚动与自旋阻力按法向载荷和特征半径限制角冲量。局部表面速度可创建传送带，刚度的倒数与接触柔度相加。默认摩擦取几何平均，恢复系数取最大值。自定义混合器、实体对过滤、子形状过滤与接触修改器均可传入 WorldAlgorithms。

## 数值存储与重启

World 的 memory 配置控制实体、刚体、碰撞代理、接触和约束的初始容量、扩容倍率、行数粒度及刚体模拟数值缓冲总预算。`storagePrecision` 选择 float64、mixed 或 float32。混合模式保留双精度位置、旋转和惯性，速度与力写入单精度列。JS、WASM、SIMD 及 Worker 共用这些输入输出列。碰撞流形和求解冲量在三个模式中均按双精度计算。

调用 world.configure({ memory: ... }) 登记待重启设置。world.restart() 创建时间、刚体、关节和接触状态相同的新世界，其布局使用待重启值。手柄在新世界用索引和代数重新取得。粒子组构造函数的第二个参数独立选择精度、容量及预算。

## 刚体分组与运动限制

createBodyGroup 创建具名组，刚体定义的 group 选择所属组。configureBodyGroup 会更新继承该值的现有刚体，configureBody 设置对象覆盖，resetBodyParameters 清除覆盖。逐轴线性及角锁使用 AxisLock 的 X、Y、Z 位；速度上限、休眠阈值与延迟、接触和关节速度行的迭代预算均可按组或对象设置。锁定轴在有效质量计算中提供约束反力。尺度和速度属于世界坐标。

## 世界时钟与执行策略

构造时可用 frequency 指定每秒物理步数。manual 模式只接受显式 step；realtime 模式由 advance 累积时间。物理状态采用 SI 单位，world.units 根据 lengthScale、massScale、timeUnitScale 换算宿主数值，advanceHostTime 直接接受宿主时间。worldBounds 约束质心范围，report 可读取出界实体与进出事件，clamp 会将动态质心限制在边界并去除朝外的速度。ordered 模式按实体对的稳定顺序将接触交给求解器。

可在 compute 作用域选择自动、标量或必需 SIMD、线程数、批大小、并行阈值及岛或着色调度。createWorkerPool 创建的池跟随该世界的设置。BackendRegistry 可注册独立命名并版本化的位置内核；可变算法状态随世界或粒子存档恢复。

休眠可按整岛或按刚体判断。sleepEnergyThreshold 对平动和转动动能之和设限，wakeImpulseThreshold 过滤轻微外部线冲量，wakePropagationMode 决定显式唤醒的范围。satTolerance 用米控制旋转盒的近接触距离，degenerateGeometryTolerance 控制 SAT 忽略近共线叉积轴的阈值。关节与伺服可用 frequency 和 dampingRatio 指定质量归一化弹性。

刚体组也可声明 mass 或 density，以及局部质心与惯性。质量和密度控制同一属性，显式指定其中一个即可。单体覆盖优先于组值，清除后重新继承；切换分组会保存几何位置。批量更新先检查全部成员，有成员无法按密度计算质量时，整组维持原设置。

质量参数目录按维度给出质量、密度、质心和惯量。二维密度单位为 kg/m²，三维为 kg/m³。线性与角向关节驱动分别公开位移、速度、最大力或力矩、刚度与阻尼。调参实验室的刚体和组质量页面可切换质量源、修改质心并恢复继承。

`world.configureIsland(anchor, { sleepDelay: 0.2, wakeImpulseThreshold: 0.1 })` 为动态锚点所在的整个物理岛设置休眠和唤醒规则。拆岛后覆盖随锚点移动。合岛时同一字段按锚点索引从小到大优先，其他字段独立继承。可以用 `getIslandParameters(body)` 查看有效规则，用 `resetIslandParameters(anchor, ...fields)` 取消覆盖。存档保留锚点，删除物体会清除其覆盖。

粒子组的 `lifetime` 为后续创建的粒子指定寿命，单位为秒。默认值 `"unlimited"` 会持续模拟直至主动删除。单个粒子和发射器可覆盖组值。

三维绳和布的 configuration 可在运行时修改 stretchCompliance、shearCompliance、bendingCompliance 和 iterations。剪切设为 `"stretch"` 时跟随拉伸柔度，弯曲设为 `"disabled"` 时停用。在下一个子步启用绳弯曲时，将按现存连续两段绳的参考形状重建跨段约束，断开的段之间不会重连。

数值 Schema 同时公开合法上下限、recommendedRange、displayRange 和 step。合法范围用于校验，推荐范围是以 SI 单位、米级场景为参照的调参起点，显示范围与步长供编辑器使用。求解器速度迭代的合法范围为 1–256，推荐 4–20，实验室滑块显示 1–48，数字输入可以直接设为 128。模块可用 withNumericGuides 指定自己的区间。未指定时以参数默认值的半倍至两倍作为起点，并收敛到合法上下限。
