# 刚体世界

`createWorld2D()` 使用 `[x,y]` 和弧度转角，`createWorld3D()` 使用 `[x,y,z]` 和 xyzw 单位四元数。长度、质量和时间单位是米、千克、秒。形状描述可以在多个刚体之间共享。box2D([hx,hy]) 与 box3D([hx,hy,hz]) 使用局部半边长，并由形状和质量计算默认惯量。当前每个刚体可以附带一个碰撞器，半空间只能附在静态物体上。动态圆盘默认惯量为 mR²/2，实心球为 2mR²/5；无形状刚体的默认惯量数值等于质量。二维 inertia 接受正标量，三维也可传入随体惯量 [xx, yy, zz, xy, xz, yz]。getAngularMomentum 返回世界坐标自旋角动量，applyAngularImpulse 和 applyTorque 分别施加角冲量及力矩。

| 操作                                                            | 语义                                                                         |
| --------------------------------------------------------------- | ---------------------------------------------------------------------------- |
| `createBody({type, shape, position, velocity, mass, collider})` | 返回世界专属句柄，type 可取 dynamic、kinematic、static                       |
| `getBody(id)`                                                   | 复制当前位姿、速度和角速度                                                   |
| `applyForce(id, force, offset?)`                                | 力作用于一个完整固定步，offset 为质心到作用点的世界坐标偏移                  |
| `applyImpulse(id, impulse, offset?)`                            | 立即改变动量及角动量                                                         |
| `step()` / `advance(seconds)`                                   | 前者推进一固定步，后者以累加器消化帧时间，返回步数、插值比例、丢弃的模拟秒数 |
| `raycast(origin, direction, maxDistance?, mask?)`               | 返回最近命中的刚体和距离，射线起点在形状内时距离为零                         |
| `getContacts()`                                                 | 返回特征 ID、两个世界见证点、法线、校正前后穿透、累计法向冲量与传感器状态    |
| `on(stage, callback)` / `defer(command)`                        | 注册固定步或子步两侧的扩展，结构修改排到下一步起点                           |
| `destroyBody(id)`                                               | 同步移除实体、刚体、碰撞器与接触缓存，释放后旧句柄失效                       |

`collider` 支持摩擦、恢复系数、层、掩码及传感器。材料摩擦取几何平均，恢复系数取两者最大值。两侧掩码均需接受对方的层。

`world.configure({gravity, timeStep, substeps, solver})` 在下一固定步采用新参数。`configureSystem("solver", patch)` 写入较高优先级的求解层。`configuration.resetWorld` 或 `resetSolver` 可恢复继承。世界的配置快照包含预设、世界和求解层。刚体运行时可调参数包含重力系数与线性、角阻尼。

阶段回调抛出异常时步进会传播异常，并将世界标记为故障态，防止从部分完成的步继续模拟。

## 距离关节、连续碰撞与策略

`createDistanceJoint({bodyA, bodyB, length, compliance, damping, breakForce})` 在质心之间创建约束。省略 length 会使用当前中心距。`configureJoint` 可原子更新参数，`jointForce` 读取上个子步反力大小。删除端点会一起回收关节。

`ccdMode: "sweep"` 启用线性连续碰撞。`maxToiEvents`、`toiEvents` 和 `ccdClampedTime` 分别对应求解预算、已处理事件和截断的运动时间。

`createWorld3D(options, {broadPhase, solveContacts})` 接受该世界专属的宽相与接触求解策略。默认组合是 SweepAndPrune 与 PGS。额外力可在 before-step 加入；在子步回调内加入的力作用于清除前剩余的积分次数。

具名阶段系统通过 `world.registerStage({ name, stage, before, after, step })` 接入。依赖图在推进前检查，跨越模拟屏障的反向依赖和循环都会报错。带内部状态的系统使用 addExtension 的 capture/restore 契约。

读取 world.events 会启用事件跟踪。每个子步检查碰撞、触发器、休眠与关节破断，每步结束批量分发。listen 订阅有事件的批次，drain 取出最近一个物理步的批次。事件中的代际身份能够区分同一索引上先后存在的刚体。startProfiling 接收由调用方提供的单调时钟，返回各阶段与整步的实测耗时。

configureBody 可修改质量、密度、局部质心和惯性张量。显式质量与密度只能选一个。重新定位质心会平移刚体的参考点并修正其线速度，同时保存碰撞几何在世界中的位置、原有点的速度和框架关节的世界锚点。距离关节继续连接两端质心。getMassDistribution 返回局部惯性与质心。省略质量并绑定材质时，密度修改会在下步积分前更新质量；显式设置质量或密度会接管质量，useMaterialDensity 可恢复材质驱动。

## 自定义形状与碰撞对

world.shapes.register(name, read, build) 返回类型化工厂。read 验证参数，build 生成碰撞代理使用的几何。同一资产可由多个刚体共享，存档包含编译后的几何、类型名和创建参数。CollisionDispatch.register 为一对类型注册带符号距离与可选的接触面生成函数。调用顺序与注册顺序一致，见证点使用世界坐标，法线从第一个形状指向第二个。离散检测和连续推进都使用这份距离。具名算法状态在恢复时重新绑定。

## 自定义约束

ConstraintRegistry.register 接收类型名、数据版本、参数解析函数和约束行编译器。每一行用世界轴的线性与角雅可比、稳定的 channel、误差、目标速度和单侧或双侧冲量界限描述。createConstraint 创建的约束与内置框架关节参加同一次速度迭代，可连接物理岛、热启动、查询反馈并按力或力矩破断。恢复时需提供同一类型和版本的规则。[齿条与小齿轮实例](../../examples/constraints/rack.mjs)

也可以先调用 `world.createBody({})`，再用 `world.createCollider(body, shape, options)` 装上碰撞体。每个刚体拥有一个碰撞组件，三维复合形状可容纳多个子形状。新形状的局部原点对齐装配前的质心，动态体按有效质量源和形状重新计算质心与惯量。用 `hasCollider` 检查，`destroyCollider` 拆除后保留刚体、关节、当前速度和惯量。诊断中的 `constraints` 为有效非传感器接触点数加关节数。
