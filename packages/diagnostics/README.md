# @ningy/physics-diagnostics

On-demand kinetic energy, momentum and constraint error metrics plus bounded timing samples.

visitDebugGeometry 按需输出世界坐标线段，包括形状、包围盒、BVH、接触点和法线、冲量、关节框架、质心、外力、速度和物理岛。WorldProfiler 在调用者选定的采样频率下记录阶段耗时分位数、动量及能量变化。缓冲区统计按刚体、碰撞代理、接触、距离约束和关节雅可比列出使用字节、预留字节以及分配次数。
