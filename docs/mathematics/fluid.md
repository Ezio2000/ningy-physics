# 流体密度与动量

三维 poly6 核的支撑半径为 h。在支撑范围内 W(r) = 315(h² − r²)³/(64πh⁹)。密度求和计入自身质量，邻域通过空间哈希查找。SPH 采用正压状态方程、spiky 压力梯度和黏性拉普拉斯算子。每对粒子只计算一次力，并向两端施加等量反向的力。[Müller 等人的 SPH 论文](https://matthias-research.github.io/pages/publications/sca03.pdf)

PBF 对 ρ/ρ₀ − 1 的压缩部分进行 Jacobi 投影。每轮按当前位置重建邻居，使用 poly6 的解析梯度、质量加权的雅可比和每子步累计乘子。位移修正同时更新速度。可调参数含静止密度、核半径、迭代数、柔度和松弛因子。[Macklin 与 Müller 的 PBF 论文](https://mmacklin.com/pbf_sig_preprint.pdf)

`Fluid3D` 附着到一个粒子组，该组的全部粒子参与密度计算。游离表面的负压截为零。SPH 使用显式力积分，步长需与刚度和核半径匹配。
