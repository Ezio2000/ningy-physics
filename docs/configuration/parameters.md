## 更新边界与碰撞配置

世界的 configuration.resolve() 返回请求值，configuration.current() 返回生效值。调参事务按最严格的更新策略统一提交。更换宽相、单元大小及 GJK/EPA 容差在下一安全步边界重建相应资源。world.configureSystem("collision", patch) 覆盖碰撞系统层。world.broadPhaseDescription 给出实际采用的策略和参数。正静止偏移建立间隙，负偏移允许几何相交。减少流形点数时单点支撑取接触斑质心。

configuration.snapshot() 用于手动导入导出。物理世界存档还记录待生效事务和当前执行配置。configuration.savePreset(name) 保存当前有效组合，可按名称组合预设或实时切换。
