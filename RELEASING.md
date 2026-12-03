# 发布流程

发布会把包推送到 npm 注册表，属于需要明确授权的操作（AGENTS.md：远程推送与 npm 发布需要授权）。以下步骤中，标注"需要授权"的步骤只在维护者明确同意后执行。

## 发布前决定

- **许可**：当前为 `UNLICENSED`（LICENSE：保留所有权利），`publishConfig.access` 为 `restricted`。公开发布前需要维护者选择许可并同步修改 LICENSE、各包 `license` 与 `publishConfig`。
- **注册表与作用域**：`@ningy` 作用域需要在目标注册表上存在并有发布权限。
- **平台验证**：Firefox 与 WebKitGTK 已通过（见 README 的平台表）；微信 / 抖音小游戏需要用 `pnpm minigame:build` 生成的项目在开发者工具与真机上确认显示 PASS，Safari 本身未直接验证。浏览器用 `pnpm test:browser -- --command "<浏览器命令> {url}"` 运行与 Node 的逐位对照；页面通过 POST 回报结果，不需要自动化协议。

## 步骤

1. 在 `main` 上确认工作区干净，执行：

   ```sh
   pnpm install --frozen-lockfile
   pnpm check
   pnpm api:check
   pnpm test:browser
   pnpm release:check
   ```

2. 检查 `.changeset/` 中待发布的变更说明，执行 `pnpm changeset version` 生成版本号与各包 CHANGELOG，审阅差异后提交（`chore(release): version packages`）。
3. **需要授权**：`pnpm -r publish --access restricted`（或维护者选择的访问级别）。
4. **需要授权**：创建并推送标签 `vX.Y.Z`，更新根 CHANGELOG 的发布日期。

## 版本规则

语义化版本，0.x 阶段：不兼容的公共 API 变更提升次版本号，修复提升修订号。`docs/api/SURFACE.md` 的差异就是公共 API 的变更清单。
