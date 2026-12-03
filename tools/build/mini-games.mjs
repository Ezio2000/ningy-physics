import { build } from "vite";
import { copyFile, readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { verifyMiniGame, verifyQuickJs } from "./mini-game-host.mjs";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";

const verify = process.argv.includes("--verify");
const references = verify ? runtimeScenes() : undefined;
async function buildProject(root, out, acceptance) {
  const entry = resolve(root, "game.ts");
  const fixture = resolve("tests/fixtures/mini-game-acceptance.mjs");
  await build({
    configFile: false,
    root,
    publicDir: false,
    logLevel: "warn",
    plugins: acceptance
      ? [
          {
            name: "mini-game-runtime-scenes",
            enforce: "pre",
            transform(code, id) {
              if (id === entry)
                return { code: "import " + JSON.stringify(fixture) + ";\n" + code, map: null };
            },
          },
        ]
      : [],
    build: {
      outDir: out,
      emptyOutDir: false,
      target: "es2019",
      lib: { entry, name: "NingyDrop", formats: ["iife"], fileName: () => "game.js" },
    },
  });
  for (const name of ["game.json", "project.config.json"])
    await copyFile(resolve(root, name), resolve(out, name));
}
for (const [platform, api] of [
  ["wechat", "wx"],
  ["douyin", "tt"],
]) {
  const root = resolve("examples", platform),
    profiles = verify ? [false, true] : [process.argv.includes("--acceptance")];
  for (const acceptance of profiles) {
    const out = acceptance ? resolve("artifacts", "mini-games", platform) : resolve(root, "dist");
    await buildProject(root, out, acceptance);
    if (verify)
      verifyMiniGame(
        await readFile(resolve(out, "game.js"), "utf8"),
        platform,
        api,
        acceptance ? references : undefined,
      );
    if (verify && process.env.NINGY_QUICKJS) {
      const scenes = verifyQuickJs(
        process.env.NINGY_QUICKJS,
        resolve(out, "game.js"),
        api,
        acceptance ? references : undefined,
      );
      console.log(JSON.stringify({ runtime: "QuickJS", platform, frames: 121, scenes }));
    }
    console.log(
      platform +
        " · " +
        out +
        (verify
          ? " · 121 simulated host frames passed" +
            (acceptance ? ", all numerical replays matched Node" : "")
          : ""),
    );
  }
}
