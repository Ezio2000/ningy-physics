import { build } from "vite";
import { copyFile, readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createContext, runInContext } from "node:vm";
import assert from "node:assert/strict";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";

const verify = process.argv.includes("--verify");
const references = verify ? runtimeScenes() : undefined;
const receiptPrefix = "NINGY_ACCEPTANCE ";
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
async function verifyProject(platform, api, dir, acceptance) {
  let next,
    drawnY = 0,
    frames = 0,
    receipt;
  const drawing = {
    beginPath() {},
    arc(_x, y) {
      drawnY = y;
    },
    fill() {
      frames++;
    },
    fillRect() {},
  };
  const canvas = { width: 360, height: 640, getContext: () => drawing };
  const host = createContext({
    [api]: { createCanvas: () => canvas },
    requestAnimationFrame: (callback) => {
      next = callback;
    },
    console: {
      info(message) {
        if (message.startsWith(receiptPrefix))
          receipt = JSON.parse(message.slice(receiptPrefix.length));
      },
    },
  });
  runInContext(
    "Object.hasOwn=undefined; globalThis.WebAssembly=undefined; globalThis.SharedArrayBuffer=undefined;",
    host,
  );
  runInContext(await readFile(resolve(dir, "game.js"), "utf8"), host, {
    filename: platform + "/game.js",
  });
  for (let i = 0; i <= 120; i++) next((i * 1000) / 60);
  assert.equal(frames, 121);
  assert.ok(Math.abs(drawnY - (640 * 0.85 - 0.299 * 60)) < 0.01);
  if (acceptance) assert.deepEqual(receipt, references);
  else assert.equal(receipt, undefined);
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
    if (verify) await verifyProject(platform, api, out, acceptance);
    console.log(
      platform +
        " · " +
        out +
        (verify
          ? " · 121 simulated host frames passed" +
            (acceptance ? ", three numerical replays matched Node" : "")
          : ""),
    );
  }
}
