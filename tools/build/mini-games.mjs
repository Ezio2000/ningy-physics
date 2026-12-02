import { build } from "vite";
import { copyFile, readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { createContext, runInContext } from "node:vm";
import assert from "node:assert/strict";

for (const [platform, api] of [
  ["wechat", "wx"],
  ["douyin", "tt"],
]) {
  const root = resolve("examples", platform),
    out = resolve(root, "dist");
  await build({
    configFile: false,
    root,
    publicDir: false,
    logLevel: "warn",
    build: {
      outDir: out,
      emptyOutDir: false,
      target: "es2019",
      lib: {
        entry: resolve(root, "game.ts"),
        name: "NingyDrop",
        formats: ["iife"],
        fileName: () => "game.js",
      },
    },
  });
  for (const name of ["game.json", "project.config.json"])
    await copyFile(resolve(root, name), resolve(out, name));
  if (process.argv.includes("--verify")) {
    let next,
      drawnY = 0,
      frames = 0;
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
    });
    runInContext("Object.hasOwn=undefined;", host);
    runInContext(await readFile(resolve(out, "game.js"), "utf8"), host, {
      filename: platform + "/game.js",
    });
    for (let i = 0; i <= 120; i++) next((i * 1000) / 60);
    assert.equal(frames, 121);
    assert.ok(Math.abs(drawnY - (640 * 0.85 - 0.299 * 60)) < 0.01);
  }
  console.log(
    platform +
      " · " +
      out +
      (process.argv.includes("--verify") ? " · 121 simulated host frames passed" : ""),
  );
}
