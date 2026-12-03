/**
 * Builds the mini-game smoke test: computes reference fingerprints in Node,
 * bundles tools/minigame/entry.js (with them embedded) into one ES2017
 * script, and writes it into the WeChat and Douyin project folders. Open a
 * folder in the platform's developer tool (or preview it on a phone) and
 * read PASS / FAIL on the screen. Usage: pnpm minigame:build
 */
import fs from "node:fs";
import path from "node:path";
import { Worker } from "node:worker_threads";
import { build } from "esbuild";
import type { WorkerSpawner } from "@ningy/physics-compute";
import { runScenarios } from "../browser/scenarios.js";

const here = import.meta.dirname;
const spawn: WorkerSpawner = (entry) => {
  const worker = new Worker(
    `const { parentPort } = require("node:worker_threads");
     (${entry})((m) => parentPort.postMessage(m), (h) => parentPort.on("message", h));`,
    { eval: true },
  );
  return {
    post: (message) => worker.postMessage(message),
    listen: (handler) => worker.on("message", handler),
    terminate: () => void worker.terminate(),
  };
};

const reference = await runScenarios(spawn);
const expected = {
  world3: reference.world3,
  world2: reference.world2,
  fluid: reference.fluid,
  math: reference.math,
};
const result = await build({
  entryPoints: [path.join(here, "entry.js")],
  bundle: true,
  format: "iife",
  target: "es2017",
  minify: true,
  write: false,
  define: { __NINGY_EXPECTED__: JSON.stringify(expected) },
  // Mini-game globals: WeChat exposes GameGlobal; older engines lack globalThis.
  banner: {
    js: 'if (typeof globalThis === "undefined") { (typeof GameGlobal !== "undefined" ? GameGlobal : this).globalThis = typeof GameGlobal !== "undefined" ? GameGlobal : this; }',
  },
});
const bundle = result.outputFiles[0]!.text;
for (const platform of ["wechat", "douyin"]) {
  fs.writeFileSync(path.join(here, platform, "ningy-smoke.js"), bundle);
}
console.log(
  `Wrote ningy-smoke.js (${(bundle.length / 1024).toFixed(0)} KiB) to wechat/ and douyin/.`,
);
process.exit(0);
