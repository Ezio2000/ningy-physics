/**
 * Runs the built mini-game bundle in a fresh VM context that approximates a
 * mini-game runtime: ECMAScript built-ins only (no WebAssembly, crypto,
 * TextEncoder, SharedArrayBuffer, DOM or Node APIs) plus a `wx` shim whose
 * canvas records the drawn lines. Usage: pnpm minigame:check
 */
import fs from "node:fs";
import path from "node:path";
import vm from "node:vm";

const bundle = fs.readFileSync(path.join(import.meta.dirname, "wechat/ningy-smoke.js"), "utf8");
const drawn: string[] = [];
const canvas = {
  width: 375,
  height: 667,
  getContext: () => ({
    fillRect: () => {},
    fillText: (text: string) => drawn.push(text),
    set fillStyle(_value: string) {},
    set font(_value: string) {},
  }),
};
const context = vm.createContext({ wx: { createCanvas: () => canvas }, console });
vm.runInContext(
  "delete globalThis.WebAssembly; delete globalThis.SharedArrayBuffer; delete globalThis.Atomics;",
  context,
);
for (const name of [
  "WebAssembly",
  "crypto",
  "TextEncoder",
  "SharedArrayBuffer",
  "document",
  "process",
]) {
  if (vm.runInContext(`typeof ${name}`, context) !== "undefined")
    throw new Error(`${name} leaked into the context`);
}
vm.runInContext(bundle, context);
const deadline = Date.now() + 120_000;
while (vm.runInContext("globalThis.__ningySmoke", context) === undefined) {
  if (Date.now() > deadline) throw new Error("The bundle did not report within 120 s");
  await new Promise((resolve) => setTimeout(resolve, 50));
}
const outcome = vm.runInContext("globalThis.__ningySmoke", context) as { isPass: boolean };
console.log(`\nCanvas: ${drawn.join(" | ")}`);
if (!outcome.isPass) {
  console.error("Mini-game check failed.");
  process.exit(1);
}
console.log("Mini-game check passed (VM approximation; real devices are still required).");
