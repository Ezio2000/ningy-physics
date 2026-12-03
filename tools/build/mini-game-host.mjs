import { createContext, runInContext } from "node:vm";
import { execFileSync } from "node:child_process";
import assert from "node:assert/strict";
import { compareRuntime } from "./compare-runtime.mjs";
// The vendor wraps compiled game.js in its named module protocol. These host
// bindings exercise those emitted bytes and retain the same canvas/frame assertions.
const moduleHost = `
  globalThis.GameGlobal=globalThis;globalThis.TMAConfig={};
  const definitions=new Map(),instances=new Map();
  globalThis.define=(name,factory)=>definitions.set(name,factory);
  globalThis.require=name=>{
    if(instances.has(name))return instances.get(name).exports;
    const factory=definitions.get(name);if(!factory)throw new Error("Missing compiled module "+name);
    const m={exports:{}};instances.set(name,m);
    factory(require,m,m.exports,Function,Promise,undefined,undefined,undefined,undefined,requestAnimationFrame,undefined,GameGlobal,undefined,undefined,undefined,GameGlobal);
    return m.exports;
  };`;
// This function also runs inside the external JS shell; all host state belongs to one game.
function createCanvasHost(api) {
  const receiptPrefix = "NINGY_ACCEPTANCE ";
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
  const bindings = {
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
  };
  return {
    bindings,
    simulate() {
      for (let i = 0; i <= 120; i++) next((i * 1000) / 60);
      return { frames, drawnY, receipt };
    },
  };
}
function checkFrames({ frames, drawnY }) {
  assert.equal(frames, 121);
  assert.ok(Math.abs(drawnY - (640 * 0.85 - 0.299 * 60)) < 0.01);
}
export function verifyMiniGame(code, platform, api, expected, compiled = false) {
  const screen = createCanvasHost(api),
    host = createContext(screen.bindings);
  runInContext(
    "Object.hasOwn=undefined; Promise.allSettled=undefined; globalThis.AggregateError=undefined; globalThis.WebAssembly=undefined; globalThis.SharedArrayBuffer=undefined;",
    host,
  );
  if (compiled) runInContext(moduleHost, host);
  runInContext(code, host, {
    filename: platform + "/game.js",
  });
  const result = screen.simulate();
  checkFrames(result);
  assert.deepEqual(result.receipt, expected);
}

export function verifyQuickJs(executable, file, api, expected) {
  const source = `
    const screen=(${createCanvasHost.toString()})(${JSON.stringify(api)});
    Object.assign(globalThis, screen.bindings);
    std.loadScript(${JSON.stringify(file)});
    std.out.puts(JSON.stringify(screen.simulate()));
  `;
  const result = JSON.parse(
    execFileSync(executable, ["--std", "-e", source], {
      encoding: "utf8",
      timeout: 60000,
    }),
  );
  checkFrames(result);
  if (expected) return compareRuntime("QuickJS " + api, result.receipt, expected);
  assert.equal(result.receipt, undefined);
}
