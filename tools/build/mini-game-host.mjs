import { createContext, runInContext } from "node:vm";
import assert from "node:assert/strict";
const receiptPrefix = "NINGY_ACCEPTANCE ";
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
export function verifyMiniGame(code, platform, api, expected, compiled = false) {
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
  if (compiled) runInContext(moduleHost, host);
  runInContext(code, host, {
    filename: platform + "/game.js",
  });
  for (let i = 0; i <= 120; i++) next((i * 1000) / 60);
  assert.equal(frames, 121);
  assert.ok(Math.abs(drawnY - (640 * 0.85 - 0.299 * 60)) < 0.01);
  if (expected) assert.deepEqual(receipt, expected);
  else assert.equal(receipt, undefined);
}
