import { expect, it } from "vitest";
import {
  encodeBinary,
  decodeBinary,
  encodeJson,
  decodeJson,
  createDelta,
  applyDelta,
  stateHash,
  MigrationRegistry,
} from "@ningy/physics-serialization";
it("round-trips independent binary and JSON representations including exact exceptional values", () => {
  const input = {
    key: "震动\ud800",
    $ningy: [null, Infinity, -Infinity, -0, NaN, true],
    bytes: Uint8Array.of(0, 127, 255),
    nested: Object.fromEntries([["__proto__", 7]]),
  };
  for (const result of [decodeBinary(encodeBinary(input)), decodeJson(encodeJson(input))]) {
    expect(result).toEqual(input);
    expect(stateHash(result)).toBe(stateHash(input));
  }
  expect(encodeBinary({ b: 1, a: 2 })).toEqual(encodeBinary({ a: 2, b: 1 }));
  expect(() => decodeBinary(encodeBinary(input).subarray(0, 15))).toThrow();
  expect(() => decodeJson('{"$ningy":["bytes","0Z"]}')).toThrow();
});
it("applies sparse deltas across growth and shrinkage and checks both fingerprints", () => {
  const a = Uint8Array.of(1, 2, 3, 4, 5),
    b = Uint8Array.of(1, 9, 3, 2, 5, 0, 1);
  for (const [source, target] of [
    [a, b],
    [b, a],
  ] as const) {
    const d = createDelta(source, target);
    expect(applyDelta(source, d)).toEqual(target);
    expect(() => applyDelta(target, d)).toThrow();
    expect(() => applyDelta(source, { ...d, target: "bad" })).toThrow();
  }
});
it("requires a complete, strictly advancing schema migration path", () => {
  const registry = new MigrationRegistry();
  registry.register(0, () => ({ format: "demo", version: 1, value: 3 }));
  expect(registry.upgrade({ format: "demo", version: 0 }, 1)).toEqual({
    format: "demo",
    version: 1,
    value: 3,
  });
  expect(() => registry.upgrade({ format: "demo", version: 0 }, 2)).toThrow();
  registry.register(1, () => ({ format: "demo", version: 1 }));
  expect(() => registry.upgrade({ format: "demo", version: 1 }, 2)).toThrow();
});
