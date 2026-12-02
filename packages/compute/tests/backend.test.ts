import { describe, it, expect } from "vitest";
import {
  computeCapabilities,
  createPositionBackend,
  type PositionColumns,
} from "@ningy/physics-compute";
const cap = computeCapabilities();
function sample(n: number): PositionColumns {
  const column = (v: number) =>
    Float64Array.from({ length: n }, (_, i) => Math.cos(i * 0.2 + v) * v);
  return { x: column(1), y: column(2), z: column(3), vx: column(4), vy: column(5), vz: column(6) };
}
for (const kind of ["wasm", "wasm-simd"] as const)
  describe.runIf(kind === "wasm" ? cap.wasm : cap.simd)(kind, () => {
    it("matches JavaScript on odd, masked ranges and after WASM memory growth", () => {
      const ref = createPositionBackend("javascript"),
        actual = createPositionBackend(kind);
      for (const n of [3, 16387, 257]) {
        const a = sample(n + 5),
          b = sample(n + 5),
          m = Float64Array.from({ length: n }, (_, i) => (i % 5 ? 1 : 0)),
          s = Float64Array.from({ length: n }, (_, i) => (i % 7 === 0 ? 1 : 0));
        for (const dt of [0.013, -0.002, 0]) {
          ref.advance(a, n, dt, m, s);
          actual.advance(b, n, dt, m, s);
        }
        expect(b.x).toEqual(a.x);
        expect(b.y).toEqual(a.y);
        expect(b.z).toEqual(a.z);
        expect(b.vx).toEqual(a.vx);
      }
    });
  });
it("validates a complete batch before mutating outputs", () => {
  const b = createPositionBackend(),
    a = sample(3),
    before = a.x.slice();
  expect(() => b.advance(a, 4, 0.1, new Float64Array(8))).toThrow();
  expect(a.x).toEqual(before);
});
