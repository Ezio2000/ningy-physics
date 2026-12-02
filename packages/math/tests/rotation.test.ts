import { expect, it } from "vitest";
import {
  Vector2,
  Vector3,
  rotateVector,
  unitQuaternion,
  integrateRotation,
} from "@ningy/physics-math";
it("integrates a spatial quarter turn and preserves quaternion norm over 10000 updates", () => {
  const [x, y, z, w] = [0, 0, 0, 1].map((v) => Float64Array.of(v)) as [
    Float64Array,
    Float64Array,
    Float64Array,
    Float64Array,
  ];
  for (let i = 0; i < 10000; i++) integrateRotation(x, y, z, w, 0, 0, 0, Math.PI / 2, 1 / 10000);
  const q = [x[0]!, y[0]!, z[0]!, w[0]!] as const;
  expect(Math.hypot(...q)).toBeCloseTo(1, 13);
  const v = rotateVector(q, [1, 0, 0]);
  expect(v[0]).toBeCloseTo(0, 11);
  expect(v[1]).toBeCloseTo(1, 11);
  expect(() => unitQuaternion([0, 0, 0, 0])).toThrow();
});
it("computes planar and spatial products and rejects undefined directions", () => {
  expect(Vector2.cross([1, 2], [3, 4])).toBe(-2);
  expect(Vector3.cross([1, 0, 0], [0, 1, 0])).toEqual([0, 0, 1]);
  expect(() => Vector3.normalize([0, 0, 0])).toThrow();
});
