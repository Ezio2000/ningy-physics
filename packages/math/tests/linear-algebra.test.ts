import { expect, it } from "vitest";
import {
  LinearSystem,
  Matrix2,
  Matrix3,
  Matrix4,
  Symmetric3,
  principalAxes,
  type Vector3,
} from "@ningy/physics-math";
it("solves pivoted matrices with aliasing and scale-aware singularity detection", () => {
  const a = [0, 2e-25, 0, 1e-25, 0, 0, 0, 0, 3e-25] as const,
    lu = LinearSystem.factor(a, 3)!;
  const b = Float64Array.of(4e-25, 1e-25, 9e-25);
  lu.solveInto(b, b).forEach((value, i) => expect(value).toBeCloseTo(i + 1, 14));
  expect(Matrix2.determinant([1, 2, 3, 4])).toBe(-2);
  expect(() => Matrix2.inverse([1, 2, 2, 4])).toThrow();
  const m = [1, 0, 3, 1, 2, 1, 0, 2, 0, 0, 1, 2, 0, 0, 0, 1] as const;
  Matrix4.multiply(m, Matrix4.inverse(m)).forEach((x, i) =>
    expect(x).toBeCloseTo(Matrix4.identity()[i]!, 12),
  );
});
it("resolves repeated, signed and non-axis-aligned eigenpairs over wide scales", () => {
  for (const scale of [1e-90, 1, 1e90])
    for (const raw of [
      [3, 3, 3, 0, 0, 0],
      [1, -3, 4, 0.8, -1, 0.2],
      [4, 4, 4, 1, 1, 1],
    ]) {
      const t = raw.map((v) => v * scale) as unknown as Symmetric3,
        { values, axes } = principalAxes(t);
      expect(Matrix3.determinant(axes)).toBeCloseTo(1, 13);
      for (let i = 0; i < 3; i++) {
        const axis: Vector3 = [axes[i]!, axes[i + 3]!, axes[i + 6]!],
          product = Symmetric3.apply(t, axis);
        for (let k = 0; k < 3; k++)
          expect(product[k]! / scale).toBeCloseTo((values[i]! / scale) * axis[k]!, 12);
      }
    }
});
