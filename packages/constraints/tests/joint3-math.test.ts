import { describe, expect, it } from "vitest";
import {
  addPointAngularTerm,
  invertSymmetric3,
  multiplyQuaternions,
  relativeRotationVector,
  rotateVector,
  symmetricForm,
  twistAngle,
} from "@ningy/physics-constraints";

/** Unit quaternion of a rotation by `angle` about the unit axis. */
function axisAngle(x: number, y: number, z: number, angle: number): number[] {
  const s = Math.sin(angle / 2);
  return [x * s, y * s, z * s, Math.cos(angle / 2)];
}

describe("3D joint math", () => {
  it("builds the point-constraint angular term −[r]×I[r]× as r×(I(r×u)) predicts", () => {
    const inertia = new Float64Array([2, 3, 4, 0.5, -0.25, 0.1]);
    const r = [0.3, -1.2, 0.7] as const;
    const term = new Float64Array(6);
    addPointAngularTerm(inertia, 0, 1, r[0], r[1], r[2], term, 0);
    const u = [0.4, 1.1, -0.8] as const;
    // −r × (I(r × u)) computed directly.
    const ru = [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]];
    const iru = [
      2 * ru[0]! + 0.5 * ru[1]! - 0.25 * ru[2]!,
      0.5 * ru[0]! + 3 * ru[1]! + 0.1 * ru[2]!,
      -0.25 * ru[0]! + 0.1 * ru[1]! + 4 * ru[2]!,
    ];
    const expected = [
      -(r[1] * iru[2]! - r[2] * iru[1]!),
      -(r[2] * iru[0]! - r[0] * iru[2]!),
      -(r[0] * iru[1]! - r[1] * iru[0]!),
    ];
    const product = [
      term[0]! * u[0] + term[3]! * u[1] + term[4]! * u[2],
      term[3]! * u[0] + term[1]! * u[1] + term[5]! * u[2],
      term[4]! * u[0] + term[5]! * u[1] + term[2]! * u[2],
    ];
    for (let i = 0; i < 3; i++) expect(product[i]).toBeCloseTo(expected[i]!, 12);
    expect(symmetricForm(term, 0, 1, ...u, ...u)).toBeGreaterThan(0);
  });

  it("inverts packed symmetric matrices", () => {
    const m = new Float64Array([4, 5, 6, 1, -2, 0.5]);
    const inverse = new Float64Array(m);
    invertSymmetric3(inverse, 0);
    const full = (s: Float64Array) => [
      [s[0]!, s[3]!, s[4]!],
      [s[3]!, s[1]!, s[5]!],
      [s[4]!, s[5]!, s[2]!],
    ];
    const a = full(m);
    const b = full(inverse);
    for (let i = 0; i < 3; i++) {
      for (let k = 0; k < 3; k++) {
        const value = a[i]![0]! * b[0]![k]! + a[i]![1]! * b[1]![k]! + a[i]![2]! * b[2]![k]!;
        expect(value).toBeCloseTo(i === k ? 1 : 0, 12);
      }
    }
    const zero = new Float64Array(6);
    invertSymmetric3(zero, 0);
    expect([...zero]).toEqual([0, 0, 0, 0, 0, 0]);
  });

  it("inverts singular blocks on their range only", () => {
    const full = (s: Float64Array) => [
      [s[0]!, s[3]!, s[4]!],
      [s[3]!, s[1]!, s[5]!],
      [s[4]!, s[5]!, s[2]!],
    ];
    const product = (a: number[][], b: number[][]) =>
      a.map((row) =>
        [0, 1, 2].map((k) => row[0]! * b[0]![k]! + row[1]! * b[1]![k]! + row[2]! * b[2]![k]!),
      );
    // Σ λᵢ·uᵢ·uᵢᵀ over an orthonormal basis tilted away from the world axes.
    const c = Math.cos(0.7);
    const sn = Math.sin(0.7);
    const basis = [
      [c, sn, 0],
      [-sn * 0.6, c * 0.6, 0.8],
      [sn * 0.8, -c * 0.8, 0.6],
    ];
    const packed = (lambda: readonly number[]) => {
      const m = new Float64Array(6);
      const pairs = [
        [0, 0],
        [1, 1],
        [2, 2],
        [0, 1],
        [0, 2],
        [1, 2],
      ] as const;
      pairs.forEach(([i, k], e) => {
        let sum = 0;
        for (let b = 0; b < 3; b++) sum += lambda[b]! * basis[b]![i]! * basis[b]![k]!;
        m[e] = sum;
      });
      return m;
    };
    for (const lambda of [
      [2, 0.5, 0],
      [3e-7, 0, 0],
    ]) {
      const m = packed(lambda);
      const pseudo = new Float64Array(m);
      invertSymmetric3(pseudo, 0);
      const expected = packed(lambda.map((l) => (l > 0 ? 1 / l : 0)));
      for (let i = 0; i < 6; i++)
        expect(pseudo[i]! / expected[0]!).toBeCloseTo(expected[i]! / expected[0]!, 9);
      // K·K⁺·K = K.
      const kpk = product(product(full(m), full(pseudo)), full(m));
      for (let i = 0; i < 3; i++)
        for (let k = 0; k < 3; k++)
          expect(kpk[i]![k]! / lambda[0]!).toBeCloseTo(full(m)[i]![k]! / lambda[0]!, 9);
    }
  });

  it("measures relative rotations and hinge twist between joint frames", () => {
    const frames = new Float64Array(8);
    const frameA = axisAngle(0, 0, 1, 0.7);
    const delta = axisAngle(1, 0, 0, -1.1);
    frames.set(frameA, 0);
    multiplyQuaternions(new Float64Array(frameA), 0, new Float64Array(delta), 0, frames, 4);
    // B twisted by −1.1 rad about frame A's x axis.
    expect(twistAngle(frames)).toBeCloseTo(-1.1, 12);
    const vector = new Float64Array(3);
    relativeRotationVector(frames, vector, 0);
    // World rotation vector = R(FA)·(−1.1, 0, 0).
    const expected = new Float64Array(3);
    rotateVector(new Float64Array(frameA), 0, -1.1, 0, 0, expected, 0);
    for (let i = 0; i < 3; i++) expect(vector[i]).toBeCloseTo(expected[i]!, 12);
    // Past half a turn the shorter rotation is reported.
    frames.set(axisAngle(0, 1, 0, 1.9 * Math.PI), 4);
    frames.set([0, 0, 0, 1], 0);
    relativeRotationVector(frames, vector, 0);
    expect(vector[1]).toBeCloseTo(-0.1 * Math.PI, 12);
  });
});
