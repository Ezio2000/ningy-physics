import { expect, it } from "vitest";
import {
  axisAngle,
  bracketedRoot,
  clamp,
  cubicHermite,
  lerp,
  Matrix4,
  nearlyEqual,
  OdeIntegrator,
  orthonormalBasis,
  randomDirection2D,
  randomDirection3D,
  SecondOrderIntegrator,
  slerp,
  smoothstep,
  Transform2D,
  Transform3D,
  Vector3,
  verletPositions,
  wrapAngle,
} from "@ningy/physics-math";
it("composes local frames, inverts them and transforms overlapping packed views", () => {
  const pose: Transform3D = { position: [3, 4, 5], orientation: axisAngle([1, 2, -1], 1.4) },
    child: Transform3D = { position: [-2, 1, 0], orientation: axisAngle([0, 1, 0], 0.4) },
    p: Vector3 = [1, -3, 4];
  const v = Transform3D.point(pose, Transform3D.point(child, p)),
    composed = Transform3D.compose(pose, child);
  expect(Transform3D.point(composed, p)).toEqual(v.map((x) => expect.closeTo(x, 12)));
  expect(Transform3D.point(Transform3D.inverse(composed), v)).toEqual(
    p.map((x) => expect.closeTo(x, 12)),
  );
  expect(Matrix4.transform(Transform3D.matrix(composed), [...p, 1])).toEqual([
    ...v.map((x) => expect.closeTo(x, 12)),
    1,
  ]);
  for (const shift of [-1, 0, 1, 3]) {
    const buf = new Float64Array(12),
      start = shift < 0 ? -shift : 0,
      input = buf.subarray(start, start + 6),
      output = buf.subarray(start + shift, start + shift + 6);
    input.set([...p, ...v]);
    const expected = [...Transform3D.point(pose, p), ...Transform3D.point(pose, v)];
    Transform3D.batch(pose, input, output);
    expect([...output]).toEqual(expected.map((x) => expect.closeTo(x, 12)));
  }
  const a: Transform2D = { position: [1, 4], angle: -1.8 },
    b: Transform2D = { position: [4, -1], angle: 0.24 },
    c = Transform2D.compose(a, b);
  expect(
    Transform2D.point(Transform2D.inverse(c), Transform2D.point(a, Transform2D.point(b, [4, -8]))),
  ).toEqual([expect.closeTo(4, 13), expect.closeTo(-8, 13)]);
});
it("interpolates through the short arc and builds right handed tangent frames", () => {
  const q = axisAngle([0, 1, 0], 0.77);
  expect(slerp(q, [-q[0], -q[1], -q[2], -q[3]], 0.5)).toEqual(q.map((x) => expect.closeTo(x, 14)));
  const [a, b, n] = orthonormalBasis([1e-10, -9, 4]);
  expect(Vector3.cross(a, b)).toEqual(n.map((x) => expect.closeTo(x, 14)));
  expect(Math.hypot(...randomDirection2D(() => 0.3))).toBeCloseTo(1, 15);
  expect(Math.hypot(...randomDirection3D(() => 0.7))).toBeCloseTo(1, 15);
  expect(smoothstep(2, 4, 3)).toBe(0.5);
  expect(lerp(-3, 5, 0.75)).toBe(3);
  expect(cubicHermite(4, 6, 2, 2, 0.5)).toBe(5);
  expect(wrapAngle((5 * Math.PI) / 2)).toBeCloseTo(Math.PI / 2);
  expect(clamp(-1, 0, 2)).toBe(0);
  expect(nearlyEqual(Infinity, Infinity)).toBe(true);
  expect(nearlyEqual(Infinity, 3)).toBe(false);
  expect(nearlyEqual(NaN, NaN)).toBe(false);
});
it("safeguards Newton iterations with a bracket and enforces a convergence bound", () => {
  for (const derivative of [() => 0, (x: number) => 3 * x * x, () => Infinity])
    expect(bracketedRoot((x) => x ** 3 - 2, -2, 2, { derivative }).root).toBeCloseTo(
      Math.cbrt(2),
      11,
    );
  expect(bracketedRoot((x) => x, 0, 1).iterations).toBe(0);
  expect(() => bracketedRoot((x) => x * x + 1, -2, 2)).toThrow(/bracketed/);
  expect(() => bracketedRoot((x) => x * x - 2, 0, 2, { maxIterations: 1 })).toThrow(/converge/);
});
it("recovers fourth-order convergence on a harmonic oscillator with reusable state", () => {
  const solver = new OdeIntegrator(2);
  const error = (count: number) => {
    const state = Float64Array.of(1, 0);
    for (let i = 0; i < count; i++)
      solver.step("rk4", i / count, 1 / count, state, (_t, y, out) => {
        out[0] = y[1]!;
        out[1] = -y[0]!;
      });
    return Math.hypot(state[0]! - Math.cos(1), state[1]! + Math.sin(1));
  };
  expect(error(8) / error(16)).toBeGreaterThan(15.9);
  const state = Float64Array.of(1, 0);
  expect(() =>
    solver.step("rk4", 0, 1, state, (t, _y, out) => {
      if (t > 0) throw new Error("derivative");
      out.fill(1);
    }),
  ).toThrow("derivative");
  expect([...state]).toEqual([1, 0]);
});
it("reproduces free fall and keeps the two output columns independent", () => {
  const solver = new SecondOrderIntegrator(1),
    a = (_t: number, _x: Readonly<Float64Array>, out: Float64Array) => {
      out[0] = -10;
    };
  for (const [method, height] of [
    ["explicit-euler", 6.25],
    ["semi-implicit-euler", 3.75],
    ["velocity-verlet", 5],
  ] as const) {
    const x = Float64Array.of(10),
      v = Float64Array.of(0);
    for (let i = 0; i < 4; i++) solver.step(method, i / 4, 0.25, x, v, a);
    expect(x[0]).toBe(height);
    expect(v[0]).toBe(-10);
  }
  const prev = Float64Array.of(10 - 5 * 0.25 ** 2),
    curr = Float64Array.of(10);
  for (let i = 0; i < 4; i++) verletPositions(prev, curr, [-10], 0.25);
  expect(curr[0]).toBe(5);
  expect(() => solver.step("velocity-verlet", 0, 1, curr, curr, a)).toThrow();
  expect(() => verletPositions(curr, curr, [-10], 0.25)).toThrow();
});
