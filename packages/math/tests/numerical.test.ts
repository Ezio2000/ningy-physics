import { describe, expect, it } from "vitest";
import {
  ExplicitEuler,
  Matrix3,
  Midpoint,
  Quaternion,
  RungeKutta4,
  SemiImplicitEuler,
  Vector3,
  VelocityVerlet,
  findRootBisection,
  findRootIllinois,
  solveLinearSystem,
  symmetricEigen3,
  type OdeIntegrator,
} from "@ningy/physics-math";

describe("symmetricEigen3", () => {
  it("reconstructs random symmetric matrices", () => {
    for (let seed = 1; seed < 30; seed++) {
      const r = (k: number) => Math.sin(seed * 97.1 + k * 13.7) * 5;
      const m = new Matrix3(r(1), r(2), r(3), r(2), r(4), r(5), r(3), r(5), r(6));
      const values = new Vector3();
      const vectors = new Matrix3();
      const sweeps = symmetricEigen3(m, values, vectors);
      expect(sweeps).toBeLessThan(10);
      expect(vectors.determinant()).toBeCloseTo(1, 12);
      const reconstructed = vectors
        .clone()
        .multiply(new Matrix3().setDiagonal(values.x, values.y, values.z))
        .multiply(vectors.clone().transpose());
      expect(reconstructed.equals(m, 1e-10)).toBe(true);
    }
  });

  it("handles repeated eigenvalues of a rotated symmetric tensor", () => {
    const rotation = new Matrix3().setFromQuaternion(
      new Quaternion().setFromAxisAngle(new Vector3(1, 1, 0).scale(Math.SQRT1_2), 0.8),
    );
    const tensor = new Matrix3().setDiagonal(2, 2, 5).rotateTensor(rotation);
    const values = new Vector3();
    symmetricEigen3(tensor, values, new Matrix3());
    const sorted = [values.x, values.y, values.z].sort((a, b) => a - b);
    expect(sorted[0]).toBeCloseTo(2, 12);
    expect(sorted[1]).toBeCloseTo(2, 12);
    expect(sorted[2]).toBeCloseTo(5, 12);
  });
});

describe("solveLinearSystem", () => {
  it("solves systems that need pivoting", () => {
    const a = new Float64Array([0, 2, 1, 1, -1, 0, 3, 0, 1]);
    const b = new Float64Array([5, -1, 4]);
    const x = new Float64Array(3);
    expect(solveLinearSystem(a, b, x, 3)).toBe(true);
    expect([...x].map((v) => Number(v.toFixed(12)))).toEqual([1, 2, 1]);
  });

  it("reports singular systems", () => {
    const a = new Float64Array([1, 2, 2, 4]);
    expect(solveLinearSystem(a, new Float64Array([1, 2]), new Float64Array(2), 2)).toBe(false);
  });
});

describe("root finding", () => {
  const f = (x: number) => x * x * x - 2 * x - 5;
  const root = 2.0945514815423265;

  it("converges with bisection and Illinois", () => {
    const bisection = findRootBisection(f, 2, 3, 1e-12, 100);
    const illinois = findRootIllinois(f, 2, 3, 1e-12, 100);
    expect(bisection.root).toBeCloseTo(root, 10);
    expect(illinois.root).toBeCloseTo(root, 10);
    expect(illinois.converged).toBe(true);
    expect(illinois.iterations).toBeLessThan(bisection.iterations);
  });

  it("returns an exact root at either bracket endpoint from bisection", () => {
    const atLow = findRootBisection((x) => x, 0, 1, 1e-8, 100);
    expect(atLow.root).toBe(0);
    expect(atLow.converged).toBe(true);
    const atHigh = findRootBisection((x) => x - 1, 0, 1, 1e-8, 100);
    expect(atHigh.root).toBe(1);
    expect(atHigh.converged).toBe(true);
  });
});

describe("ODE integrators", () => {
  // Harmonic oscillator y'' = -y with y(0) = 1, y'(0) = 0, exact y = cos t.
  const oscillator = (_t: number, y: Float64Array, out: Float64Array) => {
    out[0] = y[1]!;
    out[1] = -y[0]!;
  };

  function errorAt(integrator: OdeIntegrator, steps: number): number {
    const y = new Float64Array([1, 0]);
    const dt = 1 / steps;
    for (let i = 0; i < steps; i++) integrator.step(oscillator, i * dt, y, dt);
    return Math.abs(y[0]! - Math.cos(1));
  }

  it("achieve their nominal convergence order", () => {
    for (const make of [
      (n: number) => new ExplicitEuler(n),
      (n: number) => new Midpoint(n),
      (n: number) => new RungeKutta4(n),
    ]) {
      const coarse = errorAt(make(2), 50);
      const fine = errorAt(make(2), 100);
      const observedOrder = Math.log2(coarse / fine);
      expect(observedOrder).toBeCloseTo(make(2).order, 0);
    }
  });

  it("keep oscillator energy bounded with symplectic schemes", () => {
    const acceleration = (_t: number, x: Float64Array, out: Float64Array) => {
      out[0] = -x[0]!;
    };
    for (const integrator of [new SemiImplicitEuler(1), new VelocityVerlet(1)]) {
      const x = new Float64Array([1]);
      const v = new Float64Array([0]);
      let maxDrift = 0;
      for (let i = 0; i < 100000; i++) {
        integrator.step(acceleration, i * 0.05, x, v, 0.05);
        maxDrift = Math.max(maxDrift, Math.abs(0.5 * (x[0]! ** 2 + v[0]! ** 2) - 0.5));
      }
      expect(maxDrift).toBeLessThan(0.03);
    }
  });
});
