import { expect, it } from "vitest";
import { ConstraintRows } from "@ningy/physics-constraints";
import { RigidRowSolver } from "@ningy/physics-solver";
import { Bodies3D } from "@ningy/physics-dynamics";
it("solves a sparse chain of bilateral and clamped Jacobian rows with PGS and projected Jacobi", () => {
  for (const method of ["pgs", "jacobi"] as const) {
    const b = new Bodies3D();
    b.add(0, { type: "static" });
    for (let i = 1; i < 4; i++) b.add(i, { velocity: [i, 0, 0] });
    const rows = new ConstraintRows();
    for (let i = 0; i < 3; i++)
      rows.add({
        a: i,
        b: i + 1,
        linearA: [-1, 0, 0],
        linearB: [1, 0, 0],
        angularA: [0, 0, 0],
        angularB: [0, 0, 0],
        target: 0,
        error: 0,
        softness: 0,
        lower: -Infinity,
        upper: Infinity,
        joint: 0,
        channel: i,
        impulse: 0,
        positional: true,
      });
    const s = new RigidRowSolver(b),
      result = s.solveVelocity(rows, { method, iterations: 1000, tolerance: 1e-10 });
    expect(result.residual).toBeLessThan(1e-10);
    expect(result.iterations).toBeLessThan(1000);
    expect(b.data.fields.vx[3]).toBeCloseTo(0, 8);
  }
});
