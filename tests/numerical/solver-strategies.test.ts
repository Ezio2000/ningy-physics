import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  halfSpace2D,
  halfSpace3D,
  box3D,
  circle,
  sphere,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
  sampleWorld,
} from "@ningy/physics";
it("advances TGS time on local anchors and restores a temporal stack with its solver statistics", () => {
  const w = createWorld3D({
    gravity: [0, -9.81, 0],
    timeStep: 1 / 120,
    substeps: 2,
    sleepingEnabled: false,
    solver: { solverStrategy: "tgs", temporalSubsteps: 4, temporalIterations: 4 },
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const ids = Array.from({ length: 4 }, (_, i) =>
    w.createBody({ position: [0, i + 0.5, 0], shape: box3D([0.5, 0.5, 0.5]) }),
  );
  for (let i = 0; i < 400; i++) w.step();
  expect(w.getBody(ids[3]!).position[1]).toBeCloseTo(3.5, 1);
  expect(w.solverStatistics.slices).toBe(8);
  expect(w.solverStatistics.manifoldBuilds).toBe(4);
  expect(w.solverStatistics.anchorUpdates).toBe(4);
  expect(w.solverStatistics.residual).toBeLessThan(0.003);
  expect(sampleWorld(w).solver).toEqual(w.solverStatistics);
  const archive = saveWorld(w),
    next = openWorld(archive);
  if (!(next instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(next.solverStatistics).toEqual(w.solverStatistics);
  for (let i = 0; i < 60; i++) {
    next.step();
    w.step();
  }
  expect(saveWorld(next)).toEqual(saveWorld(w));
});
it("recovers analytic rebound for both projected algorithms and removes it by material policy", () => {
  for (const strategy of ["pgs", "jacobi", "tgs"] as const)
    for (const restitutionModel of ["newton", "none"] as const) {
      const w = createWorld2D({
        timeStep: 0.02,
        gravity: [0, 0],
        ccdMode: "sweep",
        solver: {
          solverStrategy: strategy,
          restitutionModel,
          velocityIterations: 128,
          temporalIterations: 24,
          convergenceThreshold: 1e-9,
        },
      });
      w.createBody({
        type: "static",
        shape: halfSpace2D([0, 1]),
        collider: { friction: 0, restitution: 0.5 },
      });
      const id = w.createBody({
        shape: circle(0.25),
        position: [0, 0.45],
        velocity: [0, -20],
        collider: { friction: 0, restitution: 0.5 },
      });
      w.step();
      expect(w.getBody(id).velocity[1]).toBeCloseTo(restitutionModel === "newton" ? 10 : 0, 7);
    }
});
it("balances a compliant support at F times compliance with zero rest velocity", () => {
  for (const hz of [60, 120, 240]) {
    const w = createWorld3D({
      timeStep: 1 / hz,
      gravity: [0, -10, 0],
      sleepingEnabled: false,
      solver: { contactCompliance: 0.001, penetrationSlop: 0.001 },
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    const b = w.createBody({ mass: 2, shape: sphere(0.5), position: [0, 0.5, 0] });
    for (let i = 0; i < 20 * hz; i++) w.step();
    expect(w.getBody(b).position[1]).toBeCloseTo(0.5 - 0.001 - 0.001 * 20, 5);
    expect(w.getBody(b).velocity[1]).toBeCloseTo(0, 5);
  }
});
it("uses kinetic Baumgarte bias only when enabled and supports friction-free sliding", () => {
  for (const splitImpulse of [true, false]) {
    const w = createWorld3D({
      timeStep: 0.01,
      gravity: [0, 0, 0],
      solver: { splitImpulse, baumgarteFactor: 0.2, maximumBiasVelocity: 1.25 },
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    const id = w.createBody({ position: [0, 0.3, 0], shape: sphere(0.5) });
    w.step();
    expect(w.getBody(id).velocity[1]).toBeCloseTo(splitImpulse ? 0 : 1.25, 10);
  }
  const w = createWorld3D({
    timeStep: 0.01,
    solver: {
      frictionModel: "none",
      solverStrategy: "jacobi",
      velocityIterations: 24,
      shockPropagation: true,
    },
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const id = w.createBody({
    shape: box3D([0.5, 0.5, 0.5]),
    position: [0, 0.5, 0],
    velocity: [3, 0, -2],
  });
  for (let i = 0; i < 50; i++) w.step();
  expect(w.getBody(id).velocity[0]).toBeCloseTo(3, 10);
  expect(w.getBody(id).velocity[2]).toBeCloseTo(-2, 10);
});
