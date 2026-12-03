import { expect, it } from "vitest";
import { createWorld3D } from "@ningy/physics";
it("retains explicit world overrides when applying a preset, and restores all layers atomically", () => {
  const w = createWorld3D({ solver: { velocityIterations: 12 } });
  w.applyPreset("high-precision");
  expect(w.configuration.resolve().substeps).toBe(2);
  expect(w.configuration.resolve().velocityIterations).toBe(12);
  w.configureSystem("solver", { velocityIterations: 20 });
  const snapshot = JSON.parse(JSON.stringify(w.configuration.snapshot()));
  w.configuration.resetSolver();
  expect(w.configuration.resolve().velocityIterations).toBe(12);
  w.configuration.resetWorld("velocityIterations");
  expect(w.configuration.resolve().velocityIterations).toBe(16);
  w.configuration.restore(snapshot);
  expect(w.configuration.resolve().velocityIterations).toBe(20);
  const before = w.configuration.resolve();
  expect(() =>
    w.configuration.restore({
      ...snapshot,
      solver: { ...snapshot.solver, overrides: { velocityIterations: -1 } },
    }),
  ).toThrow();
  expect(w.configuration.resolve()).toBe(before);
});
it("validates nested updates as one unit and applies effective gravity to live bodies", () => {
  const w = createWorld3D({ timeStep: 0.1 });
  const b = w.createBody({});
  expect(() => w.configure({ gravity: [0, 0, 0], solver: { velocityIterations: 0 } })).toThrow();
  expect(w.configuration.resolve().gravity).toEqual([0, -9.81, 0]);
  w.configure({ gravity: [1, 0, 0] });
  w.configureBody(b, { gravityFactor: 2 });
  w.step();
  expect(w.getBody(b).velocity[0]).toBeCloseTo(0.2);
});
