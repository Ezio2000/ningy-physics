import { expect, it } from "vitest";
import { sampleWorld, TimingWindow } from "@ningy/physics-diagnostics";
import { createWorld2D } from "@ningy/physics-world";
it("measures translational and rotational energy, gravity and momentum", () => {
  const w = createWorld2D({ gravity: [0, -10] });
  w.createBody({
    position: [0, 2],
    mass: 2,
    inertia: 4,
    velocity: [3, 4],
    angularVelocity: 2,
    gravityFactor: 0.5,
  });
  const s = sampleWorld(w);
  expect(s.kineticEnergy).toBe(33);
  expect(s.potentialEnergy).toBe(20);
  expect(s.linearMomentum).toEqual([6, 8]);
});
it("discards old timing samples and uses nearest-rank percentiles", () => {
  const t = new TimingWindow(3);
  expect(t.percentiles()).toBeUndefined();
  for (const n of [99, 1, 3, 2]) t.record(n);
  expect(t.percentiles()).toEqual({ p50: 2, p95: 3, p99: 3 });
});
