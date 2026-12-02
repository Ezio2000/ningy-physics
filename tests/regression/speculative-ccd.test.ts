import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  halfSpace2D,
  box2D,
  box3D,
  sphere,
  circle,
  capsule2D,
  PhysicsWorld3D,
  openWorld,
  saveWorld,
} from "@ningy/physics";
it("limits approaching normal travel without speculative friction or near-miss contacts", () => {
  const w = createWorld3D({
    gravity: [0, 0, 0],
    timeStep: 0.1,
    ccdMode: "speculative",
    speculativeContactDistance: 0.02,
  });
  w.createBody({ type: "static", shape: box3D([0.01, 1, 1]) });
  const hit = w.createBody({
      position: [-3, 0, 0],
      velocity: [70, 1, 0],
      shape: sphere(0.1),
      collider: { friction: 1 },
    }),
    miss = w.createBody({ position: [-3, 1.2, 0], velocity: [70, 0, 0], shape: sphere(0.1) });
  w.step();
  expect(w.speculativeContacts).toBe(1);
  expect(w.toiEvents).toBe(0);
  expect(w.getBody(hit).position[0]).toBeCloseTo(-0.13, 7);
  expect(w.getBody(hit).velocity[1]).toBeCloseTo(1, 10);
  expect(w.getBody(miss).position[0]).toBeCloseTo(4, 10);
});
it("solves predictions for independent fast pairs in the same substep without exchanging spurious momentum", () => {
  const w = createWorld3D({ timeStep: 0.1, gravity: [0, 0, 0], ccdMode: "speculative" });
  const ids = Array.from({ length: 4 }, (_, i) =>
    w.createBody({
      mass: i % 2 ? 2 : 1,
      position: [i % 2 ? 4 : -4, 4 * (i >> 1), 0],
      velocity: [i % 2 ? -50 : 100, 0, 0],
      shape: sphere(0.2),
    }),
  );
  w.step();
  expect(w.speculativeContacts).toBe(2);
  for (let j = 0; j < 4; j += 2) {
    const a = w.getBody(ids[j]!),
      b = w.getBody(ids[j + 1]!);
    expect(b.position[0] - a.position[0]).toBeCloseTo(0.4, 8);
    expect(a.velocity[0] + 2 * b.velocity[0]).toBeCloseTo(0, 10);
  }
});
it("detects rotational re-entry from an initially touching and separating feature", () => {
  const angle = 0.5;
  for (const shape of [box2D([2, 0.1]), capsule2D(0.1, 2)]) {
    const box = shape.kind === "box",
      start = box ? angle : Math.PI / 2 - angle,
      y = box ? 2 * Math.sin(angle) + 0.1 * Math.cos(angle) : 2 * Math.sin(angle) + 0.1;
    for (const ccdMode of ["sweep", "speculative"] as const) {
      const w = createWorld2D({ timeStep: 0.1, gravity: [0, 0], ccdMode });
      w.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
      const b = w.createBody({
        shape,
        mass: 1,
        position: [0, y],
        angle: start,
        angularVelocity: box ? -16 : 16,
        collider: { friction: 0 },
      });
      w.step();
      expect(w.toiEvents).toBeGreaterThan(0);
      expect(w.ccdClampedTime).toBe(0);
      expect(w.getBody(b).velocity[1]).toBeGreaterThan(1);
    }
  }
});
it("selects per-body quality, swept radius, speed thresholds and suspended continuous processing", () => {
  function run(enabled: boolean, threshold: number, radius: number) {
    const w = createWorld2D({ timeStep: 0.1, gravity: [0, 0], ccdEnabled: enabled });
    w.createBody({ type: "static", shape: box2D([0.01, 0.3]) });
    const b = w.createBody({
      shape: circle(0.15),
      position: [-3, 0.55],
      velocity: [60, 0],
      motionQuality: { ccdMode: "sweep", ccdMotionThreshold: threshold, sweptRadius: radius },
    });
    w.step();
    return { events: w.toiEvents, x: w.getBody(b).position[0] };
  }
  expect(run(true, 0, 0.4).events).toBeGreaterThan(0);
  expect(run(true, 0, 0).x).toBeCloseTo(3);
  expect(run(true, 99, 0.4).x).toBeCloseTo(3);
  expect(run(false, 0, 0.4).x).toBeCloseTo(3);
});
it("persists motion overrides and rejects stale references after body recycling", () => {
  const w = createWorld3D({ timeStep: 0.03, gravity: [0, 0, 0], ccdSubsteps: 2 });
  w.createBody({ type: "static", shape: box3D([0.01, 1, 1]) });
  const b = w.createBody({
    shape: sphere(0.2),
    position: [-2, 0, 0],
    velocity: [80, 0, 0],
    motionQuality: { ccdMode: "speculative" },
  });
  const next = openWorld(saveWorld(w));
  if (!(next instanceof PhysicsWorld3D)) throw Error("dimension");
  next.step();
  w.step();
  expect(w.speculativeContacts).toBeGreaterThan(0);
  expect(w.solverStatistics.slices).toBe(2);
  expect(saveWorld(next)).toEqual(saveWorld(w));
  w.destroyBody(b);
  const c = w.createBody({ position: [-2, 0, 0], velocity: [180, 0, 0], shape: sphere(0.2) });
  expect(() => w.resetMotion(b)).toThrow();
  w.step();
  expect(w.getBody(c).position[0]).toBeGreaterThan(2);
});
