import { it, expect } from "vitest";
import { createWorld2D, box2D } from "@ningy/physics";
it("matches a 2 Hz undamped spring period for two different effective masses", () => {
  for (const mass of [1, 20]) {
    const w = createWorld2D({ gravity: [0, 0], timeStep: 0.001, sleepingEnabled: false }),
      a = w.createBody({ type: "static" }),
      b = w.createBody({ mass, position: [1.1, 0] });
    w.createJoint({ kind: "spring", bodyA: a, bodyB: b, length: 1, frequency: 2, dampingRatio: 0 });
    let old = 0;
    const extrema: number[] = [];
    for (let i = 0; i < 620; i++) {
      w.step();
      const v = w.getBody(b).velocity[0];
      if (v * old < 0) extrema.push(w.time);
      old = v;
    }
    expect(extrema).toHaveLength(2);
    expect(extrema[0]).toBeCloseTo(0.25, 2);
    expect(extrema[1]).toBeCloseTo(0.5, 2);
  }
});
it("uses angular kinetic energy, external wake impulse magnitude and independent or collective sleep", () => {
  const w = createWorld2D({
    gravity: [0, 0],
    sleepDelay: 0.02,
    timeStep: 0.01,
    angularSleepThreshold: 1,
    sleepEnergyThreshold: 0.01,
    wakeImpulseThreshold: 0.3,
  });
  const heavy = w.createBody({ inertia: 10, angularVelocity: 0.2 }),
    light = w.createBody({ inertia: 0.1, angularVelocity: 0.2 });
  for (let i = 0; i < 20; i++) w.step();
  expect(w.isBodySleeping(heavy)).toBe(false);
  expect(w.isBodySleeping(light)).toBe(true);
  w.applyImpulse(light, [0.2, 0]);
  expect(w.isBodySleeping(light)).toBe(true);
  expect(w.getBody(light).velocity[0]).toBe(0);
  w.applyImpulse(light, [0.4, 0]);
  expect(w.isBodySleeping(light)).toBe(false);
  for (const islandSleeping of [true, false]) {
    const p = createWorld2D({
        gravity: [0, 0],
        timeStep: 0.01,
        islandSleeping,
        wakePropagationMode: "body",
      }),
      a = p.createBody({ sleepDelay: 0.02 }),
      b = p.createBody({ position: [1, 0], sleepDelay: 0.5 });
    p.createDistanceJoint({ bodyA: a, bodyB: b });
    for (let i = 0; i < 4; i++) p.step();
    expect(p.isBodySleeping(a)).toBe(!islandSleeping);
    expect(p.isBodySleeping(b)).toBe(false);
  }
});
it("accepts a separated SAT patch inside configured tolerance without changing rest separation", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.01 }),
    a = w.createBody({ type: "static", shape: box2D([0.5, 0.5]) }),
    b = w.createBody({ position: [1.003, 0], shape: box2D([0.5, 0.5]) });
  w.step();
  expect(w.contactCount).toBe(0);
  w.configureSystem("collision", { satTolerance: 0.005, degenerateGeometryTolerance: 1e-9 });
  w.step();
  expect(w.contactCount).toBe(2);
  expect(w.getContacts()[0]).toMatchObject({ a, b, normalImpulse: 0 });
  expect(w.getBody(b).position[0]).toBe(1.003);
});
