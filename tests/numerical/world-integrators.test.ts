import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  ForceFieldRegistry,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
  type MotionIntegrator,
} from "@ningy/physics";
it("integrates constant acceleration through the five public world strategies", () => {
  for (const [integrator, expected] of [
    ["explicit-euler", 5.5],
    ["semi-implicit-euler", 4.5],
    ["velocity-verlet", 5],
    ["verlet", 5],
    ["rk4", 5],
  ] as const) {
    const w = createWorld2D({ timeStep: 0.1, gravity: [0, -10], integrator }),
      b = w.createBody({ position: [0, 10] });
    for (let i = 0; i < 10; i++) w.step();
    expect(w.getBody(b).position[1]).toBeCloseTo(expected, 11);
    expect(w.getBody(b).velocity[1]).toBeCloseTo(-10, 11);
  }
});
function harmonic() {
  const registry = new ForceFieldRegistry();
  registry.register("oscillator", (state) => {
    if (typeof state !== "number") throw new TypeError("spring strength");
    return {
      accumulate(s, out) {
        out[0] = out[0]! - state * s.position[0]!;
      },
      capture: () => state,
    };
  });
  return registry;
}
it("evaluates spatially varying custom forces at all four RK stages and restores a named factory", () => {
  const fields = harmonic(),
    error = (steps: number) => {
      const w = createWorld3D(
          { timeStep: 1 / steps, integrator: "rk4", gravity: [0, 0, 0] },
          { fieldRegistry: fields },
        ),
        b = w.createBody({ position: [1, 0, 0] });
      w.forceFields.setCustom("spring", "oscillator", 1);
      for (let i = 0; i < steps; i++) w.step();
      const s = w.getBody(b);
      return Math.hypot(s.position[0] - Math.cos(1), s.velocity[0] + Math.sin(1));
    };
  expect(error(8) / error(16)).toBeGreaterThan(15.9);
  const w = createWorld3D(
      { timeStep: 0.02, integrator: "verlet", gravity: [0, 0, 0] },
      { fieldRegistry: fields },
    ),
    id = w.createBody({ position: [1, 0, 0] });
  w.forceFields.setCustom("spring", "oscillator", 2);
  for (let i = 0; i < 50; i++) w.step();
  w.applyImpulse(id, [0.2, 0.3, 0]);
  const archive = saveWorld(w);
  expect(() => openWorld(archive)).toThrow(/factory/);
  const other = openWorld(archive, { algorithms3D: { fieldRegistry: fields } });
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  for (let i = 0; i < 60; i++) {
    w.step();
    other.step();
  }
  expect(saveWorld(other)).toEqual(saveWorld(w));
});
it("composes gravity, directional, radial, drag, wind, buoyancy and vortex fields with their intended units", () => {
  const w = createWorld3D({ timeStep: 0.01, gravity: [0, 0, 0] }),
    id = w.createBody({ position: [1, -0.5, 0], mass: 2, gravityFactor: 0.5, velocity: [2, 0, 0] });
  w.forceFields.set("gravity", { kind: "uniform-gravity", acceleration: [0, -2, 0] });
  w.forceFields.set("pull", {
    kind: "point-gravity",
    center: [0, -0.5, 0],
    gravitationalParameter: 2,
  });
  w.forceFields.set("jet", { kind: "directional", force: [0, 0, 4] });
  w.forceFields.set("expand", { kind: "radial", center: [0, -0.5, 0], radius: 2, force: 4 });
  w.forceFields.set("swirl", {
    kind: "vortex",
    center: [0, -0.5, 0],
    axis: [0, 1, 0],
    strength: 2,
    radius: 2,
  });
  w.forceFields.set("air", { kind: "wind", velocity: [4, 0, 0], coefficient: 1 });
  w.forceFields.set("drag", { kind: "drag", linear: 1, quadratic: 0.5 });
  w.forceFields.set("water", {
    kind: "buoyancy",
    normal: [0, 1, 0],
    offset: 0,
    density: 2,
    volume: 1,
    depth: 1,
    acceleration: [0, -10, 0],
  });
  w.step();
  expect(w.getBody(id).velocity).toEqual([2, 0.04, 0.01].map((v) => expect.closeTo(v, 12)));
  const before = w.getBody(id).velocity;
  expect(
    w.applyRadialImpulse([0, w.getBody(id).position[1], w.getBody(id).position[2]], 2, 4),
  ).toBe(1);
  expect(w.getBody(id).velocity[0]).toBeGreaterThan(before[0]);
});
it("validates custom methods before motion and permits switching back after a missing strategy", () => {
  const w = createWorld2D({ gravity: [0, 0], integrator: "custom" });
  const id = w.createBody({ velocity: [2, 0] });
  expect(() => w.step()).toThrow(/custom/);
  w.configure({ integrator: "explicit-euler" });
  w.step();
  expect(w.getBody(id).position[0]).toBeCloseTo(2 / 60);
  const method: MotionIntegrator = {
    name: "explicit",
    advance(t, h, start, derivative, end) {
      const delta = new Float64Array(6);
      derivative(t, start, delta);
      for (let i = 0; i < 6; i++) end[i] = start[i]! + h * delta[i]!;
    },
  };
  const other = createWorld3D(
    { gravity: [0, -10, 0], timeStep: 0.1, integrator: "custom" },
    { integrator: method },
  );
  const b = other.createBody({ velocity: [1, 0, 0] });
  other.step();
  expect(other.getBody(b).position).toEqual([0.1, 0, 0]);
  expect(other.getBody(b).velocity).toEqual([1, -1, 0]);
});
