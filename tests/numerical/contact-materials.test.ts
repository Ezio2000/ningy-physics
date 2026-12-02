import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld3D,
  box3D,
  sphere,
  circle,
  halfSpace3D,
  halfSpace2D,
  saveWorld,
  openWorld,
  type CollisionHooks,
} from "@ningy/physics";
it("shares a material, resolves local overrides and restores its identity across colliders", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    m = w.createMaterial({ density: 3, dynamicFriction: 0.2 });
  const b = w.createBody({ shape: box3D([1, 1, 1]), collider: { material: m } }),
    c = w.createBody({
      position: [5, 0, 0],
      mass: 2,
      shape: sphere(1),
      collider: { material: m, materialOverride: { dynamicFriction: 0.8 } },
    });
  expect(w.getMassProperties(b).inverseMass).toBeCloseTo(1 / 24);
  expect(w.getMassProperties(c).inverseMass).toBe(0.5);
  m.configure({ dynamicFriction: 0.4, rollingFriction: 0.1 });
  expect(w.getMaterialSettings(b).dynamicFriction).toBe(0.4);
  expect(w.getMaterialSettings(c).dynamicFriction).toBe(0.8);
  expect(w.getMaterialSettings(c).rollingFriction).toBe(0.1);
  const archive = saveWorld(w),
    next = openWorld(archive);
  if (!(next instanceof PhysicsWorld3D)) throw Error("dimension");
  const B = next.resolveBody(b.index, b.generation),
    C = next.resolveBody(c.index, c.generation);
  expect(next.getColliderMaterial(B)).toBe(next.getColliderMaterial(C));
  next.getColliderMaterial(B)!.configure({ rollingFriction: 0.3 });
  expect(next.getMaterialSettings(C).rollingFriction).toBe(0.3);
  expect(m.settings.rollingFriction).toBe(0.1);
  expect(() =>
    w.configureCollider(c, { group: 3, materialOverride: { staticFriction: -1 } }),
  ).toThrow();
  const p = createWorld2D(),
    id = p.createBody({ density: 2, shape: circle(1) });
  expect(p.getMassProperties(id).inverseMass).toBeCloseTo(1 / (2 * Math.PI));
});
it("solves a moving surface and restores loaded contact rows bit for bit", () => {
  const w = createWorld3D({ timeStep: 1 / 120, gravity: [0, -10, 0], sleepingEnabled: false });
  w.createBody({
    type: "static",
    shape: halfSpace3D([0, 1, 0]),
    collider: {
      material: w.createMaterial({
        surfaceVelocity: [2, 0, 0],
        staticFriction: 1,
        dynamicFriction: 0.8,
      }),
    },
  });
  const b = w.createBody({ shape: box3D([0.5, 0.5, 0.5]), position: [0, 0.5, 0], mass: 1 });
  for (let i = 0; i < 120; i++) w.step();
  expect(w.getBody(b).velocity[0]).toBeCloseTo(2, 3);
  const next = openWorld(saveWorld(w));
  for (let i = 0; i < 30; i++) {
    next.step();
    w.step();
  }
  expect(saveWorld(next)).toEqual(saveWorld(w));
});
it("projects static, sliding and directional friction on the contact tangent plane", () => {
  function acceleration(force: number, axis: 0 | 2, directional: boolean) {
    const w = createWorld3D({ timeStep: 1 / 120, gravity: [0, -10, 0], sleepingEnabled: false });
    const mat = w.createMaterial({
      staticFriction: 0.8,
      dynamicFriction: 0.2,
      anisotropicFriction: directional ? [0.1, 1, 1] : [1, 1, 1],
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), collider: { material: mat } });
    const b = w.createBody({
      position: [0, 0.3, 0],
      shape: box3D([1, 0.3, 1]),
      mass: 1,
      collider: { material: mat },
    });
    for (let i = 0; i < 120; i++) {
      w.applyForce(b, axis === 0 ? [force, 0, 0] : [0, 0, force]);
      w.step();
    }
    return w.getBody(b).velocity[axis];
  }
  expect(Math.abs(acceleration(4, 0, false))).toBeLessThan(0.03);
  expect(acceleration(12, 0, false)).toBeCloseTo(10, 0);
  expect(acceleration(4, 0, true)).toBeGreaterThan(2.8);
  expect(Math.abs(acceleration(4, 2, true))).toBeLessThan(0.03);
});
it("dissipates rolling and spinning momentum and compresses a compliant surface under load", () => {
  const w = createWorld3D({ gravity: [0, -10, 0], timeStep: 0.01, sleepingEnabled: false });
  const mat = w.createMaterial({
    rollingFriction: 0.1,
    spinningFriction: 0.2,
    contactStiffness: 2000,
  });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), collider: { material: mat } });
  const b = w.createBody({
    shape: sphere(0.5),
    position: [0, 0.5, 0],
    mass: 2,
    angularVelocity: [0, 8, -2],
    velocity: [1, 0, 0],
    collider: { material: mat },
  });
  for (let i = 0; i < 1800; i++) w.step();
  expect(w.getBody(b).position[1]).toBeCloseTo(0.479, 4);
  expect(Math.hypot(...w.getBody(b).angularVelocity)).toBeLessThan(1e-4);
  expect(Math.abs(w.getBody(b).velocity[0])).toBeLessThan(1e-4);
});
it("applies signed groups, pair filters, custom mixing and modification to discrete and continuous impacts", () => {
  for (const ccdMode of ["discrete", "sweep"] as const) {
    function run(group: number, mask: number, hooks: CollisionHooks = {}) {
      const w = createWorld2D(
        { timeStep: 0.1, gravity: [0, 0], ccdMode },
        { collisionHooks: hooks },
      );
      w.createBody({ type: "static", shape: halfSpace2D([0, 1]), collider: { group, mask } });
      const id = w.createBody({
        shape: circle(0.2),
        position: [0, ccdMode === "sweep" ? 0.35 : 0.2],
        velocity: [0, -4],
        collider: { group, mask },
      });
      w.step();
      return w.getBody(id).velocity[1];
    }
    expect(run(1, 0)).toBeCloseTo(0);
    expect(run(-1, 255)).toBeCloseTo(-4);
    expect(run(1, 0, { pair: () => false })).toBe(-4);
    expect(run(1, 0, { modify: () => false })).toBe(-4);
    expect(run(1, 0, { subshape: () => false })).toBe(-4);
    expect(
      run(1, 0, {
        material: (_a, _b, s) => ({ ...s, restitution: 0.25 }),
        modify: (c) => {
          c.restitution *= 2;
        },
      }),
    ).toBeCloseTo(2, 6);
  }
});
