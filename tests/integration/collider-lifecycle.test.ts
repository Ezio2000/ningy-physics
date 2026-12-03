import { it, expect } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  circle,
  sphere,
  halfSpace2D,
  box3D,
  convexHull2D,
  PhysicsWorld3D,
  saveWorld,
  openWorld,
  sampleWorld,
} from "@ningy/physics";

it("attaches a planar surface around the old local origin and preserves point velocities when the mass center moves", () => {
  const w = createWorld2D({ gravity: [0, 0] }),
    b = w.createBody({ position: [1, 2], angularVelocity: 2, mass: 3 });
  const poly = convexHull2D([
    [0, 0],
    [3, 0],
    [0, 3],
  ]);
  w.createCollider(b, poly);
  expect(w.hasCollider(b)).toBe(true);
  expect(w.getBody(b).position).toEqual([2, 3]);
  expect(w.getBody(b).velocity).toEqual([-2, 2]);
  expect(w.getMassDistribution(b).mass).toBe(3);
  expect(() => w.createCollider(b, circle(1))).toThrow(/already/);
  const before = w.getBody(b);
  w.destroyCollider(b);
  expect(w.hasBody(b)).toBe(true);
  expect(w.getBody(b)).toEqual(before);
  expect(w.raycast([-10, 2.5], [1, 0])).toBeUndefined();
  expect(() => w.createCollider(b, halfSpace2D([0, 1]))).toThrow(/static/);
  expect(w.colliderCount).toBe(0);
  w.createCollider(b, circle(1));
  expect(w.raycast([-10, 3], [1, 0])?.body).toBe(b);
  w.destroyBody(b);
  expect(w.hasCollider(b)).toBe(false);
});
it("applies shared material density, swaps collider rows and keeps attached geometry in a restored world", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    first = w.createBody({ position: [8, 0, 0] }),
    second = w.createBody({ position: [0, 0, 0], mass: 5 });
  w.createCollider(first, box3D([1, 1, 1]), { material: w.createMaterial({ density: 3 }) });
  expect(w.getMassDistribution(first).mass).toBe(24);
  expect(() => w.createCollider(second, sphere(1), { layer: -1 })).toThrow();
  expect(w.colliderCount).toBe(1);
  w.createCollider(second, sphere(1));
  w.destroyCollider(first);
  expect(w.getMassDistribution(first).mass).toBe(24);
  const c = openWorld(saveWorld(w));
  if (!(c instanceof PhysicsWorld3D)) throw Error("dimension");
  expect(c.colliderCount).toBe(1);
  expect(c.raycast([-3, 0, 0], [1, 0, 0])?.body.index).toBe(second.index);
  expect(c.getMassDistribution(c.bodyAt(second.index)).mass).toBe(5);
});
it("counts non-sensor contacts and joints as logical constraints", () => {
  const w = createWorld2D({ gravity: [0, 0] }),
    a = w.createBody({ type: "static", shape: halfSpace2D([0, 1]) }),
    b = w.createBody({ position: [0, 0.9], shape: circle(1) });
  const trigger = w.createBody({
    type: "static",
    position: [1, 0.9],
    shape: circle(1),
    collider: { sensor: true },
  });
  w.createDistanceJoint({ bodyA: a, bodyB: b });
  w.step();
  const s = sampleWorld(w);
  expect(s.contacts).toBeGreaterThan(1);
  expect(s.constraints).toBe(2);
  w.destroyCollider(trigger);
  expect(w.hasBody(trigger)).toBe(true);
});
