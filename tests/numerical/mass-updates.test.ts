import { it, expect } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld3D,
  box2D,
  box3D,
  circle,
  sphere,
  openWorld,
  saveWorld,
} from "@ningy/physics";
it("shifts a planar COM while preserving collider geometry, point velocity and joint anchors", () => {
  const w = createWorld2D({ gravity: [0, 0] }),
    a = w.createBody({ shape: box2D([1, 0.5]), mass: 2, angle: Math.PI / 2, angularVelocity: 2 }),
    b = w.createBody({ type: "static", position: [2, 0] });
  w.createJoint({ kind: "revolute", bodyA: a, bodyB: b, anchorA: [1, 0], anchorB: [0, 0] });
  const initial = w.inspectJoints()[0]!.frameA.position,
    point = [0, 0.5] as const,
    v = w.velocityAtPoint(a, point),
    i = w.getMassDistribution(a).inertia;
  w.configureBody(a, { centerOfMass: [0.4, 0], mass: 4 });
  const m = w.getMassDistribution(a);
  expect(m.mass).toBe(4);
  expect(m.inertia).toBeCloseTo(2 * i + 4 * 0.4 ** 2, 10);
  expect(w.getBody(a).position[1]).toBeCloseTo(0.4);
  expect(w.velocityAtPoint(a, point)[0]).toBeCloseTo(v[0], 10);
  expect(w.inspectColliders()[0]!.pose.position[1]).toBeCloseTo(0, 10);
  expect(w.inspectJoints()[0]!.frameA.position[1]).toBeCloseTo(initial[1], 10);
  w.configureBody(a, { mass: 2, centerOfMass: [0, 0] });
  expect(w.getMassDistribution(a).inertia).toBeCloseTo(i, 10);
});
it("honors authored centers at creation and can replace all six inertia components atomically", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    b = w.createBody({
      position: [4, 0, 0],
      mass: 2,
      shape: sphere(0.5),
      centerOfMass: [0.2, 0, 0],
    });
  const hit = w.queries.raycast([0, 0, 0], [1, 0, 0], 8);
  expect(hit?.distance).toBeCloseTo(3.3, 6);
  const before = w.getMassDistribution(b);
  expect(() =>
    w.configureBody(b, { mass: 3, linearDamping: 0.7, inertia: [1, 1, 6, 0, 0, 0] }),
  ).toThrow();
  expect(w.getMassDistribution(b)).toEqual(before);
  expect(w.getBodyParameters(b).linearDamping).toBe(0);
  const tensor = [2, 3, 3, 0.3, -0.25, 0.2] as const;
  w.configureBody(b, { density: 6 / Math.PI, inertia: tensor, centerOfMass: [0, 0, 0] });
  expect(w.getMassDistribution(b).mass).toBeCloseTo(1, 10);
  w.getMassDistribution(b).inertia.forEach((v, i) => expect(v).toBeCloseTo(tensor[i]!, 10));
  expect(w.queries.raycast([0, 0, 0], [1, 0, 0], 8)?.distance).toBeCloseTo(3.3, 6);
});
it("updates material-driven mass before integration and remembers explicit mass ownership across archives", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.1 }),
    m = w.createMaterial({ density: 2 }),
    a = w.createBody({ shape: box3D([0.5, 0.5, 0.5]), collider: { material: m } }),
    b = w.createBody({
      shape: sphere(0.4),
      position: [3, 0, 0],
      mass: 3,
      collider: { material: m },
    });
  m.configure({ density: 4 });
  w.applyForce(a, [8, 0, 0]);
  w.step();
  expect(w.getBody(a).velocity[0]).toBeCloseTo(0.2, 10);
  expect(w.getMassDistribution(a).mass).toBe(4);
  expect(w.getMassDistribution(b).mass).toBe(3);
  const next = openWorld(saveWorld(w));
  if (!(next instanceof PhysicsWorld3D)) throw Error("dimension");
  const A = next.bodyAt(a.index);
  next.getColliderMaterial(A)!.configure({ density: 6 });
  next.step();
  expect(next.getMassDistribution(A).mass).toBe(6);
  next.configureBody(A, { mass: 7 });
  next.getColliderMaterial(A)!.configure({ density: 8 });
  next.step();
  expect(next.getMassDistribution(A).mass).toBe(7);
  next.useMaterialDensity(A);
  expect(next.getMassDistribution(A).mass).toBe(8);
  const p = createWorld2D();
  const disc = p.createBody({ shape: circle(1) });
  p.configureBody(disc, { density: 3 });
  expect(p.getMassDistribution(disc).mass).toBeCloseTo(3 * Math.PI, 10);
});
