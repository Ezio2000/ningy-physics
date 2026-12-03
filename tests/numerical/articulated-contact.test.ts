import { expect, it } from "vitest";
import {
  Articulation,
  MassProperties3D,
  createWorld3D,
  connectArticulation,
  createRagdoll,
  halfSpace3D,
  sphere,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
  connectedArticulation,
  box3D,
} from "@ningy/physics";
import { Symmetric3, Transform3D, Vector3 } from "@ningy/physics-math";
it("matches the analytic two-mass elastic impact when one body is a floating articulation", () => {
  const w = createWorld3D({ timeStep: 0.01, gravity: [0, 0, 0], sleepingEnabled: false }),
    shape = sphere(0.5),
    rig = new Articulation([
      {
        name: "payload",
        parent: -1,
        joint: { kind: "free" },
        properties: MassProperties3D.sphere(0.5, 1),
        collider: { shape, friction: 0, restitution: 1 },
      },
    ]);
  rig.positions[0] = -1.015;
  rig.velocities[3] = 2;
  const body = w.createBody({ shape, mass: 3, collider: { friction: 0, restitution: 1 } });
  connectArticulation(w, "tree", rig);
  w.step();
  const va = rig.velocities[3]!,
    vb = w.getBody(body).velocity[0];
  expect(va).toBeCloseTo(-1, 12);
  expect(vb).toBeCloseTo(1, 12);
  expect(va + 3 * vb).toBeCloseTo(2, 12);
  expect((va * va + 3 * vb * vb) / 2).toBeCloseTo(2, 12);
});
it("uses the joint-space point mass and keeps split corrections out of velocity", () => {
  const properties = MassProperties3D.sphere(0.5, 2),
    rig = new Articulation([
      { name: "arm", parent: -1, joint: { kind: "revolute", axis: [0, 0, 1] }, properties },
    ]);
  const point = rig.createPointResponse(0, [1, 0, 0]),
    k = 1 / properties.inertia[2];
  expect(point.inverseMassAlong([0, 1, 0])).toBeCloseTo(k, 12);
  expect(point.inverseMassAlong([1, 0, 0])).toBe(0);
  point.applyImpulse([0, 2, 0]);
  expect(point.getVelocity()[1]).toBeCloseTo(2 * k, 12);
  point.applyPositionImpulse([0, 0.01, 0]);
  expect(rig.positions[0]).toBeCloseTo(0.01 * k, 12);
  expect(rig.velocities[0]).toBeCloseTo(2 * k, 12);
});
it("matches the rigid point mobility tensor to actual point impulses with translation and rotation locks", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    id = w.createBody({
      shape: box3D([0.4, 0.8, 1]),
      mass: 4,
      linearLock: 1,
      angularLock: 2,
      orientation: [0, 0, Math.sin(0.3), Math.cos(0.3)],
    });
  const p = [0.3, 0.6, -0.2] as const,
    j = [-0.7, 0.8, 0.3] as const,
    dv = Symmetric3.apply(w.inverseMassAtPoint(id, p), j);
  w.applyImpulse(id, j, p);
  const got = w.velocityAtPoint(id, p);
  for (let i = 0; i < 3; i++) expect(got[i]).toBeCloseTo(dv[i]!, 12);
});
it("lets link masks and rigid sensors pass, and rests a serialized floating skeleton against the ground", () => {
  const w = createWorld3D({ frequency: 120 }),
    rig = createRagdoll();
  rig.positions[1] = rig.positions[1]! + 0.4;
  const ground = w.createBody({ shape: halfSpace3D([0, 1, 0]), type: "static" });
  w.createBody({
    position: [0, 1.5, 0],
    type: "static",
    shape: halfSpace3D([0, 1, 0]),
    collider: { sensor: true },
  });
  connectArticulation(w, "skeleton", rig);
  let hits = 0;
  for (let t = 0; t < 180; t++) {
    w.step();
    if (t < 60) continue;
    const poses = rig.forwardKinematics();
    for (const c of rig.colliders) {
      const h = w.queries.shapeDistance(
        c.shape,
        Transform3D.compose(poses[c.link]!, c.frame),
        0.003,
        { sensors: "exclude" },
      );
      if (h) {
        hits++;
        expect(h.body).toBe(ground);
        expect(h.separation).toBeGreaterThan(-0.014);
      }
    }
  }
  expect(hits).toBeGreaterThan(80);
  const copy = openWorld(saveWorld(w));
  if (!(copy instanceof PhysicsWorld3D)) throw Error("dimension");
  for (let t = 0; t < 45; t++) {
    copy.step();
    w.step();
  }
  expect(connectedArticulation(copy, "skeleton").captureState()).toEqual(rig.captureState());
  const filtered = new Articulation([
    {
      name: "filtered",
      parent: -1,
      joint: { kind: "free" },
      properties: MassProperties3D.sphere(0.1, 1),
      collider: { shape: sphere(0.1), mask: 0 },
    },
  ]);
  connectArticulation(w, "filtered", filtered);
  w.step();
  expect(Vector3.dot(filtered.pose(0).position, [0, 1, 0])).toBeLessThan(0);
});
