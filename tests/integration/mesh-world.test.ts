import { expect, it } from "vitest";
import {
  TriangleMesh,
  HeightField,
  CompoundGeometry3D,
  box3D,
  sphere,
  createWorld3D,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
  decodeGeometryAssets,
  encodeGeometryAssets,
  ParticleSystem3D,
  connectParticles,
  CapsuleCharacter,
} from "@ningy/physics";
import { axisAngle, type Vector3 } from "@ningy/physics-math";
const mesh = () =>
  new TriangleMesh(
    [
      [0, 0, 0],
      [6, 0, 0],
      [0, 0, 6],
      [6, 0, 6],
    ],
    [0, 2, 3, 0, 3, 1],
  );
const frame = (x: number, y: number, z: number) => ({
  position: [x, y, z] as Vector3,
  orientation: [0, 0, 0, 1] as const,
});
it("solves mesh and heightfield contacts, traces exact surface rays, and replays a shared-edge manifold", () => {
  for (const shape of [mesh(), new HeightField(3, 3, new Float64Array(9), [3, 3])]) {
    const w = createWorld3D({ timeStep: 1 / 120, solver: { blockSolving: true } });
    const floor = w.createBody({ type: "static", shape }),
      ball = w.createBody({ shape: sphere(0.5), position: [2, 2, 2] });
    for (let i = 0; i < 360; i++) w.step();
    expect(w.getBody(ball).position[1]).toBeCloseTo(0.5, 2);
    expect(new Set(w.getContacts().map((c) => c.subshapeA)).size).toBe(2);
    const hit = w.queries.raycast([2.1, 5, 1], [0, -1, 0], Infinity, { exclude: ball });
    expect(hit?.normal).toEqual([0, 1, 0]);
    expect(hit?.distance).toBeCloseTo(5, 12);
    expect(hit?.body).toBe(floor);
    const second = openWorld(saveWorld(w));
    if (!(second instanceof PhysicsWorld3D)) throw new Error("dimension");
    for (let i = 0; i < 20; i++) {
      w.step();
      second.step();
    }
    expect(saveWorld(second)).toEqual(saveWorld(w));
  }
});
it("retains nested leaf ids, independent masks and every ray hit inside one compound", () => {
  const asset = new CompoundGeometry3D([
      { shape: sphere(0.5), transform: frame(1, 0, 0), layer: 2 },
      { shape: sphere(0.5), transform: frame(3, 0, 0), layer: 4 },
    ]),
    w = createWorld3D();
  const id = w.createBody({ shape: asset, type: "static", collider: { layer: 0xffffffff } });
  const hits = w.queries.raycast([0, 0, 0], [1, 0, 0], 6, {}, "all");
  expect(hits.map((h) => [h.body, h.subshape, h.distance])).toEqual([
    [id, 0, 0.5],
    [id, 1, 2.5],
  ]);
  expect(w.queries.raycast([0, 0, 0], [1, 0, 0], 6, { mask: 4 })?.subshape).toBe(1);
  expect(
    w.queries.shapeCast(sphere(0.1), frame(0, 0, 0), [6, 0, 0], {
      acceptSubshape: (_b, i) => i === 1,
    })?.distance,
  ).toBeCloseTo(2.4, 10);
  expect(w.queries.aabb([2.8, -0.1, -0.1], [3.1, 0.1, 0.1], { mask: 2 })).toEqual([]);
  const geom = mesh(),
    group = new CompoundGeometry3D([{ shape: geom }, { shape: geom, transform: frame(7, 0, 0) }]),
    saved = encodeGeometryAssets([geom, group, geom]),
    reloaded = decodeGeometryAssets(saved.assets);
  expect(saved.assets.length).toBe(2);
  const recovered = reloaded[saved.roots[1]!]!;
  if (recovered.kind !== "compound") throw new Error("compound");
  expect(recovered.leaves[0]?.shape).toBe(recovered.leaves[1]?.shape);
});
it("resolves continuous flight through thin terrain and an off-center rotating compound", () => {
  for (const moving of [sphere(0.25), box3D([0.3, 0.2, 0.4])]) {
    const w = createWorld3D({
      timeStep: 0.1,
      gravity: [0, 0, 0],
      ccdMode: "sweep",
      solver: { blockSolving: true },
    });
    w.createBody({ type: "static", shape: mesh() });
    const id = w.createBody({
      shape: moving,
      position: [1.1, 7, 1.4],
      velocity: [0, -150, 0],
      collider: { restitution: 1 },
    });
    w.step();
    expect(w.getBody(id).velocity[1]).toBeCloseTo(150, 6);
    expect(w.getBody(id).position[1]).toBeGreaterThan(8);
    expect(w.ccdClampedTime).toBe(0);
  }
  const w = createWorld3D({ timeStep: 0.1, gravity: [0, 0, 0], ccdMode: "sweep" }),
    tool = new CompoundGeometry3D([
      { shape: sphere(0.15), transform: frame(-2, 0, 0) },
      { shape: sphere(0.15), transform: frame(2, 0, 0) },
    ]);
  w.createBody({ type: "kinematic", shape: tool, angularVelocity: [0, 0, Math.PI * 5] });
  const body = w.createBody({ shape: sphere(0.16), position: [Math.SQRT2, Math.SQRT2, 0] });
  w.step();
  expect(Math.hypot(...w.getBody(body).velocity)).toBeGreaterThan(2);
});
it("honors the masks of both subshapes inside aggregated pairs", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    a = new CompoundGeometry3D([{ shape: sphere(0.5), layer: 2, mask: 4 }]),
    b = new CompoundGeometry3D([{ shape: sphere(0.5), layer: 8, mask: 2 }]);
  w.createBody({ shape: a, collider: { layer: 0xffffffff } });
  w.createBody({ shape: b, position: [0.9, 0, 0], collider: { layer: 0xffffffff } });
  w.step();
  expect(w.getContacts()).toHaveLength(0);
});
it("grounds a capsule on rotated mesh geometry and couples discrete particles to a terrain surface", () => {
  const w = createWorld3D({ timeStep: 1 / 120 });
  w.createBody({ type: "static", shape: mesh(), orientation: axisAngle([0, 0, 1], 0.12) });
  const char = CapsuleCharacter.create(w, "walker", { position: [2, 1.2, 2] });
  for (let i = 0; i < 120; i++) w.step();
  expect(char.ground?.normal[0]).toBeCloseTo(-Math.sin(0.12), 6);
  const v = createWorld3D({ timeStep: 1 / 120 });
  v.createBody({ type: "static", shape: new HeightField(3, 3, new Float64Array(9), [1, 1]) });
  const group = new ParticleSystem3D({ gravity: [0, -9.81, 0] }),
    i = group.create({ position: [0.6, 0.3, 0.8], radius: 0.12 });
  connectParticles(v, group);
  for (let j = 0; j < 100; j++) v.step();
  expect(group.data.fields.y[group.row(i)]).toBeCloseTo(0.12, 5);
});
it("sweeps a sphere into a target separated by many orders of magnitude more than its radius", () => {
  const w = createWorld3D({ timeStep: 1, gravity: [0, 0, 0], ccdMode: "sweep" });
  w.createBody({ type: "static", shape: sphere(0.5), position: [1e8, 0, 0] });
  const ball = w.createBody({ shape: sphere(0.5), velocity: [2e8, 0, 0] });
  w.step();
  expect(w.getBody(ball).position[0]).toBeLessThan(1e8);
});
