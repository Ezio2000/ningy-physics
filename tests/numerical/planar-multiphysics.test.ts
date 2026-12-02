import { it, expect } from "vitest";
import {
  createWorld2D,
  PhysicsWorld2D,
  ParticleSystem2D,
  SoftMesh2D,
  Fluid2D,
  PlanarEmitter,
  planarKernel,
  couplePlanarEdges,
  connectParticles2D,
  connectPlanarBoundary,
  connectedParticles2D,
  ReplayTimeline,
  circle,
  openWorld,
  saveWorld,
  SpatialHash2D,
} from "@ningy/physics";
it("integrates a normalized area kernel and conserves planar momentum in SPH and PBF", () => {
  let sum = 0;
  const h = 0.7,
    n = 4000;
  for (let i = 0; i < n; i++) {
    const r = ((i + 0.5) * h) / n;
    sum += (2 * Math.PI * r * planarKernel(r, h)[0] * h) / n;
  }
  expect(sum).toBeCloseTo(1, 6);
  for (const method of ["sph", "pbf"] as const) {
    const p = new ParticleSystem2D({ gravity: [0, 0] }),
      a = p.create({ position: [-0.1, 0], mass: 1 }),
      b = p.create({ position: [0.1, 0], mass: 2 });
    const fluid = new Fluid2D(p, {
      smoothingRadius: 0.8,
      restDensity: 2,
      pressureStiffness: 4,
      method,
    });
    const before = fluid.densities();
    expect(before[0]).toBeCloseTo(planarKernel(0, 0.8)[0] + 2 * planarKernel(0.2, 0.8)[0], 10);
    p.step(0.005);
    expect(p.state(a).velocity[0]).toBeLessThan(0);
    expect(p.state(a).velocity[0] + 2 * p.state(b).velocity[0]).toBeCloseTo(0, 10);
    expect(fluid.densities()[0]!).toBeLessThan(before[0]!);
  }
});
it("preserves signed mesh area and constrains a hanging rope with native planar arrays", () => {
  const p = new ParticleSystem2D({ gravity: [0, -2], damping: 0.1 });
  const m = SoftMesh2D.sheet(p, {
    positions: [
      [0, 1],
      [1, 1],
      [0, 2],
    ],
    triangles: [[0, 1, 2]],
    fixed: [0],
    iterations: 12,
  });
  p.applyForce(m.vertices[2]!, [20, 10]);
  for (let i = 0; i < 240; i++) p.step(1 / 240);
  const [a, b, c] = m.vertices.map((id) => p.state(id).position) as [
    [number, number],
    [number, number],
    [number, number],
  ];
  expect(((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2).toBeCloseTo(0.5, 4);
  expect(a).toEqual([0, 1]);
  expect("z" in p.data.fields).toBe(false);
  const q = new ParticleSystem2D(),
    rope = SoftMesh2D.rope(q, { start: [0, 1], end: [1, 1], segments: 8, iterations: 24 });
  let minY = 1,
    maxStretch = 0;
  for (let i = 0; i < 240; i++) {
    q.step(1 / 240);
    minY = Math.min(minY, q.state(rope.vertices[8]!).position[1]);
    rope.edges((a, b) => {
      const f = q.data.fields;
      maxStretch = Math.max(
        maxStretch,
        Math.abs(Math.hypot(f.x[a]! - f.x[b]!, f.y[a]! - f.y[b]!) - 0.125),
      );
    });
  }
  expect(q.state(rope.vertices[0]!).position).toEqual([0, 1]);
  expect(minY).toBeLessThan(0.02);
  expect(maxStretch).toBeLessThan(0.0002);
});
it("exchanges impulses with rigid bodies and distributes an edge impact between its two material vertices", () => {
  const world = createWorld2D({ timeStep: 0.01, gravity: [0, 0] }),
    rigid = world.createBody({ mass: 1, shape: circle(1), collider: { restitution: 1 } }),
    p = new ParticleSystem2D({ gravity: [0, 0] });
  const particle = p.create({ mass: 1, radius: 0.1, position: [-1.1, 0], velocity: [5, 0] });
  connectParticles2D(world, p, { name: "grains", restitution: 1 });
  world.step();
  expect(world.getBody(rigid).velocity[0]).toBeCloseTo(5, 7);
  expect(p.state(particle).velocity[0]).toBeCloseTo(0, 7);
  const cloth = new ParticleSystem2D({ gravity: [0, 0] }),
    mesh = SoftMesh2D.sheet(cloth, {
      positions: [
        [-1, 0],
        [1, 0],
        [0, -2],
      ],
      triangles: [[0, 1, 2]],
    }),
    water = new ParticleSystem2D({ gravity: [0, 0] }),
    drop = water.create({ position: [0, 0.05], velocity: [0, -5], radius: 0.1 });
  expect(couplePlanarEdges(mesh, water)).toBe(1);
  expect(water.state(drop).velocity[1]).toBeCloseTo(-5 / 3, 9);
  for (const id of mesh.vertices.slice(0, 2))
    expect(cloth.state(id).velocity[1]).toBeCloseTo(-5 / 3, 9);
});
it("replays emission, fluid, elasticity, contacts and dependent boundaries across group archives", () => {
  const w = createWorld2D({ timeStep: 0.01, gravity: [0, 0] }),
    mesh = new ParticleSystem2D({ gravity: [0, 0] }),
    water = new ParticleSystem2D({ gravity: [0, -1] });
  SoftMesh2D.rope(mesh, { start: [-1, 0], end: [1, 0], segments: 3, fixedEnd: true });
  new PlanarEmitter(water, { origin: [0, 0.15], rate: 50, spread: 0.05, lifetime: 0.5 }, 17);
  new Fluid2D(water, { method: "pbf", restDensity: 10, smoothingRadius: 0.2 });
  connectParticles2D(w, mesh, { name: "mesh" });
  connectParticles2D(w, water, { name: "water" });
  connectPlanarBoundary(w, "surface", "mesh", "water", { thickness: 0.02 });
  for (let i = 0; i < 8; i++) w.step();
  const timeline = new ReplayTimeline(w);
  const replica = openWorld(saveWorld(w));
  expect(timeline.replay(w.stepCount, () => {}).snapshot()).toEqual(w.snapshot());
  if (!(replica instanceof PhysicsWorld2D)) throw Error("dimension");
  for (let i = 0; i < 15; i++) {
    w.step();
    replica.step();
  }
  expect(connectedParticles2D(replica, "water").size).toBe(11);
  expect(saveWorld(replica)).toEqual(saveWorld(w));
});
it("enumerates each planar neighbor once at extreme translated coordinates", () => {
  const p = new ParticleSystem2D();
  for (let i = 0; i < 3; i++) p.create({ position: [1e18, i * 0.1] });
  const grid = new SpatialHash2D();
  grid.rebuild(p.data.fields, 3, 0.3);
  const pairs: string[] = [];
  grid.forEachPair((a, b) => pairs.push(a + "/" + b));
  expect(pairs.sort()).toEqual(["0/1", "0/2", "1/2"]);
});
