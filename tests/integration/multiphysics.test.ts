import { expect, it } from "vitest";
import {
  createWorld3D,
  Fluid3D,
  ParticleSystem3D,
  SoftMesh,
  connectParticles,
  halfSpace3D,
  sphere,
} from "@ningy/physics";
it("exchanges equal and opposite impulses with a dynamic rigid body and detaches cleanly", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], timeStep: 0.01 }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const b = w.createBody({ shape: sphere(1), mass: 3 }),
    v = p.create({ position: [1.02, 0, 0], velocity: [-4, 0, 0], mass: 1, radius: 0.05 });
  const remove = connectParticles(w, p, { friction: 0, restitution: 1 });
  w.step();
  expect(w.getBody(b).velocity[0]).toBeCloseTo(-2, 12);
  expect(p.state(v).velocity[0]).toBeCloseTo(2, 12);
  expect(3 * w.getBody(b).velocity[0] + p.state(v).velocity[0]).toBeCloseTo(-4, 12);
  expect(3 * w.getBody(b).position[0] + p.state(v).position[0]).toBeCloseTo(0.98, 12);
  remove();
  const snapshot = p.state(v);
  w.step();
  expect(p.state(v)).toEqual(snapshot);
});
it.each(["sph", "pbf"] as const)("keeps a %s fluid group above a rigid boundary", (method) => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2 }),
    p = new ParticleSystem3D();
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const ids = Array.from({ length: 8 }, (_, i) =>
    p.create({
      position: [(i % 2) * 0.08, 0.3 + 0.08 * Math.floor(i / 4), (Math.floor(i / 2) % 2) * 0.08],
      radius: 0.04,
      mass: 0.5,
    }),
  );
  new Fluid3D(p, { method, smoothingRadius: 0.16, restDensity: 900 });
  connectParticles(w, p);
  for (let n = 0; n < 80; n++) w.step();
  for (const id of ids) {
    const state = p.state(id);
    expect(state.position[1]).toBeGreaterThanOrEqual(0.04 - 1e-9);
    expect(state.velocity.every(Number.isFinite)).toBe(true);
  }
});
it("steps an attached rope on the world's substep clock", () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2 }),
    p = new ParticleSystem3D();
  const rope = SoftMesh.rope(p, { start: [0, 1, 0], end: [0, 0.5, 0], segments: 4 });
  connectParticles(w, p);
  w.step();
  expect(p.state(rope.vertices[4]!).age).toBeCloseTo(1 / 120, 12);
  expect(p.state(rope.vertices[0]!).position).toEqual([0, 1, 0]);
});
