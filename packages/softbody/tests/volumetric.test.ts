import { expect, it } from "vitest";
import { TetrahedralBody, elasticTetrahedron, type TetPoints } from "@ningy/physics-softbody";
import { ParticleSystem3D } from "@ningy/physics-particles";
import { Vector3, axisAngle, Transform3D } from "@ningy/physics-math";
const unit: TetPoints = [
  [0, 0, 0],
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
const cell = [0, 1, 2, 3] as const;
it("computes the negative energy gradient, with zero net force and torque under arbitrary strain", () => {
  const x: TetPoints = [
      [0.1, 0, 0],
      [1.25, 0.2, 0.1],
      [0.1, 0.7, 0],
      [0.2, 0.1, 1.1],
    ],
    e = elasticTetrahedron(unit, x, 1700, 0.32),
    h = 1e-6;
  let force: Vector3 = [0, 0, 0],
    torque: Vector3 = [0, 0, 0];
  for (let i = 0; i < 4; i++) {
    force = Vector3.add(force, e.forces[i]!);
    torque = Vector3.add(torque, Vector3.cross(x[i]!, e.forces[i]!));
    for (let j = 0; j < 3; j++) {
      const p = x.map((q) => [...q]),
        m = x.map((q) => [...q]);
      p[i]![j] = p[i]![j]! + h;
      m[i]![j] = m[i]![j]! - h;
      const gradient =
        (elasticTetrahedron(unit, p as unknown as TetPoints, 1700, 0.32).energy -
          elasticTetrahedron(unit, m as unknown as TetPoints, 1700, 0.32).energy) /
        (2 * h);
      expect(gradient).toBeCloseTo(-e.forces[i]![j]!, 6);
    }
  }
  expect(Vector3.length(force)).toBeLessThan(1e-12);
  expect(Vector3.length(torque)).toBeLessThan(1e-10);
  const moved = unit.map((v) =>
    Transform3D.point(
      { position: [10, 2, -3], orientation: axisAngle([1, 0.3, 3], Math.PI - 0.11) },
      v,
    ),
  ) as unknown as TetPoints;
  const rigid = elasticTetrahedron(unit, moved, 1700, 0.32);
  expect(rigid.energy).toBeLessThan(1e-22);
  expect(Math.max(...rigid.forces.flat().map(Math.abs))).toBeLessThan(1e-10);
});
it("restores a loaded tetrahedron under five constitutive models and respects pinned particles", () => {
  for (const method of ["fem", "mass-spring", "xpbd", "pbd", "shape-matching"] as const) {
    const p = new ParticleSystem3D({ gravity: [0, 0, 0], damping: 4 }),
      body = TetrahedralBody.create(p, {
        vertices: unit,
        cells: [cell],
        pinned: [0, 1, 2],
        density: 50,
        settings: { method },
      });
    expect(body.volume()).toBeCloseTo(1 / 6, 15);
    p.data.fields.z[3] = 1.2;
    const before = body.elasticEnergy();
    for (let i = 0; i < 480; i++) p.step(1 / 480);
    expect(body.elasticEnergy()).toBeLessThan(before * 0.03);
    expect(Math.abs(body.volume() - 1 / 6)).toBeLessThan(0.005);
    for (let i = 0; i < 3; i++) expect(p.state(body.vertices[i]!).position).toEqual(unit[i]);
  }
});
it("creeps only above yield, preserves plastic volume, exposes fractured boundaries and removes stale vertices", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    body = TetrahedralBody.create(p, {
      vertices: unit,
      cells: [cell],
      pinned: [0, 1, 2, 3],
      settings: { method: "fem", plasticRate: 20, yieldStrain: 0.03 },
    });
  p.data.fields.x[1] = 1.3;
  p.data.fields.y[2] = 1 / 1.3;
  const hold = body.elasticEnergy();
  for (let i = 0; i < 120; i++) p.step(1 / 240);
  expect(body.elasticEnergy()).toBeLessThan(hold * 0.03);
  const q = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    b = TetrahedralBody.create(q, {
      vertices: [...unit, [0, 0, -1]],
      cells: [cell, [0, 2, 1, 4]],
      settings: { method: "fem", fractureEnabled: true, fractureStrain: 0.3 },
    });
  expect(b.surface.length).toBe(6);
  q.data.fields.z[3] = 2;
  q.step(0.001);
  expect(b.liveElements).toBe(1);
  expect(b.surface.length).toBe(4);
  q.destroy(b.vertices[4]!);
  expect(b.liveElements).toBe(0);
});
it("couples a fluid-sized sample to a face interior and conserves total linear momentum", () => {
  const solid = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    b = TetrahedralBody.create(solid, { vertices: unit, cells: [cell], density: 24 }),
    other = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const drop = other.create({
    position: [0.3, 0.3, -0.02],
    velocity: [0, 0, 1],
    mass: 0.7,
    radius: 0.05,
  });
  expect(b.couple(other, { restitution: 0.4, friction: 0 })).toBe(1);
  const f = solid.data.fields;
  const momentum = [0, 1, 2].map((_, k) => {
    const v = k === 0 ? f.vx : k === 1 ? f.vy : f.vz;
    let sum = 0.7 * other.state(drop).velocity[k]!;
    for (let i = 0; i < solid.size; i++) sum += f.mass[i]! * v[i]!;
    return sum;
  });
  expect(momentum).toEqual([0, 0, 0.7].map((x) => expect.closeTo(x, 13)));
  expect(other.state(drop).velocity[2]).toBeLessThan(0.7);
});
it("projects non-neighbor contacts between folded disconnected regions of one volume mesh", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    v: Vector3[] = [
      ...unit,
      [0.25, 0.25, -0.01],
      [0.35, 0.25, -0.15],
      [0.25, 0.4, -0.15],
      [0.25, 0.25, -0.25],
    ];
  const b = TetrahedralBody.create(p, {
    vertices: v,
    cells: [cell, [4, 5, 6, 7]],
    pinned: [0, 1, 2, 3],
    radius: 0.02,
    settings: { method: "fem", youngModulus: 0, selfCollision: true, collisionThickness: 0.025 },
  });
  p.step(0.001);
  expect(p.state(b.vertices[4]!).position[2]).toBeLessThan(-0.04);
});
it("rejects degenerate or duplicate cells before acquiring particles", () => {
  const p = new ParticleSystem3D();
  expect(() => TetrahedralBody.create(p, { vertices: unit, cells: [cell, cell] })).toThrow();
  expect(() => TetrahedralBody.create(p, { vertices: unit, cells: [[0, 1, 2, 2]] })).toThrow();
  expect(p.size).toBe(0);
});
