import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld3D } from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import { createCloth, createRope, createSoftBlock } from "@ningy/physics-softbody";

const clock = () => 0;

function groundWorld(): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 20, y: 0.5, z: 20 }) });
  return world;
}

describe("ropes", () => {
  it("swings an inextensible rope down from horizontal without stretching", () => {
    const system = new ParticleSystem3({ gravity: [0, -10, 0], substeps: 20, damping: 1.5 });
    const rope = createRope(system, {
      start: [0, 5, 0],
      end: [4, 5, 0],
      segments: 20,
      mass: 1,
      radius: 0.05,
      pinStart: true,
    });
    let strain = 0;
    for (let k = 0; k < 1200; k++) {
      system.step(1 / 60);
      strain = Math.max(strain, system.distances.maxStrain(system.particles.columns));
    }
    expect(strain).toBeLessThan(0.02);
    const p = system.particles.columns.position;
    const tip = rope.particles[20]!;
    // Hanging straight down from the pin.
    expect(p[tip * 3]).toBeCloseTo(0, 1);
    expect(p[tip * 3 + 1]).toBeCloseTo(1, 1);
  });

  it("resists bending only with bend links", () => {
    const sag = (bendCompliance?: number) => {
      const system = new ParticleSystem3({ gravity: [0, -10, 0], substeps: 20, damping: 2 });
      const rope = createRope(system, {
        start: [0, 0, 0],
        end: [1, 0, 0],
        segments: 10,
        mass: 0.1,
        radius: 0.02,
        ...(bendCompliance === undefined ? {} : { bendCompliance }),
      });
      // Clamp the first two particles: a cantilever.
      system.particles.setMass(rope.particles[0]!, Infinity);
      system.particles.setMass(rope.particles[1]!, Infinity);
      for (let k = 0; k < 300; k++) system.step(1 / 60);
      return -system.particles.columns.position[rope.particles[10]! * 3 + 1]!;
    };
    expect(sag(1e-6)).toBeLessThan(sag());
  });
});

describe("cloth", () => {
  it("hangs from two corners with little stretch and drapes over a sphere", () => {
    const world = groundWorld();
    const ball = world.createBody({ type: "static", position: [0, 1, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.6) });
    const system = new ParticleSystem3({ substeps: 15, damping: 0.5 }).attach(world);
    const hanging = createCloth(system, {
      origin: [3, 3, 0],
      edgeU: [2, 0, 0],
      edgeV: [0, 0, 2],
      resolutionU: 12,
      resolutionV: 12,
      mass: 0.5,
      radius: 0.04,
      pinned: [
        [0, 0],
        [11, 0],
      ],
    });
    const draped = createCloth(system, {
      origin: [-1, 2, -1],
      edgeU: [2, 0, 0],
      edgeV: [0, 0, 2],
      resolutionU: 14,
      resolutionV: 14,
      mass: 0.5,
      radius: 0.04,
      bendCompliance: 1e-3,
    });
    for (let k = 0; k < 240; k++) world.simulate();
    expect(system.distances.maxStrain(system.particles.columns)).toBeLessThan(0.05);
    const p = system.particles.columns.position;
    // The free hanging edge fell below the pins.
    expect(p[hanging.particles[12 * 11 + 5]! * 3 + 1]).toBeLessThan(2);
    // Draped cloth: nothing inside the sphere, the centre rests on its top.
    for (const i of draped.particles) {
      const d = Math.hypot(p[i * 3]!, p[i * 3 + 1]! - 1, p[i * 3 + 2]!);
      expect(d).toBeGreaterThan(0.6 + 0.04 - 0.01);
    }
    // The sphere supports it: particles touch its upper half.
    const touching = draped.particles.filter((i) => {
      const d = Math.hypot(p[i * 3]!, p[i * 3 + 1]! - 1, p[i * 3 + 2]!);
      return p[i * 3 + 1]! > 1.3 && Math.abs(d - 0.64) < 0.02;
    });
    expect(touching.length).toBeGreaterThan(5);
    for (const i of draped.particles) expect(p[i * 3 + 1]).toBeGreaterThan(0.04 - 0.01);
  });

  it("validates descriptors", () => {
    const system = new ParticleSystem3();
    expect(() =>
      createCloth(system, {
        origin: [0, 0, 0],
        edgeU: [1, 0, 0],
        edgeV: [0, 1, 0],
        resolutionU: 1,
        resolutionV: 4,
        mass: 1,
        radius: 0.01,
      }),
    ).toThrow(ValidationError);
    expect(() =>
      createRope(system, { start: [0, 0, 0], end: [1, 0, 0], segments: 0, mass: 1, radius: 0.1 }),
    ).toThrow(ValidationError);
  });
});

describe("soft blocks", () => {
  const drop = (edgeCompliance: number, volumeCompliance: number) => {
    const world = groundWorld();
    const system = new ParticleSystem3({
      substeps: 20,
      damping: 1,
      particleCollision: false,
    }).attach(world);
    const block = createSoftBlock(system, {
      center: [0, 1.5, 0],
      halfExtents: [0.5, 0.5, 0.5],
      resolution: [3, 3, 3],
      mass: 10,
      radius: 0.02,
      edgeCompliance,
      volumeCompliance,
    });
    for (let k = 0; k < 300; k++) world.simulate();
    const p = system.particles.columns.position;
    let top = -Infinity;
    let bottom = Infinity;
    for (const i of block.particles) {
      top = Math.max(top, p[i * 3 + 1]!);
      bottom = Math.min(bottom, p[i * 3 + 1]!);
    }
    return { system, height: top - bottom, bottom };
  };

  it("keeps its volume when incompressible and lands on the ground", () => {
    const { system, bottom } = drop(1e-4, 0);
    const { current, rest } = system.volumes.volumes(system.particles.columns);
    // The tetrahedra tile the 1 m³ block with one orientation.
    expect(rest).toBeCloseTo(1, 12);
    expect(Math.abs(current / rest - 1)).toBeLessThan(0.02);
    expect(bottom).toBeGreaterThan(0.02 - 0.005);
    expect(bottom).toBeLessThan(0.05);
  });

  it("orients the tetrahedra of mirrored cells like the others", () => {
    const system = new ParticleSystem3();
    createSoftBlock(system, {
      center: [0, 0, 0],
      halfExtents: [1, 1, 1],
      resolution: [2, 1, 1],
      mass: 1,
      radius: 0.01,
    });
    const { current, rest } = system.volumes.volumes(system.particles.columns);
    expect(rest).toBeCloseTo(8, 12);
    expect(current).toBeCloseTo(8, 12);
  });

  it("sags more the softer it is", () => {
    const stiff = drop(0, 0).height;
    const soft = drop(5e-3, 0).height;
    expect(stiff).toBeGreaterThan(0.97);
    expect(soft).toBeLessThan(stiff);
  });
});
