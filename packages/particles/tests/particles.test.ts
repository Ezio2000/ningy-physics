import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape, ConvexHullShape, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld3D } from "@ningy/physics-world";
import { ParticleSystem3, SpatialHash3, tetraVolume } from "@ningy/physics-particles";

const clock = () => 0;

describe("XPBD particle system", () => {
  it("integrates free fall like sub-stepped symplectic Euler", () => {
    const system = new ParticleSystem3({ gravity: [0, -10, 0], substeps: 4 });
    const i = system.particles.add({ position: [0, 100, 0], mass: 1, radius: 0.1 });
    for (let k = 0; k < 60; k++) system.step(1 / 60);
    // y_n = y₀ − g·h²·n(n + 1)/2 with h = dt / substeps, n = 240 sub-steps.
    const h = 1 / 240;
    expect(system.particles.columns.position[i * 3 + 1]).toBeCloseTo(
      100 - (10 * h * h * 240 * 241) / 2,
      9,
    );
  });

  it("stretches a compliant link by m·g·α at rest", () => {
    // XPBD compliance α = 1/k: the static extension is m·g·α.
    const alpha = 1e-3;
    const system = new ParticleSystem3({ gravity: [0, -10, 0], substeps: 20, damping: 2 });
    const top = system.particles.add({ position: [0, 0, 0], mass: Infinity, radius: 0.05 });
    const bob = system.particles.add({ position: [0, -1, 0], mass: 2, radius: 0.05 });
    system.distances.add(system.particles.columns, top, bob, alpha);
    for (let k = 0; k < 600; k++) system.step(1 / 60);
    const y = system.particles.columns.position[bob * 3 + 1]!;
    expect(-1 - y).toBeCloseTo(2 * 10 * alpha, 4);
  });

  it("conserves momentum in particle collisions and keeps particles apart", () => {
    const system = new ParticleSystem3({ gravity: [0, 0, 0] });
    const n = 30;
    for (let k = 0; k < n; k++) {
      system.particles.add({
        position: [Math.sin(k) * 0.5, Math.cos(k * 1.3) * 0.5, (k % 5) * 0.1],
        velocity: [Math.cos(k) * 2, Math.sin(k * 0.7), 0],
        mass: 1 + (k % 3),
        radius: 0.1,
      });
    }
    const momentum = () => {
      const p = system.particles.columns;
      const total = [0, 0, 0];
      for (let k = 0; k < n; k++) {
        for (let axis = 0; axis < 3; axis++)
          total[axis]! += p.velocity[k * 3 + axis]! / p.inverseMass[k]!;
      }
      return total;
    };
    const before = momentum();
    for (let k = 0; k < 120; k++) system.step(1 / 60);
    const after = momentum();
    for (let axis = 0; axis < 3; axis++) expect(after[axis]).toBeCloseTo(before[axis]!, 9);
    const p = system.particles.columns.position;
    let closest = Infinity;
    for (let a = 0; a < n; a++) {
      for (let b = a + 1; b < n; b++) {
        closest = Math.min(
          closest,
          Math.hypot(
            p[a * 3]! - p[b * 3]!,
            p[a * 3 + 1]! - p[b * 3 + 1]!,
            p[a * 3 + 2]! - p[b * 3 + 2]!,
          ),
        );
      }
    }
    expect(closest).toBeGreaterThan(0.2 - 1e-3);
  });

  it("finds pairs of particles that approach each other from beyond one particle's travel", () => {
    // Each travels 2/60 ≈ 0.033 m: together they close 0.067 m of the 0.05 m gap.
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 100 });
    const a = system.particles.add({
      position: [-0.025, 0, 0],
      velocity: [2, 0, 0],
      mass: 1,
      radius: 0.005,
    });
    const b = system.particles.add({
      position: [0.025, 0, 0],
      velocity: [-2, 0, 0],
      mass: 1,
      radius: 0.005,
    });
    system.step(1 / 60);
    const x = system.particles.columns.position;
    expect(x[b * 3]! - x[a * 3]!).toBeGreaterThan(0.01 - 1e-6);
  });

  it("rests particles on world colliders and stops sliding by friction", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(ground, { shape: new BoxShape({ x: 10, y: 0.5, z: 10 }), friction: 0.5 });
    const ball = world.createBody({ type: "static", position: [3, 1, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.5) });
    const rock = world.createBody({ type: "static", position: [-3, 0.5, 0] });
    world.createCollider(rock, {
      shape: new ConvexHullShape([
        0.5, 0, 0, -0.5, 0, 0, 0, 0.5, 0, 0, -0.5, 0, 0, 0, 0.5, 0, 0, -0.5,
      ]),
    });
    const system = new ParticleSystem3().attach(world);
    const slider = system.particles.add({
      position: [0, 0.1, 0],
      velocity: [4, 0, 0],
      mass: 1,
      radius: 0.1,
      friction: 0.5,
    });
    const onBall = system.particles.add({ position: [3, 2, 0], mass: 1, radius: 0.1 });
    const onRock = system.particles.add({ position: [-3, 1.5, 0], mass: 1, radius: 0.1 });
    for (let k = 0; k < 180; k++) world.simulate();
    const p = system.particles.columns;
    expect(p.position[slider * 3 + 1]).toBeCloseTo(0.1, 3);
    // Sliding at 4 m/s with μ = 0.5 stops after v²/(2μg) = 1.6 m.
    expect(p.position[slider * 3]).toBeGreaterThan(1.6 * 0.9);
    expect(p.position[slider * 3]).toBeLessThan(1.6 * 1.1);
    expect(Math.abs(p.velocity[slider * 3]!)).toBeLessThan(1e-6);
    // Rests on top of the sphere and of the octahedron's apex.
    expect(p.position[onBall * 3 + 1]).toBeCloseTo(1.6, 2);
    expect(p.position[onRock * 3 + 1]).toBeCloseTo(1.1, 2);
  });

  it("collides with colliders that constraints moved particles into", () => {
    // A rigid link pushes the particle 0.55 m down, away from its anchor,
    // in one sub-step: far beyond its zero-velocity motion margin and into
    // a floor at y = 0 that the step's query box did not reach.
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock, collision: { aabbMargin: 0 } });
    const floor = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(floor, { shape: new BoxShape({ x: 5, y: 0.5, z: 5 }) });
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 1 }).attach(world);
    const anchor = system.particles.add({ position: [0, 1, 0], mass: Infinity, radius: 0.05 });
    const bob = system.particles.add({ position: [0, 0.5, 0], mass: 1, radius: 0.05 });
    system.distances.add(system.particles.columns, anchor, bob, 0, 1.05);
    world.simulate();
    expect(system.particles.columns.position[bob * 3 + 1]).toBeGreaterThanOrEqual(0.05 - 1e-9);
  });

  it("refreshes collider bounds after pushing a body", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const ball = world.createBody({ position: [0, 0, 0] });
    world.createCollider(ball, {
      shape: new SphereShape(0.1),
      density: 1 / ((4 / 3) * Math.PI * 0.001),
    });
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 1 }).attach(world);
    system.particles.add({ position: [-0.25, 0, 0], velocity: [6, 0, 0], mass: 1, radius: 0.1 });
    world.simulate();
    const x = world.getPosition(ball).x;
    expect(x).toBeGreaterThan(0.01);
    // The collider moved with the body: a ray just past its old surface hits it.
    expect(world.raycast([x + 0.09, 0, -1], [0, 0, 1], 2)?.body).toBe(ball);
  });

  it("collides particles that constraints moved together", () => {
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 1 });
    const a = system.particles.add({ position: [0, 0, 0], mass: 1, radius: 0.1 });
    const b = system.particles.add({ position: [1.1, 0, 0], mass: 1, radius: 0.1 });
    system.attachments.attachToPoint(a, [1, 0, 0]);
    system.step(1 / 60);
    const x = system.particles.columns.position;
    expect(x[b * 3]! - x[a * 3]!).toBeGreaterThanOrEqual(0.2 - 1e-9);
  });

  it("separates particles whose centres coincide", () => {
    const system = new ParticleSystem3({ gravity: [0, 0, 0] });
    const a = system.particles.add({ position: [0, 0, 0], mass: 1, radius: 0.1 });
    const b = system.particles.add({ position: [0, 0, 0], mass: 1, radius: 0.1 });
    system.step(1 / 60);
    const p = system.particles.columns.position;
    const gap = Math.hypot(
      p[a * 3]! - p[b * 3]!,
      p[a * 3 + 1]! - p[b * 3 + 1]!,
      p[a * 3 + 2]! - p[b * 3 + 2]!,
    );
    expect(gap).toBeGreaterThanOrEqual(0.2 - 1e-9);
    const v = system.particles.columns.velocity;
    for (let axis = 0; axis < 3; axis++) expect(v[a * 3 + axis]! + v[b * 3 + axis]!).toBe(0);
  });

  it("does not create energy when friction drags a body's end", () => {
    // A particle sliding along the end of a long box: the box's angular
    // term along the tangent is much larger than along the normal.
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const box = world.createBody({ position: [0, 0, 0] });
    world.createCollider(box, {
      shape: new BoxShape({ x: 1, y: 0.1, z: 0.1 }),
      density: 1 / 0.08,
      friction: 1e6,
    });
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 1 }).attach(world);
    const i = system.particles.add({
      position: [1.099, 0, 0],
      velocity: [0, 0, 1],
      mass: 1,
      radius: 0.1,
      friction: 1e6,
    });
    world.simulate();
    const vp = system.particles.columns.velocity[i * 3 + 2]!;
    const vb = world.getLinearVelocity(box).z;
    const wy = world.getAngularVelocity(box).y;
    const inertia = (1 / 12) * (4 + 0.04);
    const energy = 0.5 * vp * vp + 0.5 * vb * vb + 0.5 * inertia * wy * wy;
    expect(energy).toBeLessThanOrEqual(0.5 + 1e-9);
  });

  it("pins particles to points and to moving bodies, and pulls bodies with two-way attachments", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    const carrier = world.createBody({
      type: "kinematic",
      position: [0, 5, 0],
      linearVelocity: [1, 0, 0],
    });
    const system = new ParticleSystem3({ particleCollision: false }).attach(world);
    const fixed = system.particles.add({ position: [2, 3, 0], mass: 1, radius: 0.05 });
    system.attachments.attachToPoint(fixed, [2, 3, 0]);
    const riding = system.particles.add({ position: [0, 4, 0], mass: 1, radius: 0.05 });
    system.attachments.attachToBody(world, riding, carrier, system.particles.columns);
    // A 10 kg box hanging from a pinned particle through a rigid link.
    const anchor = system.particles.add({ position: [5, 5, 0], mass: Infinity, radius: 0.05 });
    const hook = system.particles.add({ position: [5, 4, 0], mass: 0.1, radius: 0.05 });
    system.distances.add(system.particles.columns, anchor, hook);
    const box = world.createBody({ position: [5, 3.75, 0] });
    world.createCollider(box, { shape: new BoxShape({ x: 0.25, y: 0.25, z: 0.25 }), density: 80 });
    system.attachments.attachToBody(world, hook, box, system.particles.columns, { twoWay: true });
    for (let k = 0; k < 240; k++) world.simulate();
    const p = system.particles.columns.position;
    expect(p[fixed * 3 + 1]).toBeCloseTo(3, 6);
    // The carrier moved 4 m; the particle followed 1 m below it.
    expect(p[riding * 3]).toBeCloseTo(4, 2);
    expect(p[riding * 3 + 1]).toBeCloseTo(4, 2);
    // The box hangs instead of falling (it would be ≈ 80 m lower in free fall).
    expect(world.getPosition(box).y).toBeGreaterThan(3.6);
    expect(world.getPosition(box).y).toBeLessThan(3.8);
  });

  it("sweeps particles with fast kinematic colliders at their sub-step pose", () => {
    // A 2 cm plate moving 0.2 m per step would jump over a 10 cm particle if
    // it were only tested at its end-of-step pose.
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const plate = world.createBody({
      type: "kinematic",
      position: [-0.5, 0, 0],
      linearVelocity: [12, 0, 0],
    });
    world.createCollider(plate, { shape: new BoxShape({ x: 0.01, y: 0.5, z: 0.5 }), friction: 0 });
    const system = new ParticleSystem3({ substeps: 8 }).attach(world);
    const i = system.particles.add({ position: [0, 0, 0], mass: 1, radius: 0.05 });
    for (let k = 0; k < 15; k++) world.simulate();
    const p = system.particles.columns;
    // Pushed ahead of the plate (front face + radius) at the plate's speed.
    expect(p.position[i * 3]).toBeGreaterThanOrEqual(world.getPosition(plate).x + 0.06 - 1e-9);
    expect(p.velocity[i * 3]).toBeCloseTo(12, 6);
  });

  it("finds colliders that sweep through the particles within one step", () => {
    // The plate starts and ends the step 1 m away from the particle.
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const plate = world.createBody({
      type: "kinematic",
      position: [-1, 0, 0],
      linearVelocity: [120, 0, 0],
    });
    world.createCollider(plate, { shape: new BoxShape({ x: 0.01, y: 0.5, z: 0.5 }), friction: 0 });
    const system = new ParticleSystem3({ substeps: 32 }).attach(world);
    const i = system.particles.add({ position: [0, 0, 0], mass: 1, radius: 0.05 });
    world.simulate();
    expect(world.getPosition(plate).x).toBeCloseTo(1, 9);
    const p = system.particles.columns;
    expect(p.position[i * 3]).toBeGreaterThanOrEqual(1 + 0.06 - 1e-9);
    expect(p.velocity[i * 3]).toBeGreaterThan(60);
  });

  it("validates input and indexes neighbours with the spatial hash", () => {
    const system = new ParticleSystem3();
    expect(() => system.particles.add({ position: [0, 0, 0], mass: 0, radius: 0.1 })).toThrow(
      ValidationError,
    );
    expect(() => system.particles.add({ position: [0, 0, 0], mass: 1, radius: -1 })).toThrow(
      ValidationError,
    );
    expect(() => new ParticleSystem3({ substeps: 0 })).toThrow(ValidationError);
    const points = new Float64Array(3 * 200);
    for (let i = 0; i < points.length; i++) points[i] = Math.sin(i * 12.9898) * 3;
    const hash = new SpatialHash3();
    hash.build(points, 200, 0.5);
    // Every point within 0.5 of a query is reported (no false negatives).
    for (let q = 0; q < 200; q += 7) {
      const found = new Set<number>();
      hash.forEachNear(points[q * 3]!, points[q * 3 + 1]!, points[q * 3 + 2]!, (j) => found.add(j));
      for (let j = 0; j < 200; j++) {
        const d = Math.hypot(
          points[j * 3]! - points[q * 3]!,
          points[j * 3 + 1]! - points[q * 3 + 1]!,
          points[j * 3 + 2]! - points[q * 3 + 2]!,
        );
        if (d <= 0.5) expect(found.has(j)).toBe(true);
      }
    }
    // CSR neighbour lists hold exactly the other points within the radius.
    const starts = new Int32Array(201);
    const lists = hash.neighborLists(points, 200, 0.5, starts, new Int32Array(4));
    for (let q = 0; q < 200; q++) {
      const listed = [...lists.subarray(starts[q]!, starts[q + 1]!)].sort((a, b) => a - b);
      const expected: number[] = [];
      for (let j = 0; j < 200; j++) {
        const d = Math.hypot(
          points[j * 3]! - points[q * 3]!,
          points[j * 3 + 1]! - points[q * 3 + 1]!,
          points[j * 3 + 2]! - points[q * 3 + 2]!,
        );
        if (j !== q && d <= 0.5) expected.push(j);
      }
      expect(listed).toEqual(expected);
    }
    const x = new Float64Array([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
    expect(tetraVolume(x, 0, 1, 2, 3)).toBeCloseTo(1 / 6, 15);
  });

  it("allocates unique collision phases that survive save and load", () => {
    const a = new ParticleSystem3();
    const first = a.allocatePhase();
    const second = a.allocatePhase();
    expect(first).not.toBe(second);
    expect(first).toBeLessThan(0);
    expect(second).toBeLessThan(0);
    const saved = a.saveState();
    const b = new ParticleSystem3();
    b.loadState(saved);
    const next = b.allocatePhase();
    expect(next).toBe(a.allocatePhase());
    expect([first, second]).not.toContain(next);
    expect(() => b.loadState({ ...saved, nextPhase: 0 })).toThrow(ValidationError);
  });

  it("grows an empty neighbour buffer", () => {
    const points = new Float64Array([0, 0, 0, 0.1, 0, 0]);
    const hash = new SpatialHash3();
    hash.build(points, 2, 0.5);
    const starts = new Int32Array(3);
    const lists = hash.neighborLists(points, 2, 0.5, starts, new Int32Array(0));
    expect([...starts]).toEqual([0, 1, 2]);
    expect([...lists.subarray(0, 2)]).toEqual([1, 0]);
  });
});
