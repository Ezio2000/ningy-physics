import { describe, expect, it } from "vitest";
import { ContractError } from "@ningy/physics-core";
import { BoxShape, CircleShape2, PolygonShape2, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld2D, PhysicsWorld3D, STAGE } from "@ningy/physics-world";
import {
  DebugDrawBuffer,
  StageProfiler,
  WorldMonitor,
  angularMomentum2,
  angularMomentum3,
  drawWorld2D,
  drawWorld3D,
  formatLabResults,
  jointErrors2,
  jointErrors3,
  kineticEnergy2,
  kineticEnergy3,
  linearMomentum3,
  maxPenetration,
  potentialEnergy2,
  potentialEnergy3,
  runParameterLab,
} from "@ningy/physics-diagnostics";

const clock = () => 0;

function stack3(height: number): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 5, y: 0.5, z: 5 }) });
  for (let i = 0; i < height; i++) {
    const box = world.createBody({ position: [0, 0.5 + i, 0] });
    world.createCollider(box, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
  }
  return world;
}

describe("StageProfiler", () => {
  it("times every pipeline stage with the given clock", () => {
    const world = stack3(2);
    let now = 0;
    // Each clock read advances 1 ms, so every stage measures exactly 1 ms.
    const profiler = new StageProfiler({ clock: () => now++, window: 8 }).attach(world.pipeline);
    for (let i = 0; i < 10; i++) world.simulate();
    const report = profiler.report();
    expect(report.map((r) => r.name)).toEqual(Object.values(STAGE));
    for (const stage of report) {
      expect(stage.calls).toBe(10);
      expect(stage.totalMs).toBe(10);
      expect(stage.p50Ms).toBe(1);
      expect(stage.p95Ms).toBe(1);
    }
    expect(() => new StageProfiler().attach(world.pipeline)).toThrow(ContractError);
    profiler.detach();
    expect(world.pipeline.observer).toBeUndefined();
    profiler.reset();
    expect(profiler.report()).toEqual([]);
  });
});

describe("metrics", () => {
  it("computes kinetic energy and momenta of known motions", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const body = world.createBody({
      position: [1, 0, 0],
      linearVelocity: [0, 2, 0],
      angularVelocity: [0, 0, 3],
    });
    world.createCollider(body, { shape: new SphereShape(0.5), density: 1000 });
    const m = world.getMass(body);
    const inertia = 0.4 * m * 0.25;
    expect(kineticEnergy3(world)).toBeCloseTo(0.5 * m * 4 + 0.5 * inertia * 9, 9);
    expect(linearMomentum3(world).y).toBeCloseTo(2 * m, 9);
    // L = x × mv + Iω = (1,0,0) × (0, 2m, 0) + (0, 0, 3I).
    expect(angularMomentum3(world).z).toBeCloseTo(2 * m + 3 * inertia, 9);

    const flat = new PhysicsWorld2D({ gravity: [0, -10], clock });
    const disc = flat.createBody({ position: [0, 3], angularVelocity: 2 });
    flat.createCollider(disc, { shape: new CircleShape2(0.5), density: 4 });
    const m2 = flat.getMass(disc);
    expect(kineticEnergy2(flat)).toBeCloseTo(0.5 * (0.5 * m2 * 0.25) * 4, 9);
    expect(potentialEnergy2(flat)).toBeCloseTo(m2 * 10 * 3, 9);
    expect(angularMomentum2(flat)).toBeCloseTo(0.5 * m2 * 0.25 * 2, 9);
  });

  it("tracks the exact energy change of semi-implicit Euler free fall", () => {
    // v' = v − gh, y' = y + hv' changes E = ½mv² + mgy by exactly −m·g²·h²/2 per step.
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock, timeStep: 1 / 60 });
    const body = world.createBody({ position: [0, 100, 0], linearVelocity: [1, 0, 0] });
    world.createCollider(body, { shape: new SphereShape(0.5) });
    const m = world.getMass(body);
    const start = kineticEnergy3(world) + potentialEnergy3(world);
    for (let i = 0; i < 60; i++) world.simulate();
    const change = kineticEnergy3(world) + potentialEnergy3(world) - start;
    expect(change).toBeCloseTo((-60 * m * 100 * (1 / 60) ** 2) / 2, 6);
  });

  it("shows no energy gain in a hinged pendulum and momentum conservation in collisions", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock, timeStep: 1 / 240 });
    const pivot = world.createBody({ type: "static" });
    const bob = world.createBody({ position: [1, 0, 0] });
    world.createCollider(bob, { shape: new SphereShape(0.1) });
    world.createJoint({
      type: "revolute",
      bodyA: pivot,
      bodyB: bob,
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
    });
    const start = kineticEnergy3(world) + potentialEnergy3(world);
    let gain = -Infinity;
    let loss = 0;
    let jointDrift = 0;
    for (let i = 0; i < 480; i++) {
      world.simulate();
      const change = kineticEnergy3(world) + potentialEnergy3(world) - start;
      gain = Math.max(gain, change);
      loss = Math.max(loss, -change);
      jointDrift = Math.max(jointDrift, jointErrors3(world).linear);
    }
    // Velocity projection onto the constraint dissipates (about 5 % of m·g·L
    // over two swings at 240 Hz) but never injects energy.
    const exchanged = world.getMass(bob) * 10;
    expect(gain).toBeLessThan(1e-9 * exchanged);
    expect(loss).toBeLessThan(0.1 * exchanged);
    expect(jointDrift).toBeLessThan(0.005);

    const free = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    for (let i = 0; i < 6; i++) {
      const ball = free.createBody({
        position: [i * 1.1, Math.sin(i) * 0.3, 0],
        linearVelocity: [i % 2 === 0 ? 3 : -3, 0, Math.cos(i)],
      });
      free.createCollider(ball, { shape: new SphereShape(0.5), restitution: 0.5 });
    }
    const p0 = linearMomentum3(free).clone();
    for (let i = 0; i < 120; i++) free.simulate();
    const p1 = linearMomentum3(free);
    expect(p1.x).toBeCloseTo(p0.x, 9);
    expect(p1.z).toBeCloseTo(p0.z, 9);
  });

  it("measures penetration of resting stacks and joint errors in 2D", () => {
    const world = stack3(5);
    for (let i = 0; i < 120; i++) world.simulate();
    expect(maxPenetration(world)).toBeGreaterThan(0);
    expect(maxPenetration(world)).toBeLessThan(0.02);

    const flat = new PhysicsWorld2D({ gravity: [0, -10], clock });
    const ground = flat.createBody({ type: "static", position: [0, -0.5] });
    flat.createCollider(ground, { shape: PolygonShape2.box(5, 0.5) });
    const box = flat.createBody({ position: [0, 0.5] });
    flat.createCollider(box, { shape: PolygonShape2.box(0.5, 0.5) });
    const hanging = flat.createBody({ position: [3, 2] });
    flat.createCollider(hanging, { shape: PolygonShape2.box(0.5, 0.1) });
    flat.createJoint({ type: "revolute", bodyA: ground, bodyB: hanging, anchor: [2.5, 2] });
    for (let i = 0; i < 120; i++) flat.simulate();
    expect(maxPenetration(flat)).toBeLessThan(0.02);
    expect(jointErrors2(flat).linear).toBeLessThan(0.01);
  });
});

describe("WorldMonitor", () => {
  it("samples metrics every sub-step and summarises them", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock, substeps: 2 });
    const ball = world.createBody({ position: [0, 10, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.5) });
    const monitor = new WorldMonitor(
      world,
      { height: (w) => w.getPosition(ball).y, energy: kineticEnergy3 },
      { capacity: 4 },
    ).attach();
    for (let i = 0; i < 5; i++) world.simulate();
    const [height, energy] = monitor.summary();
    expect(height!.samples).toBe(10);
    expect(height!.max).toBeLessThan(10);
    expect(height!.last).toBe(height!.min);
    expect(energy!.mean).toBeGreaterThan(0);
    const history = monitor.history("height");
    expect(history.length).toBe(4);
    expect(history[3]).toBe(height!.last);
    expect(history[0]!).toBeGreaterThan(history[3]!);
    expect(() => monitor.history("missing")).toThrow(RangeError);
    expect(() => new WorldMonitor(world, {}).attach()).toThrow(ContractError);
    monitor.detach();
    world.simulate();
    expect(monitor.summary()[0]!.samples).toBe(10);
  });
});

describe("debug draw", () => {
  it("emits bounds, contacts and joints", () => {
    const world = stack3(1);
    const free = world.createBody({ position: [3, 1, 0] });
    world.createCollider(free, { shape: new SphereShape(0.25) });
    const anchor = world.createBody({ type: "static", position: [3, 2, 0] });
    world.createJoint({ type: "spherical", bodyA: anchor, bodyB: free, anchor: [3, 2, 0] });
    for (let i = 0; i < 10; i++) world.simulate();
    const buffer = new DebugDrawBuffer();
    drawWorld3D(world, buffer, { contacts: false, joints: false });
    expect(buffer.lineCount).toBe(3 * 12);
    buffer.clear();
    drawWorld3D(world, buffer, { bounds: false, joints: false });
    // The box rests on the ground with four contact points, each with a normal.
    expect(buffer.pointCount).toBe(4);
    expect(buffer.lineCount).toBe(4);
    buffer.clear();
    drawWorld3D(world, buffer, { bounds: false, contacts: false });
    expect(buffer.lineCount).toBe(2);

    const flat = new PhysicsWorld2D({ gravity: [0, -10], clock });
    for (let i = 0; i < 300; i++) {
      const body = flat.createBody({ position: [i * 2, 0] });
      flat.createCollider(body, { shape: new CircleShape2(0.5) });
    }
    buffer.clear();
    drawWorld2D(flat, buffer);
    expect(buffer.lineCount).toBe(300 * 4);
    expect(buffer.lines[buffer.lineCount * 6 - 1]).toBe(0);
  });
});

describe("Parameter Lab", () => {
  it("compares presets reproducibly", () => {
    const options = {
      scene: () => stack3(8),
      variants: [
        { name: "default" },
        { name: "stable-stacking", preset: "stable-stacking" },
        {
          name: "few iterations",
          configure: (w: PhysicsWorld3D) => w.configure({ solver: { velocityIterations: 2 } }),
        },
      ],
      steps: 90,
      metrics: { penetration: maxPenetration, energy: kineticEnergy3 },
    };
    const first = runParameterLab(options);
    const second = runParameterLab(options);
    expect(first.map((r) => r.name)).toEqual(["default", "stable-stacking", "few iterations"]);
    for (let i = 0; i < first.length; i++) {
      expect(first[i]!.metrics).toEqual(second[i]!.metrics);
    }
    expect(first[1]!.configuration.presets).toEqual(["stable-stacking"]);
    // Fewer iterations leave the stack deeper in contact.
    expect(first[2]!.metrics.penetration!.max).toBeGreaterThan(first[0]!.metrics.penetration!.max);
    const table = formatLabResults(first, "max");
    expect(table.split("\n")).toHaveLength(5);
    expect(table).toContain("| stable-stacking |");
    expect(() => runParameterLab({ ...options, steps: 0 })).toThrow(RangeError);
  });
});
