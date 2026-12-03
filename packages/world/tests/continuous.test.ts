import { describe, expect, it } from "vitest";
import {
  BoxShape,
  CircleShape2,
  ConvexHullShape,
  PolygonShape2,
  SphereShape,
} from "@ningy/physics-collision";
import { PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";

const clock = () => 0;

describe("3D continuous collision", () => {
  const shoot = (continuous: boolean) => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock, collision: { continuous } });
    const wall = world.createBody({ type: "static", position: [5, 0, 0] });
    world.createCollider(wall, { shape: new BoxShape({ x: 0.05, y: 2, z: 2 }) });
    const bullet = world.createBody({ position: [0, 0.3, 0], linearVelocity: [500, 0, 0] });
    world.createCollider(bullet, { shape: new SphereShape(0.1) });
    let moved = 0;
    for (let i = 0; i < 30; i++) {
      world.simulate();
      moved += world.statistics.continuousBodyCount;
    }
    return { x: world.getPosition(bullet).x, moved };
  };

  it("stops a 500 m/s bullet at a 10 cm wall that it tunnels through without it", () => {
    const withCcd = shoot(true);
    expect(withCcd.x).toBeLessThan(5 - 0.05 - 0.1 + 0.01);
    expect(withCcd.moved).toBeGreaterThan(0);
    expect(shoot(false).x).toBeGreaterThan(10);
  });

  it("does not pause bodies sliding fast along static ground", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(ground, { shape: new BoxShape({ x: 100, y: 0.5, z: 5 }), friction: 0 });
    const puck = world.createBody({ position: [-50, 0.1, 0], linearVelocity: [40, 0, 0] });
    world.createCollider(puck, { shape: new BoxShape({ x: 0.1, y: 0.1, z: 0.1 }), friction: 0 });
    for (let i = 0; i < 60; i++) world.simulate();
    expect(world.getPosition(puck).x).toBeCloseTo(-10, 1);
    expect(world.getPosition(puck).y).toBeGreaterThan(0.09);
  });

  it("settles a pile of convex hulls and lets it sleep", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(ground, { shape: new BoxShape({ x: 10, y: 0.5, z: 10 }) });
    // A few rock-like hulls from a fixed point set.
    const rock = new ConvexHullShape([
      0.4, 0, 0, -0.35, 0.05, 0.1, 0, 0.3, 0, 0.05, -0.25, 0.05, 0.1, 0, 0.35, -0.05, 0.05, -0.3,
      0.2, 0.2, 0.2, -0.2, -0.15, -0.2,
    ]);
    const bodies = [];
    for (let i = 0; i < 12; i++) {
      const body = world.createBody({
        position: [(i % 3) * 0.9 - 0.9, 0.5 + Math.floor(i / 3) * 0.8, ((i * 7) % 3) * 0.3 - 0.3],
        orientation: [Math.sin(i), 0, 0, Math.cos(i)],
      });
      world.createCollider(body, { shape: rock });
      bodies.push(body);
    }
    for (let i = 0; i < 60 * 8; i++) world.simulate();
    for (const body of bodies) expect(world.getPosition(body).y).toBeGreaterThan(-0.05);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });

  it("finds obstacles swept by rotation outside the start and end bounds", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const post = world.createBody({ type: "static", position: [0.95, 0, 0] });
    world.createCollider(post, { shape: new SphereShape(0.02) });
    // A thin bar turning from −45° to +45° in one step sweeps through the
    // post, which lies outside both of its end-pose bounds.
    const half = -Math.PI / 8;
    const bar = world.createBody({
      orientation: [0, 0, Math.sin(half), Math.cos(half)],
      angularVelocity: [0, 0, 120],
      angularDamping: 0,
    });
    world.createCollider(bar, { shape: new BoxShape({ x: 1, y: 0.02, z: 0.02 }) });
    world.simulate();
    expect(world.statistics.continuousBodyCount).toBe(1);
    const q = world.getOrientation(bar);
    expect(2 * Math.atan2(q.z, q.w)).toBeLessThan(0);
  });
});

describe("2D continuous collision", () => {
  it("stops a fast disc at a thin wall that it tunnels through without it", () => {
    const shoot = (continuous: boolean) => {
      const world = new PhysicsWorld2D({ gravity: [0, 0], clock, collision: { continuous } });
      const wall = world.createBody({ type: "static", position: [5, 0] });
      world.createCollider(wall, { shape: PolygonShape2.box(0.05, 2) });
      const bullet = world.createBody({ position: [0, 0.3], linearVelocity: [500, 0] });
      world.createCollider(bullet, { shape: new CircleShape2(0.1) });
      for (let i = 0; i < 30; i++) world.simulate();
      return world.getPosition(bullet).x;
    };
    expect(shoot(true)).toBeLessThan(5 - 0.05 - 0.1 + 0.01);
    expect(shoot(false)).toBeGreaterThan(10);
  });

  it("keeps a fast spinning bar from passing through a wall", () => {
    const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
    const wall = world.createBody({ type: "static", position: [0.9, 0] });
    world.createCollider(wall, { shape: PolygonShape2.box(0.05, 3) });
    const bar = world.createBody({ position: [0, 0], angularVelocity: 120 });
    world.createCollider(bar, { shape: PolygonShape2.box(0.05, 1) });
    let maxReach = 0;
    for (let i = 0; i < 30; i++) {
      world.simulate();
      const a = world.getAngle(bar);
      const reach = Math.max(
        ...[-1, 1].map(
          (s) =>
            Math.abs(0.05 * Math.cos(a)) + Math.abs(s * Math.sin(a)) + world.getPosition(bar).x,
        ),
      );
      maxReach = Math.max(maxReach, reach);
    }
    // The bar's tip never gets past the wall face at x = 0.85 by more than the slop.
    expect(maxReach).toBeLessThan(0.85 + 0.02);
  });

  it("finds obstacles swept by rotation outside the start and end bounds", () => {
    const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
    const post = world.createBody({ type: "static", position: [0.98, 0] });
    world.createCollider(post, { shape: new CircleShape2(0.01) });
    // Capped at the maximum angular speed, the bar turns from about −34° to
    // +35° in one step: through the post, which lies outside the (fattened)
    // bounds of both end poses.
    const bar = world.createBody({ angle: -0.6, angularVelocity: 200, angularDamping: 0 });
    world.createCollider(bar, { shape: PolygonShape2.box(1, 0.02) });
    world.simulate();
    expect(world.statistics.continuousBodyCount).toBe(1);
    expect(world.getAngle(bar)).toBeLessThan(0);
  });
});
