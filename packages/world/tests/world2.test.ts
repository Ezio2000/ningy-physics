import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { CapsuleShape2, CircleShape2, PolygonShape2 } from "@ningy/physics-collision";
import { PhysicsWorld2D, RigidBody2 } from "@ningy/physics-world";
import { defineTag } from "@ningy/physics-ecs";

const clock = () => 0;

function ground(world: PhysicsWorld2D, options: { friction?: number; restitution?: number } = {}) {
  const body = world.createBody({ type: "static", position: [0, -0.5] });
  world.createCollider(body, { shape: PolygonShape2.box(50, 0.5), ...options });
  return body;
}

describe("PhysicsWorld2D dynamics", () => {
  it("integrates free fall with fixed steps", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    const body = world.createBody({ position: [0, 100] });
    world.createCollider(body, { shape: new CircleShape2(0.5) });
    for (let i = 0; i < 60; i++) world.simulate();
    const dt = 1 / 60;
    expect(world.getPosition(body).y).toBeCloseTo(100 - (10 * dt * dt * 60 * 61) / 2, 9);
  });

  it("exchanges momentum elastically and inelastically", () => {
    for (const restitution of [1, 0]) {
      const world = new PhysicsWorld2D({ gravity: [0, 0], clock, timeStep: 1 / 120 });
      const a = world.createBody({ position: [-1, 0], linearVelocity: [3, 0] });
      world.createCollider(a, { shape: new CircleShape2(0.5), restitution });
      const b = world.createBody({ position: [1, 0], linearVelocity: [-1, 0] });
      world.createCollider(b, { shape: new CircleShape2(0.5), restitution, density: 3000 });
      const m1 = world.getMass(a);
      const m2 = world.getMass(b);
      const before = m1 * 3 - m2;
      for (let i = 0; i < 120; i++) world.simulate();
      const v1 = world.getLinearVelocity(a).x;
      const v2 = world.getLinearVelocity(b).x;
      expect(m1 * v1 + m2 * v2).toBeCloseTo(before, 6);
      if (restitution === 1) {
        expect(v1).toBeCloseTo(((m1 - m2) * 3 - 2 * m2) / (m1 + m2), 2);
        expect(v2).toBeCloseTo((-(m2 - m1) + 6 * m1) / (m1 + m2), 2);
      } else {
        expect(v1).toBeCloseTo(before / (m1 + m2), 6);
        expect(v2).toBeCloseTo(before / (m1 + m2), 6);
      }
    }
  });

  it("decelerates a sliding box at μg", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    ground(world, { friction: 0.5 });
    const box = world.createBody({ position: [0, 0.5], linearVelocity: [5, 0] });
    world.createCollider(box, { shape: PolygonShape2.box(0.5, 0.5), friction: 0.5 });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getLinearVelocity(box).length()).toBeLessThan(1e-3);
    expect(world.getPosition(box).x).toBeGreaterThan(2.5 * 0.97);
    expect(world.getPosition(box).x).toBeLessThan(2.5 * 1.03);
  });

  it("bounces to about e²·h", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock, timeStep: 1 / 240 });
    ground(world, { restitution: 0.8 });
    const ball = world.createBody({ position: [0, 5.5] });
    world.createCollider(ball, { shape: new CircleShape2(0.5), restitution: 0.8 });
    let bounced = false;
    let apex = 0;
    for (let i = 0; i < 240 * 3; i++) {
      world.simulate();
      if (world.getLinearVelocity(ball).y > 0) bounced = true;
      if (bounced) apex = Math.max(apex, world.getPosition(ball).y - 0.5);
    }
    expect(apex).toBeGreaterThan(0.64 * 5 * 0.95);
    expect(apex).toBeLessThan(0.64 * 5 * 1.05);
  });
});

describe("PhysicsWorld2D stacking", () => {
  it("keeps a twelve-box stack standing with default settings and lets it sleep", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    ground(world);
    const boxes = [];
    for (let i = 0; i < 12; i++) {
      const box = world.createBody({ position: [0, 0.5 + i] });
      world.createCollider(box, { shape: PolygonShape2.box(0.5, 0.5) });
      boxes.push(box);
    }
    let drift = 0;
    for (let i = 0; i < 60 * 6; i++) {
      world.simulate();
      drift = Math.max(drift, Math.abs(world.getPosition(boxes[11]!).x));
    }
    expect(drift).toBeLessThan(0.01);
    expect(world.getPosition(boxes[11]!).y).toBeGreaterThan(11.5 - 12 * 0.005);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });

  it("keeps a pyramid standing", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    ground(world);
    const top = [];
    const rows = 10;
    for (let row = 0; row < rows; row++) {
      for (let i = 0; i < rows - row; i++) {
        const box = world.createBody({
          position: [i * 1.05 - (rows - 1 - row) * 0.525, 0.5 + row],
        });
        world.createCollider(box, { shape: PolygonShape2.box(0.5, 0.5) });
        if (row === rows - 1) top.push(box);
      }
    }
    for (let i = 0; i < 60 * 6; i++) world.simulate();
    const apex = world.getPosition(top[0]!);
    expect(Math.abs(apex.x)).toBeLessThan(0.02);
    expect(apex.y).toBeGreaterThan(rows - 0.5 - rows * 0.005);
  });

  it("rests capsules lying and standing on the ground", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    ground(world);
    const lying = world.createBody({ position: [0, 0.5], angle: Math.PI / 2 });
    world.createCollider(lying, { shape: new CapsuleShape2(0.5, 0.25) });
    const standing = world.createBody({ position: [3, 1] });
    world.createCollider(standing, { shape: new CapsuleShape2(0.5, 0.25) });
    for (let i = 0; i < 240; i++) world.simulate();
    expect(world.getPosition(lying).y).toBeCloseTo(0.25, 1);
    expect(Math.abs(world.getAngularVelocity(lying))).toBeLessThan(0.05);
    expect(world.getPosition(standing).y).toBeGreaterThan(0.7);
  });
});

describe("PhysicsWorld2D API", () => {
  it("derives mass from colliders, honours fixed rotation and validates input", () => {
    const world = new PhysicsWorld2D({ clock });
    const body = world.createBody({ position: [1, 2] });
    world.createCollider(body, { shape: PolygonShape2.box(0.5, 0.5), density: 2 });
    world.createCollider(body, {
      shape: PolygonShape2.box(0.5, 0.5),
      density: 2,
      position: [1, 0],
    });
    expect(world.getMass(body)).toBeCloseTo(4, 12);
    expect(world.getCenterOfMass(body).x).toBeCloseTo(1.5, 12);
    const fixed = world.createBody({ fixedRotation: true });
    world.createCollider(fixed, { shape: PolygonShape2.box(0.5, 0.5) });
    world.applyAngularImpulse(fixed, 10);
    expect(world.getAngularVelocity(fixed)).toBe(0);
    expect(() => world.createBody({ position: [0, Number.NaN] })).toThrow(ValidationError);
    expect(() => world.configure({ gravity: [0, 1, 2] as never })).toThrow(ValidationError);
  });

  it("applies runtime configuration, presets and group overrides", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock, preset: "debug" });
    const floating = world.createBody({ gravityFactor: 0 });
    const heavy = world.createBody({ group: "heavy" });
    world.configureGroup("heavy", { gravityFactor: 2 });
    world.simulate();
    expect(world.getLinearVelocity(floating).y).toBe(0);
    expect(world.getLinearVelocity(heavy).y).toBeCloseTo(-20 / 60, 12);
    world.configure({ gravity: [5, 0] });
    world.simulate();
    expect(world.getLinearVelocity(heavy).x).toBeCloseTo(10 / 60, 12);
  });

  it("reports events, ray casts and joins ECS queries", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    ground(world);
    const ball = world.createBody({ position: [0, 2] });
    world.createCollider(ball, { shape: new CircleShape2(0.5) });
    const Player = defineTag("Player");
    world.ecs.add(ball, Player);
    let began = 0;
    for (let i = 0; i < 60; i++) {
      world.simulate();
      began += world.contactBegan.length;
    }
    expect(began).toBe(1);
    const hit = world.raycast([0, 10], [0, -1], 100);
    expect(hit?.body).toBe(ball);
    expect(world.ecs.query({ all: [RigidBody2, Player] }).collect()).toEqual([ball]);
    world.destroyBody(ball);
    expect(world.colliders.size).toBe(1);
  });

  it("is deterministic", () => {
    const run = () => {
      const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
      ground(world);
      const bodies = [];
      for (let i = 0; i < 30; i++) {
        const body = world.createBody({ position: [Math.sin(i) * 3, 1 + i * 0.6], angle: i * 0.3 });
        world.createCollider(body, {
          shape:
            i % 3 === 0
              ? new CircleShape2(0.3)
              : i % 3 === 1
                ? PolygonShape2.box(0.3, 0.2)
                : new CapsuleShape2(0.3, 0.15),
        });
        bodies.push(body);
      }
      for (let i = 0; i < 200; i++) world.simulate();
      return bodies.flatMap((b) => [
        world.getPosition(b).x,
        world.getPosition(b).y,
        world.getAngle(b),
      ]);
    };
    expect(run()).toEqual(run());
  });
});
