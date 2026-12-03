import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { CircleShape2, PolygonShape2 } from "@ningy/physics-collision";
import { type BodyId } from "@ningy/physics-dynamics";
import { Joint2, PhysicsWorld2D } from "@ningy/physics-world";

const clock = () => 0;
const G = 10;

function anchorBody(world: PhysicsWorld2D, position: readonly [number, number] = [0, 0]) {
  return world.createBody({ type: "static", position });
}

function ball(world: PhysicsWorld2D, position: readonly [number, number], radius = 0.1) {
  const body = world.createBody({ position });
  world.createCollider(body, { shape: new CircleShape2(radius) });
  return body;
}

/** Times between successive upward zero crossings of `signal` sampled every `dt`. */
function periods(samples: readonly number[], dt: number): number[] {
  const crossings: number[] = [];
  for (let i = 1; i < samples.length; i++) {
    const a = samples[i - 1]!;
    const b = samples[i]!;
    if (a < 0 && b >= 0) crossings.push((i - 1 + a / (a - b)) * dt);
  }
  return crossings.slice(1).map((t, i) => t - crossings[i]!);
}

describe("2D revolute joints", () => {
  it("swings a physical pendulum with the small-angle period", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock, timeStep: 1 / 240 });
    const pivot = anchorBody(world);
    const L = 1;
    const r = 0.1;
    const amplitude = 0.05;
    const bob = ball(world, [L * Math.sin(amplitude), -L * Math.cos(amplitude)], r);
    world.createJoint({ type: "revolute", bodyA: pivot, bodyB: bob, anchor: [0, 0] });
    const samples: number[] = [];
    for (let i = 0; i < 240 * 8; i++) {
      world.simulate();
      samples.push(world.getPosition(bob).x);
    }
    // Physical pendulum: T = 2π·√(I_pivot / (m·g·L)) with I_pivot = ½mr² + mL².
    const expected = 2 * Math.PI * Math.sqrt((0.5 * r * r + L * L) / (G * L));
    const measured = periods(samples, 1 / 240);
    expect(measured.length).toBeGreaterThan(2);
    for (const period of measured) expect(period).toBeCloseTo(expected, 2);
  });

  it("stops at its angle limits", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const pivot = anchorBody(world);
    const bar = world.createBody({ position: [1, 0] });
    world.createCollider(bar, { shape: PolygonShape2.box(1, 0.05) });
    const hinge = world.createJoint({
      type: "revolute",
      bodyA: pivot,
      bodyB: bar,
      anchor: [0, 0],
      limits: { lower: -Math.PI / 4, upper: Math.PI / 4 },
    });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getJointAngle(hinge)).toBeCloseTo(-Math.PI / 4, 1);
    expect(world.getJointAngle(hinge)).toBeGreaterThan(-Math.PI / 4 - 0.04);
    // The limit carries the bar's weight moment m·g·(L/2)·cos 45°.
    const moment = world.getMass(bar) * G * Math.cos(Math.PI / 4);
    expect(Math.abs(world.getJointTorque(hinge) / moment - 1)).toBeLessThan(1e-3);
    // The pin carries the weight.
    expect(Math.abs(world.getJointForce(hinge).y / (world.getMass(bar) * G) - 1)).toBeLessThan(
      1e-3,
    );
  });

  it("drives the relative angle with a force-limited motor", () => {
    const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
    const axle = anchorBody(world);
    const wheel = ball(world, [0, 0], 0.5);
    const motor = world.createJoint({
      type: "revolute",
      bodyA: axle,
      bodyB: wheel,
      anchor: [0, 0],
      motor: { speed: 2, maxForce: 1000 },
    });
    for (let i = 0; i < 30; i++) world.simulate();
    expect(world.getAngularVelocity(wheel)).toBeCloseTo(2, 9);
    // A motor too weak to hold a horizontal bar lets it fall; a strong one holds it.
    // The 200 kg bar's weight moment about the pivot is 2000 N·m.
    for (const [maxForce, holds] of [
      [1000, false],
      [1e5, true],
    ] as const) {
      const w = new PhysicsWorld2D({ gravity: [0, -G], clock });
      const pivot = anchorBody(w);
      const bar = w.createBody({ position: [1, 0] });
      w.createCollider(bar, { shape: PolygonShape2.box(1, 0.05) });
      const joint = w.createJoint({
        type: "revolute",
        bodyA: pivot,
        bodyB: bar,
        anchor: [0, 0],
        motor: { speed: 0, maxForce },
      });
      for (let i = 0; i < 60; i++) w.simulate();
      expect(Math.abs(w.getJointAngle(joint)) < 0.01).toBe(holds);
      if (holds) {
        expect(Math.abs(w.getJointTorque(joint) / (w.getMass(bar) * G) - 1)).toBeLessThan(1e-3);
      }
    }
    world.setJointMotor(motor, undefined);
    world.simulate();
    expect(world.getJointTorque(motor)).toBe(0);
  });

  it("keeps a swinging chain connected, then lets it hang and sleep", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const ceiling = anchorBody(world, [0, 10]);
    const links: BodyId[] = [];
    let previous = ceiling;
    const n = 20;
    for (let i = 0; i < n; i++) {
      // Starts horizontal so the chain swings down hard before settling.
      const link = world.createBody({
        position: [0.25 + i * 0.5, 10],
        linearDamping: 0.5,
        angularDamping: 0.5,
      });
      world.createCollider(link, { shape: PolygonShape2.box(0.25, 0.05), density: 20 });
      world.createJoint({ type: "revolute", bodyA: previous, bodyB: link, anchor: [i * 0.5, 10] });
      links.push(link);
      previous = link;
    }
    let maxStretch = 0;
    for (let i = 0; i < 60 * 20; i++) {
      world.simulate();
      if (i % 10 !== 0) continue;
      let start = { x: 0, y: 10 };
      for (const link of links) {
        const p = world.getPosition(link);
        const a = world.getAngle(link);
        const left = { x: p.x - 0.25 * Math.cos(a), y: p.y - 0.25 * Math.sin(a) };
        maxStretch = Math.max(maxStretch, Math.hypot(left.x - start.x, left.y - start.y));
        start = { x: p.x + 0.25 * Math.cos(a), y: p.y + 0.25 * Math.sin(a) };
      }
    }
    expect(maxStretch).toBeLessThan(0.05);
    // Hanging straight down, the last link's centre is (n − ½) link lengths below the ceiling.
    expect(world.getPosition(links[n - 1]!).y).toBeCloseTo(10 - (n - 0.5) * 0.5, 1);
    expect(world.statistics.jointCount).toBe(n);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });
});

describe("2D prismatic joints", () => {
  it("slides along its axis only and stops at its limits", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const rail = anchorBody(world);
    const slider = world.createBody({ position: [0, 0], angle: 0.3 });
    world.createCollider(slider, { shape: PolygonShape2.box(0.2, 0.2) });
    const axis = [Math.cos(Math.PI / 3), Math.sin(Math.PI / 3)] as const;
    const joint = world.createJoint({
      type: "prismatic",
      bodyA: rail,
      bodyB: slider,
      anchor: [0, 0],
      axis,
      limits: { lower: -1, upper: 1 },
    });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getJointTranslation(joint)).toBeGreaterThan(-1 - 0.01);
    expect(world.getJointTranslation(joint)).toBeLessThan(-1 + 0.01);
    const p = world.getPosition(slider);
    // Off-axis drift and rotation stay within the solver slops.
    expect(Math.abs(p.x * -axis[1] + p.y * axis[0])).toBeLessThan(0.01);
    expect(world.getAngle(slider)).toBeCloseTo(0.3, 2);
  });

  it("moves at the motor speed against gravity", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const rail = anchorBody(world);
    const lift = world.createBody({ position: [0, 0] });
    world.createCollider(lift, { shape: PolygonShape2.box(0.5, 0.1) });
    const joint = world.createJoint({
      type: "prismatic",
      bodyA: rail,
      bodyB: lift,
      anchor: [0, 0],
      axis: [0, 1],
      motor: { speed: 1, maxForce: 1e5 },
    });
    for (let i = 0; i < 60; i++) world.simulate();
    expect(world.getLinearVelocity(lift).y).toBeCloseTo(1, 6);
    expect(world.getJointTranslation(joint)).toBeCloseTo(1, 1);
    // The motor carries the weight: force on the body is m·g upwards.
    expect(Math.abs(world.getJointForce(joint).y / (world.getMass(lift) * G) - 1)).toBeLessThan(
      1e-6,
    );
  });
});

describe("2D distance joints", () => {
  it("holds a rigid length and swings with the simple-pendulum period", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock, timeStep: 1 / 240 });
    const pivot = anchorBody(world);
    const L = 2;
    const bob = ball(world, [L * Math.sin(0.05), -L * Math.cos(0.05)]);
    const position = world.getPosition(bob);
    world.createJoint({
      type: "distance",
      bodyA: pivot,
      bodyB: bob,
      anchorA: [0, 0],
      anchorB: [position.x, position.y],
    });
    const samples: number[] = [];
    let drift = 0;
    for (let i = 0; i < 240 * 8; i++) {
      world.simulate();
      const p = world.getPosition(bob);
      samples.push(p.x);
      drift = Math.max(drift, Math.abs(Math.hypot(p.x, p.y) - L));
    }
    expect(drift).toBeLessThan(0.005);
    // The bob turns freely about the anchor at its centre: T = 2π·√(L/g).
    for (const period of periods(samples, 1 / 240)) {
      expect(period).toBeCloseTo(2 * Math.PI * Math.sqrt(L / G), 2);
    }
  });

  it("acts as a rope with limits only", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const pivot = anchorBody(world);
    const bob = ball(world, [0, -0.5]);
    world.createJoint({
      type: "distance",
      bodyA: pivot,
      bodyB: bob,
      anchorA: [0, 0],
      anchorB: [0, -0.5],
      limits: { lower: 0, upper: 2 },
    });
    // Free fall while slack: y = −0.5 − ½gt².
    for (let i = 0; i < 18; i++) world.simulate();
    const t = 18 / 60;
    expect(world.getPosition(bob).y).toBeCloseTo(-0.5 - (G * t * (t + 1 / 60)) / 2, 6);
    for (let i = 0; i < 120; i++) world.simulate();
    expect(world.getPosition(bob).y).toBeCloseTo(-2, 2);
  });

  it("drops the rigid impulse when limits or a spring take over", () => {
    for (const relax of ["limits", "spring"] as const) {
      const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
      const pivot = anchorBody(world);
      const bob = world.createBody({ position: [1, 0], linearVelocity: [1, 0], linearDamping: 0 });
      world.createCollider(bob, { shape: new CircleShape2(0.1) });
      const joint = world.createJoint({
        type: "distance",
        bodyA: pivot,
        bodyB: bob,
        anchorA: [0, 0],
        anchorB: [1, 0],
      });
      // One step stops the outward motion and leaves the rigid row's impulse.
      world.simulate();
      expect(Math.abs(world.getLinearVelocity(bob).x)).toBeLessThan(1e-9);
      if (relax === "limits") world.setJointLimits(joint, { lower: 0, upper: 100 });
      else world.setJointSpring(joint, { hertz: 0 });
      for (let i = 0; i < 3; i++) {
        world.simulate();
        expect(Math.abs(world.getLinearVelocity(bob).x)).toBeLessThan(1e-9);
      }
    }
  });

  it("oscillates at the spring frequency", () => {
    const world = new PhysicsWorld2D({ gravity: [0, 0], clock, timeStep: 1 / 240 });
    const wall = anchorBody(world);
    const mass = ball(world, [1.2, 0]);
    world.createJoint({
      type: "distance",
      bodyA: wall,
      bodyB: mass,
      anchorA: [0, 0],
      anchorB: [1.2, 0],
      length: 1,
      spring: { hertz: 2, dampingRatio: 0 },
    });
    const samples: number[] = [];
    for (let i = 0; i < 240 * 3; i++) {
      world.simulate();
      samples.push(world.getPosition(mass).x - 1);
    }
    const measured = periods(samples, 1 / 240);
    expect(measured.length).toBeGreaterThan(3);
    // Implicit soft steps keep the period of the undamped spring (0.5 s) to within 1 %.
    for (const period of measured) expect(Math.abs(period - 0.5)).toBeLessThan(0.005);
  });
});

describe("2D weld and mouse joints", () => {
  it("holds a welded cantilever rigidly, or softly with springs", () => {
    const sag = (angularHertz: number) => {
      const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
      const wall = anchorBody(world);
      world.createCollider(wall, { shape: PolygonShape2.box(0.1, 1) });
      const beam = world.createBody({ position: [1.1, 0] });
      world.createCollider(beam, { shape: PolygonShape2.box(1, 0.1) });
      world.createJoint({
        type: "weld",
        bodyA: wall,
        bodyB: beam,
        anchor: [0.1, 0],
        angularSpring: { hertz: angularHertz, dampingRatio: 1 },
      });
      for (let i = 0; i < 120; i++) world.simulate();
      return -world.getAngle(beam);
    };
    expect(Math.abs(sag(0))).toBeLessThan(0.01);
    expect(sag(2)).toBeGreaterThan(0.05);
  });

  it("drags a body to a moving target with a bounded force", () => {
    const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
    const box = world.createBody({ position: [0, 0] });
    world.createCollider(box, { shape: PolygonShape2.box(0.5, 0.5) });
    const mouse = world.createJoint({
      type: "mouse",
      body: box,
      target: [0.5, 0.5],
      // The box weighs 1000 kg; a 10⁵ N cap allows 100 m/s².
      maxForce: 1e5,
    });
    world.setMouseTarget(mouse, [3, 2.5]);
    for (let i = 0; i < 240; i++) world.simulate();
    // The grabbed corner (body point (0.5, 0.5)) reaches the target; the box may turn.
    const p = world.getPosition(box);
    const a = world.getAngle(box);
    const cornerX = p.x + 0.5 * Math.cos(a) - 0.5 * Math.sin(a);
    const cornerY = p.y + 0.5 * Math.sin(a) + 0.5 * Math.cos(a);
    expect(Math.hypot(cornerX - 3, cornerY - 2.5)).toBeLessThan(0.01);
    expect(world.getJointForce(mouse).length()).toBeLessThanOrEqual(1e5 * (1 + 1e-12));
    // A force below the weight cannot lift the body.
    const heavy = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const crate = heavy.createBody({ position: [0, 0] });
    heavy.createCollider(crate, { shape: PolygonShape2.box(0.5, 0.5) });
    const weak = heavy.createJoint({
      type: "mouse",
      body: crate,
      target: [0, 0],
      maxForce: heavy.getMass(crate) * G * 0.5,
    });
    heavy.setMouseTarget(weak, [0, 5]);
    for (let i = 0; i < 60; i++) heavy.simulate();
    expect(heavy.getLinearVelocity(crate).y).toBeLessThan(0);
  });
});

describe("2D joint lifecycle", () => {
  it("disables collision between jointed bodies unless asked, and restores it on removal", () => {
    const touching = (collideConnected: boolean, destroy: boolean) => {
      const world = new PhysicsWorld2D({ gravity: [0, 0], clock });
      const a = world.createBody({ position: [0, 0] });
      world.createCollider(a, { shape: PolygonShape2.box(0.5, 0.5) });
      const b = world.createBody({ position: [0.8, 0] });
      world.createCollider(b, { shape: PolygonShape2.box(0.5, 0.5) });
      world.simulate();
      const joint = world.createJoint({
        type: "revolute",
        bodyA: a,
        bodyB: b,
        anchor: [0.4, 0],
        collideConnected,
      });
      world.simulate();
      if (destroy) {
        world.destroyJoint(joint);
        world.simulate();
      }
      return world.statistics.touchingContactCount;
    };
    expect(touching(false, false)).toBe(0);
    expect(touching(true, false)).toBe(1);
    expect(touching(false, true)).toBe(1);
  });

  it("sleeps and wakes jointed bodies as one island", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
    const ground = anchorBody(world, [0, -0.5]);
    world.createCollider(ground, { shape: PolygonShape2.box(10, 0.5) });
    const a = world.createBody({ position: [-1, 0.5] });
    world.createCollider(a, { shape: PolygonShape2.box(0.5, 0.5) });
    const b = world.createBody({ position: [1, 0.5] });
    world.createCollider(b, { shape: PolygonShape2.box(0.5, 0.5) });
    world.createJoint({
      type: "distance",
      bodyA: a,
      bodyB: b,
      anchorA: [-1, 0.5],
      anchorB: [1, 0.5],
    });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.isAwake(a)).toBe(false);
    expect(world.isAwake(b)).toBe(false);
    expect(world.statistics.islandCount).toBe(1);
    world.applyImpulse(a, [0, 5]);
    world.simulate();
    expect(world.isAwake(b)).toBe(true);
  });

  it("destroys joints with their bodies and joins ECS queries", () => {
    const world = new PhysicsWorld2D({ clock });
    const a = world.createBody();
    const b = world.createBody({ position: [1, 0] });
    const c = world.createBody({ position: [2, 0] });
    const ab = world.createJoint({ type: "weld", bodyA: a, bodyB: b, anchor: [0.5, 0] });
    const bc = world.createJoint({ type: "revolute", bodyA: b, bodyB: c, anchor: [1.5, 0] });
    expect(world.ecs.query({ all: [Joint2] }).collect()).toEqual([ab, bc]);
    expect(world.getJointBodies(bc)).toEqual([b, c]);
    expect(world.getBodyJoints(b)).toEqual([ab, bc]);
    world.destroyBody(b);
    expect(world.hasJoint(ab)).toBe(false);
    expect(world.hasJoint(bc)).toBe(false);
    expect(world.getBodyJoints(a)).toEqual([]);
    expect(world.joints.size).toBe(0);
    world.simulate();
    expect(world.statistics.jointCount).toBe(0);
  });

  it("validates descriptors and feature use", () => {
    const world = new PhysicsWorld2D({ clock });
    const a = world.createBody();
    const b = world.createBody({ position: [1, 0] });
    expect(() =>
      world.createJoint({ type: "revolute", bodyA: a, bodyB: a, anchor: [0, 0] }),
    ).toThrow(ValidationError);
    expect(() =>
      world.createJoint({
        type: "revolute",
        bodyA: a,
        bodyB: b,
        anchor: [0, 0],
        limits: { lower: 1, upper: 0 },
      }),
    ).toThrow(ValidationError);
    expect(() =>
      world.createJoint({ type: "prismatic", bodyA: a, bodyB: b, anchor: [0, 0], axis: [0, 0] }),
    ).toThrow(ValidationError);
    expect(() =>
      world.createJoint({ type: "mouse", body: a, target: [0, 0], maxForce: -1 }),
    ).toThrow(ValidationError);
    expect(() => world.createJoint({ type: "hinge" } as never)).toThrow(ValidationError);
    const weld = world.createJoint({ type: "weld", bodyA: a, bodyB: b, anchor: [0.5, 0] });
    expect(() => world.setJointLimits(weld, { lower: 0, upper: 1 })).toThrow(ValidationError);
    expect(() => world.getJointTranslation(weld)).toThrow(ValidationError);
    world.destroyJoint(weld);
    expect(() => world.destroyJoint(weld)).toThrow(RangeError);
  });

  it("is deterministic", () => {
    const run = () => {
      const world = new PhysicsWorld2D({ gravity: [0, -G], clock });
      const ground = anchorBody(world, [0, -0.5]);
      world.createCollider(ground, { shape: PolygonShape2.box(20, 0.5) });
      let previous = anchorBody(world, [0, 8]);
      const bodies: BodyId[] = [];
      for (let i = 0; i < 10; i++) {
        const link = world.createBody({ position: [0.5 + i, 8], angle: 0 });
        world.createCollider(link, { shape: PolygonShape2.box(0.5, 0.1) });
        world.createJoint({
          type: i % 2 === 0 ? "revolute" : "weld",
          bodyA: previous,
          bodyB: link,
          anchor: [i, 8],
        } as never);
        bodies.push(link);
        previous = link;
      }
      for (let i = 0; i < 200; i++) world.simulate();
      return bodies.flatMap((body) => [
        world.getPosition(body).x,
        world.getPosition(body).y,
        world.getAngle(body),
      ]);
    };
    expect(run()).toEqual(run());
  });
});
