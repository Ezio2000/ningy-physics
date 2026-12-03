import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape, SphereShape } from "@ningy/physics-collision";
import type { BodyId } from "@ningy/physics-dynamics";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import { Joint3, PhysicsWorld3D } from "@ningy/physics-world";

const clock = () => 0;
const G = 10;

function fixedBody(world: PhysicsWorld3D, position: readonly [number, number, number] = [0, 0, 0]) {
  return world.createBody({ type: "static", position });
}

/** Times between successive upward zero crossings of `samples` taken every `dt`. */
function periods(samples: readonly number[], dt: number): number[] {
  const crossings: number[] = [];
  for (let i = 1; i < samples.length; i++) {
    const a = samples[i - 1]!;
    const b = samples[i]!;
    if (a < 0 && b >= 0) crossings.push((i - 1 + a / (a - b)) * dt);
  }
  return crossings.slice(1).map((t, i) => t - crossings[i]!);
}

/** Angle between the body's local x axis and the world x axis. */
function tilt(world: PhysicsWorld3D, body: BodyId): number {
  const q = world.getOrientation(body);
  const x = new Quaternion(q.x, q.y, q.z, q.w);
  // R·x̂ = first column of R.
  const cx = 1 - 2 * (x.y * x.y + x.z * x.z);
  return Math.acos(Math.min(1, cx));
}

describe("3D spherical and revolute joints", () => {
  it("swings a physical pendulum on a ball joint with the small-angle period", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock, timeStep: 1 / 240 });
    const pivot = fixedBody(world);
    const L = 1;
    const r = 0.1;
    const bob = world.createBody({ position: [L * Math.sin(0.05), -L * Math.cos(0.05), 0] });
    world.createCollider(bob, { shape: new SphereShape(r) });
    world.createJoint({ type: "spherical", bodyA: pivot, bodyB: bob, anchor: [0, 0, 0] });
    const samples: number[] = [];
    for (let i = 0; i < 240 * 8; i++) {
      world.simulate();
      samples.push(world.getPosition(bob).x);
    }
    // Solid sphere about the pivot: I = 2/5·mr² + mL².
    const expected = 2 * Math.PI * Math.sqrt((0.4 * r * r + L * L) / (G * L));
    const measured = periods(samples, 1 / 240);
    expect(measured.length).toBeGreaterThan(2);
    for (const period of measured) expect(period).toBeCloseTo(expected, 2);
    // Motion stays in the release plane.
    expect(Math.abs(world.getPosition(bob).z)).toBeLessThan(1e-9);
  });

  it("keeps a door on a vertical hinge level and lets it turn freely", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
    const frame = fixedBody(world);
    const door = world.createBody({ position: [0.5, 0, 0] });
    world.createCollider(door, { shape: new BoxShape({ x: 0.5, y: 1, z: 0.05 }) });
    const hinge = world.createJoint({
      type: "revolute",
      bodyA: frame,
      bodyB: door,
      anchor: [0, 0, 0],
      axis: [0, 1, 0],
    });
    world.applyImpulse(door, [0, 0, -50], [1, 0, 0]);
    let sag = 0;
    for (let i = 0; i < 120; i++) {
      world.simulate();
      sag = Math.max(sag, Math.abs(world.getPosition(door).y));
    }
    expect(sag).toBeLessThan(0.005);
    // The impulse at the edge turned the door about +y.
    expect(world.getJointAngle(hinge)).toBeGreaterThan(0.5);
    const w = world.getAngularVelocity(door);
    expect(Math.abs(w.x) + Math.abs(w.z)).toBeLessThan(1e-3);
    // The hinge carries the weight.
    const force = world.getJointForce(hinge);
    expect(Math.abs(force.y / (world.getMass(door) * G) - 1)).toBeLessThan(0.02);
  });

  it("stops a hinged bar at its limit and drives a wheel with its motor", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
    const pivot = fixedBody(world);
    const bar = world.createBody({ position: [1, 0, 0] });
    world.createCollider(bar, { shape: new BoxShape({ x: 1, y: 0.05, z: 0.05 }) });
    const hinge = world.createJoint({
      type: "revolute",
      bodyA: pivot,
      bodyB: bar,
      anchor: [0, 0, 0],
      axis: [0, 0, 1],
      limits: { lower: -Math.PI / 4, upper: Math.PI / 4 },
    });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getJointAngle(hinge)).toBeGreaterThan(-Math.PI / 4 - 0.04);
    expect(world.getJointAngle(hinge)).toBeLessThan(-Math.PI / 4 + 0.01);
    // Weight moment about the pivot: m·g·L/2·cos 45°.
    const moment = world.getMass(bar) * G * Math.cos(Math.PI / 4);
    expect(Math.abs(world.getJointTorque(hinge).z / moment - 1)).toBeLessThan(1e-2);

    const spin = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const axle = fixedBody(spin);
    const wheel = spin.createBody();
    spin.createCollider(wheel, { shape: new SphereShape(0.5) });
    const motor = spin.createJoint({
      type: "revolute",
      bodyA: axle,
      bodyB: wheel,
      anchor: [0, 0, 0],
      axis: [1, 1, 0],
      motor: { speed: 3, maxForce: 1e4 },
    });
    for (let i = 0; i < 30; i++) spin.simulate();
    const w = spin.getAngularVelocity(wheel);
    expect(w.x).toBeCloseTo(3 / Math.SQRT2, 6);
    expect(w.y).toBeCloseTo(3 / Math.SQRT2, 6);
    expect(w.z).toBeCloseTo(0, 6);
    spin.setJointMotor(motor, undefined);
    spin.simulate();
    expect(spin.getJointTorque(motor).length()).toBeLessThan(1e-9);
  });

  it("keeps a swinging rope of ball joints connected, then lets it hang and sleep", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
    let previous = fixedBody(world, [0, 10, 0]);
    const links: BodyId[] = [];
    const n = 15;
    for (let i = 0; i < n; i++) {
      const link = world.createBody({
        position: [0.25 + i * 0.5, 10, 0],
        linearDamping: 0.5,
        angularDamping: 0.5,
      });
      world.createCollider(link, {
        shape: new BoxShape({ x: 0.25, y: 0.05, z: 0.05 }),
        density: 20,
      });
      world.createJoint({
        type: "spherical",
        bodyA: previous,
        bodyB: link,
        anchor: [i * 0.5, 10, 0],
      });
      links.push(link);
      previous = link;
    }
    for (let i = 0; i < 60 * 30; i++) world.simulate();
    expect(world.getPosition(links[n - 1]!).y).toBeCloseTo(10 - (n - 0.5) * 0.5, 1);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });
});

describe("3D prismatic, fixed and distance joints", () => {
  it("slides along its axis only and stops at its limits", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
    const rail = fixedBody(world);
    const slider = world.createBody();
    world.createCollider(slider, { shape: new BoxShape({ x: 0.2, y: 0.2, z: 0.2 }) });
    const axis = [Math.cos(Math.PI / 3), Math.sin(Math.PI / 3), 0] as const;
    const joint = world.createJoint({
      type: "prismatic",
      bodyA: rail,
      bodyB: slider,
      anchor: [0, 0, 0],
      axis,
      limits: { lower: -1, upper: 1 },
    });
    world.applyImpulse(slider, [0, 0, 30], [0.2, 0.2, 0]);
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getJointTranslation(joint)).toBeGreaterThan(-1 - 0.01);
    expect(world.getJointTranslation(joint)).toBeLessThan(-1 + 0.01);
    const p = world.getPosition(slider);
    expect(Math.abs(p.x * -axis[1] + p.y * axis[0])).toBeLessThan(0.01);
    expect(Math.abs(p.z)).toBeLessThan(0.01);
    expect(tilt(world, slider)).toBeLessThan(0.01);
  });

  it("holds a welded cantilever rigidly, or softly with springs", () => {
    const sag = (angularHertz: number) => {
      const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
      const wall = fixedBody(world);
      const beam = world.createBody({ position: [1, 0, 0] });
      world.createCollider(beam, { shape: new BoxShape({ x: 1, y: 0.1, z: 0.1 }) });
      world.createJoint({
        type: "fixed",
        bodyA: wall,
        bodyB: beam,
        anchor: [0, 0, 0],
        angularSpring: { hertz: angularHertz, dampingRatio: 1 },
      });
      for (let i = 0; i < 120; i++) world.simulate();
      return tilt(world, beam);
    };
    expect(sag(0)).toBeLessThan(0.01);
    expect(sag(2)).toBeGreaterThan(0.05);
  });

  it("welds the free rotation axis of a body with locked axes", () => {
    const spin = (orientation: Quaternion) => {
      const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
      const wall = fixedBody(world);
      const ball = world.createBody({
        orientation,
        lockRotation: { x: true, y: true },
        angularDamping: 0,
      });
      world.createCollider(ball, { shape: new SphereShape(1) });
      world.createJoint({ type: "fixed", bodyA: wall, bodyB: ball, anchor: [0, 0, 0] });
      // The free axis is the body's local z; a solid unit sphere has I = 0.4·m.
      const axis = new Vector3(0, 0, 1).applyQuaternion(orientation);
      const momentum = 0.4 * world.getMass(ball);
      world.applyAngularImpulse(ball, [axis.x * momentum, axis.y * momentum, axis.z * momentum]);
      for (let i = 0; i < 60; i++) world.simulate();
      const w = world.getAngularVelocity(ball);
      return Math.hypot(w.x, w.y, w.z);
    };
    expect(spin(new Quaternion())).toBeLessThan(1e-6);
    // Tilted, the locked axes are no longer world axes.
    const axis = new Vector3(1, 2, 3);
    axis.normalize();
    expect(spin(new Quaternion().setFromAxisAngle(axis, 0.7))).toBeLessThan(1e-6);
  });

  it("holds a rigid length and oscillates on a spring at its frequency", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock, timeStep: 1 / 240 });
    const pivot = fixedBody(world);
    const bob = world.createBody({ position: [1, -1, 1] });
    world.createCollider(bob, { shape: new SphereShape(0.1) });
    world.createJoint({
      type: "distance",
      bodyA: pivot,
      bodyB: bob,
      anchorA: [0, 0, 0],
      anchorB: [1, -1, 1],
    });
    world.setLinearVelocity(bob, [0, 0, -1]);
    let drift = 0;
    for (let i = 0; i < 240 * 3; i++) {
      world.simulate();
      const p = world.getPosition(bob);
      drift = Math.max(drift, Math.abs(Math.hypot(p.x, p.y, p.z) - Math.sqrt(3)));
    }
    expect(drift).toBeLessThan(0.005);

    const spring = new PhysicsWorld3D({ gravity: [0, 0, 0], clock, timeStep: 1 / 240 });
    const wall = fixedBody(spring);
    const mass = spring.createBody({ position: [0, 0, 1.2] });
    spring.createCollider(mass, { shape: new SphereShape(0.1) });
    spring.createJoint({
      type: "distance",
      bodyA: wall,
      bodyB: mass,
      anchorA: [0, 0, 0],
      anchorB: [0, 0, 1.2],
      length: 1,
      spring: { hertz: 2 },
    });
    const samples: number[] = [];
    for (let i = 0; i < 240 * 3; i++) {
      spring.simulate();
      samples.push(spring.getPosition(mass).z - 1);
    }
    const measured = periods(samples, 1 / 240);
    expect(measured.length).toBeGreaterThan(3);
    for (const period of measured) expect(Math.abs(period - 0.5)).toBeLessThan(0.005);
  });

  it("drops the rigid impulse when limits or a spring take over", () => {
    for (const relax of ["limits", "spring"] as const) {
      const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
      const pivot = fixedBody(world);
      const bob = world.createBody({
        position: [1, 0, 0],
        linearVelocity: [1, 0, 0],
        linearDamping: 0,
      });
      world.createCollider(bob, { shape: new SphereShape(0.1) });
      const joint = world.createJoint({
        type: "distance",
        bodyA: pivot,
        bodyB: bob,
        anchorA: [0, 0, 0],
        anchorB: [1, 0, 0],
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

  it("drags a body to a moving target", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const box = world.createBody();
    world.createCollider(box, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    const mouse = world.createJoint({
      type: "mouse",
      body: box,
      target: [0.5, 0.5, 0.5],
      maxForce: 1e5,
    });
    world.setMouseTarget(mouse, [3, 2, 1]);
    for (let i = 0; i < 240; i++) world.simulate();
    // The grabbed corner reaches the target.
    const p = world.getPosition(box);
    const q = world.getOrientation(box);
    const corner = new Quaternion(q.x, q.y, q.z, q.w);
    const c = { x: 0.5, y: 0.5, z: 0.5 };
    const tx = 2 * (corner.y * c.z - corner.z * c.y);
    const ty = 2 * (corner.z * c.x - corner.x * c.z);
    const tz = 2 * (corner.x * c.y - corner.y * c.x);
    const wx = c.x + corner.w * tx + corner.y * tz - corner.z * ty;
    const wy = c.y + corner.w * ty + corner.z * tx - corner.x * tz;
    const wz = c.z + corner.w * tz + corner.x * ty - corner.y * tx;
    expect(Math.hypot(p.x + wx - 3, p.y + wy - 2, p.z + wz - 1)).toBeLessThan(0.01);
  });
});

describe("3D joint lifecycle", () => {
  it("filters collision, cascades with bodies, validates and stays deterministic", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const a = world.createBody();
    world.createCollider(a, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    const b = world.createBody({ position: [0.8, 0, 0] });
    world.createCollider(b, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    world.simulate();
    expect(world.statistics.touchingContactCount).toBe(1);
    const joint = world.createJoint({ type: "fixed", bodyA: a, bodyB: b, anchor: [0.4, 0, 0] });
    world.simulate();
    expect(world.statistics.touchingContactCount).toBe(0);
    expect(world.ecs.query({ all: [Joint3] }).collect()).toEqual([joint]);
    expect(() => world.setJointLimits(joint, { lower: 0, upper: 1 })).toThrow(ValidationError);
    expect(() => world.getJointAngle(joint)).toThrow(ValidationError);
    expect(() =>
      world.createJoint({
        type: "revolute",
        bodyA: a,
        bodyB: b,
        anchor: [0, 0, 0],
        axis: [0, 0, 0],
      }),
    ).toThrow(ValidationError);
    expect(() =>
      world.createJoint({ type: "spherical", bodyA: a, bodyB: a, anchor: [0, 0, 0] }),
    ).toThrow(ValidationError);
    world.destroyBody(a);
    expect(world.hasJoint(joint)).toBe(false);

    const run = () => {
      const w = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
      let previous = fixedBody(w, [0, 5, 0]);
      const bodies: BodyId[] = [];
      for (let i = 0; i < 8; i++) {
        const link = w.createBody({ position: [0.5 + i, 5, 0.1 * i] });
        w.createCollider(link, { shape: new BoxShape({ x: 0.5, y: 0.1, z: 0.1 }) });
        const types = ["spherical", "revolute", "fixed", "prismatic"] as const;
        const type = types[i % 4]!;
        w.createJoint(
          type === "revolute" || type === "prismatic"
            ? { type, bodyA: previous, bodyB: link, anchor: [i, 5, 0.1 * i], axis: [0, 0, 1] }
            : { type, bodyA: previous, bodyB: link, anchor: [i, 5, 0.1 * i] },
        );
        bodies.push(link);
        previous = link;
      }
      for (let i = 0; i < 120; i++) w.simulate();
      return bodies.flatMap((body) => {
        const p = w.getPosition(body);
        const q = w.getOrientation(body);
        return [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
      });
    };
    const first = run();
    expect(first.every(Number.isFinite)).toBe(true);
    expect(first).toEqual(run());
  });
});
