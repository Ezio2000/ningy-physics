import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape, PolygonShape2, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";
import { jointErrors2, jointErrors3 } from "@ningy/physics-diagnostics";
import { createChain2, createChain3, createRagdoll } from "@ningy/physics-articulation";

const clock = () => 0;

describe("chains", () => {
  it("hangs a 3D chain from an anchor, keeps it connected and lets it sleep", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    const anchor = world.createBody({ type: "static", position: [0, 10, 0] });
    const chain = createChain3(world, {
      start: [0, 10, 0],
      end: [6, 10, 0],
      links: 12,
      radius: 0.1,
      attachStart: anchor,
      linearDamping: 0.5,
      angularDamping: 0.5,
    });
    expect(chain.bodies).toHaveLength(12);
    expect(chain.joints).toHaveLength(12);
    let drift = 0;
    for (let i = 0; i < 60 * 40; i++) {
      world.simulate();
      drift = Math.max(drift, jointErrors3(world).linear);
    }
    expect(drift).toBeLessThan(0.05);
    expect(world.getPosition(chain.bodies[11]!).y).toBeCloseTo(10 - 11.5 * 0.5, 1);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });

  it("holds a heavy end mass with sub-steps", () => {
    // A 100:1 mass ratio is the classic hard case for iterative solvers:
    // sub-steps keep the stretch small, a single step lets it sag.
    const stretch = (substeps: number) => {
      const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock, substeps });
      const anchor = world.createBody({ type: "static", position: [0, 5, 0] });
      const chain = createChain3(world, {
        start: [0, 5, 0],
        end: [0, 3, 0],
        links: 8,
        radius: 0.05,
        density: 100,
        attachStart: anchor,
      });
      const weight = world.createBody({ position: [0, 2.8, 0] });
      const sphereVolume = (4 / 3) * Math.PI * 0.2 ** 3;
      const linkMass = world.getMass(chain.bodies[0]!);
      world.createCollider(weight, {
        shape: new SphereShape(0.2),
        density: (100 * linkMass) / sphereVolume,
      });
      world.createJoint({
        type: "spherical",
        bodyA: chain.bodies[7]!,
        bodyB: weight,
        anchor: [0, 3, 0],
      });
      for (let i = 0; i < 120; i++) world.simulate();
      // Weight centre should sit 2.2 m below the anchor.
      return 5 - 2.2 - world.getPosition(weight).y;
    };
    expect(stretch(8)).toBeLessThan(0.02);
    expect(stretch(1)).toBeGreaterThan(stretch(8));
  });

  it("builds 2D chains and validates descriptors", () => {
    const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
    const left = world.createBody({ type: "static", position: [-4, 5] });
    const right = world.createBody({ type: "static", position: [4, 5] });
    // A slack bridge between two anchors.
    const bridge = createChain2(world, {
      start: [-4, 5],
      end: [4, 5],
      links: 16,
      radius: 0.1,
      attachStart: left,
      attachEnd: right,
    });
    expect(bridge.joints).toHaveLength(17);
    const plank = world.createBody({ position: [0, 6] });
    world.createCollider(plank, { shape: PolygonShape2.box(0.5, 0.2) });
    for (let i = 0; i < 240; i++) world.simulate();
    expect(jointErrors2(world).linear).toBeLessThan(0.02);
    // The plank rests on the bridge, which sags under it.
    expect(world.getPosition(plank).y).toBeGreaterThan(4);
    expect(world.getPosition(plank).y).toBeLessThan(5.5);
    expect(() =>
      createChain2(world, { start: [0, 0], end: [1, 0], links: 4, radius: 0.2 }),
    ).toThrow(ValidationError);
    expect(() =>
      createChain3(new PhysicsWorld3D({ clock }), {
        start: [0, 0, 0],
        end: [0, 0, 0],
        links: 2,
        radius: 0.1,
      }),
    ).toThrow(ValidationError);
  });
});

describe("ragdoll", () => {
  const drop = (substeps: number) => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock, substeps });
    const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(ground, { shape: new BoxShape({ x: 20, y: 0.5, z: 20 }) });
    const ragdoll = createRagdoll(world, {
      position: [0, 2, 0],
      linearDamping: 0.1,
      angularDamping: 0.5,
    });
    world.applyImpulse(ragdoll.bodies.torso, [0, 0, 30]);
    let worst = { linear: 0, angular: 0 };
    for (let i = 0; i < 60 * 12; i++) {
      world.simulate();
      const errors = jointErrors3(world);
      worst = {
        linear: Math.max(worst.linear, errors.linear),
        angular: Math.max(worst.angular, errors.angular),
      };
    }
    return { world, ragdoll, worst, final: jointErrors3(world) };
  };

  it("falls onto the ground, converges its joints and comes to rest", () => {
    // One sub-step: the impact stretches joints transiently (measured
    // 9 cm, 0.29 rad); they converge once the ragdoll lands.
    const { world, ragdoll, worst, final } = drop(1);
    expect(worst.linear).toBeLessThan(0.1);
    expect(worst.angular).toBeLessThan(0.3);
    expect(final.linear).toBeLessThan(1e-3);
    // Angular errors below the solver's angular slop (2°) are left alone.
    expect(final.angular).toBeLessThan((2 * Math.PI) / 180);
    for (const body of Object.values(ragdoll.bodies)) {
      const p = world.getPosition(body);
      expect(Number.isFinite(p.x + p.y + p.z)).toBe(true);
      expect(p.y).toBeGreaterThan(0);
      expect(p.y).toBeLessThan(0.6);
    }
    expect(world.statistics.awakeBodyCount).toBe(0);
    // Parts never touch each other: the only contacts are with the ground.
    expect(world.statistics.touchingContactCount).toBeLessThanOrEqual(11);
  });

  it("keeps impact stretch small with two sub-steps", () => {
    const { worst } = drop(2);
    expect(worst.linear).toBeLessThan(0.02);
    expect(worst.angular).toBeLessThan(0.15);
  });
});
