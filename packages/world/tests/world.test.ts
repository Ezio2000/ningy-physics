import { describe, expect, it } from "vitest";
import { ContractError, ValidationError } from "@ningy/physics-core";
import { BoxShape, CapsuleShape, SphereShape } from "@ningy/physics-collision";
import { defineObjectComponent } from "@ningy/physics-ecs";
import { solverSchema } from "@ningy/physics-solver";
import { UniformAccelerationField3 } from "@ningy/physics-dynamics";
import { PhysicsWorld3D, RigidBody3, STAGE } from "@ningy/physics-world";

const fixedClock = () => 0;

function createGround(
  world: PhysicsWorld3D,
  options: { friction?: number; restitution?: number } = {},
) {
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 50, y: 0.5, z: 50 }), ...options });
  return ground;
}

describe("PhysicsWorld3D basics", () => {
  it("integrates free fall with fixed steps", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], timeStep: 1 / 60, clock: fixedClock });
    const body = world.createBody({ position: [0, 100, 0] });
    world.createCollider(body, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 60; i++) world.simulate();
    const dt = 1 / 60;
    expect(world.getPosition(body).y).toBeCloseTo(100 - (10 * dt * dt * 60 * 61) / 2, 9);
    expect(world.getLinearVelocity(body).y).toBeCloseTo(-10, 9);
  });

  it("accumulates frame time into whole fixed steps", () => {
    const world = new PhysicsWorld3D({ timeStep: 0.01, maxStepsPerFrame: 5, clock: fixedClock });
    expect(world.step(0.035)).toBe(3);
    expect(world.interpolationAlpha).toBeCloseTo(0.5, 9);
    expect(world.step(0.015)).toBe(2);
    expect(world.step(0.2)).toBe(5);
    expect(world.statistics.stepCount).toBe(10);
    world.configure({ timeScale: 0 });
    expect(world.step(0.1)).toBe(0);
  });

  it("derives mass from colliders and moves the centre of mass", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    const body = world.createBody({ position: [1, 2, 3] });
    world.createCollider(body, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }), density: 2 });
    world.createCollider(body, {
      shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }),
      density: 2,
      position: [1, 0, 0],
    });
    expect(world.getMass(body)).toBeCloseTo(4, 12);
    expect(world.getCenterOfMass(body).x).toBeCloseTo(1.5, 12);
    expect(world.getPosition(body).x).toBeCloseTo(1, 12);
    world.configureCollider(world.getBodyColliders(body)[1]!, { density: 6 });
    expect(world.getMass(body)).toBeCloseTo(8, 12);
  });

  it("leaves nothing behind when a descriptor is rejected", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    const body = world.createBody();
    const entities = world.ecs.entityCount;
    expect(() => world.createBody({ linearDamping: -1 })).toThrow(ValidationError);
    expect(() => world.createBody({ linearVelocity: [Number.NaN, 0, 0] })).toThrow(ValidationError);
    expect(() => world.createCollider(body, { shape: new SphereShape(1), friction: -1 })).toThrow(
      ValidationError,
    );
    expect(() => world.createCollider(body, { shape: new SphereShape(1), layer: 0.5 })).toThrow(
      ValidationError,
    );
    expect(world.ecs.entityCount).toBe(entities);
    const saved = world.saveState();
    world.loadState(structuredClone(saved));
  });

  it("validates inputs at the API boundary", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    expect(() => world.createBody({ position: [0, Number.NaN, 0] })).toThrow(ValidationError);
    expect(() => world.createBody({ orientation: [0, 0, 0, 0] })).toThrow(ValidationError);
    expect(() => world.configure({ solver: { velocityIterations: 0 } })).toThrow(ValidationError);
    expect(() => new SphereShape(-1)).toThrow(ValidationError);
    const ground = createGround(world);
    expect(() => world.setLinearVelocity(ground, [1, 0, 0])).toThrow(ValidationError);
    expect(() => world.step(-1)).toThrow(ValidationError);
  });
});

describe("contact behaviour", () => {
  it("bounces with a rebound height close to e²·h", () => {
    const world = new PhysicsWorld3D({
      gravity: [0, -10, 0],
      timeStep: 1 / 240,
      clock: fixedClock,
    });
    createGround(world, { restitution: 0.8 });
    const ball = world.createBody({ position: [0, 5.5, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.5), restitution: 0.8 });
    let bounced = false;
    let apex = 0;
    for (let i = 0; i < 240 * 3; i++) {
      world.simulate();
      const v = world.getLinearVelocity(ball).y;
      if (v > 0) bounced = true;
      if (bounced) apex = Math.max(apex, world.getPosition(ball).y - 0.5);
    }
    expect(bounced).toBe(true);
    expect(apex).toBeGreaterThan(0.64 * 5 * 0.95);
    expect(apex).toBeLessThan(0.64 * 5 * 1.05);
  });

  function stack(height: number, options: ConstructorParameters<typeof PhysicsWorld3D>[0] = {}) {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock, ...options });
    createGround(world);
    const boxes = [];
    for (let i = 0; i < height; i++) {
      const box = world.createBody({ position: [0, 0.5 + i, 0] });
      world.createCollider(box, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
      boxes.push(box);
    }
    let drift = 0;
    for (let i = 0; i < 60 * 6; i++) {
      world.simulate();
      const top = world.getPosition(boxes[height - 1]!);
      drift = Math.max(drift, Math.hypot(top.x, top.z));
    }
    return { world, boxes, drift, top: world.getPosition(boxes[height - 1]!) };
  }

  it("keeps an eight-box stack standing with default settings and lets it sleep", () => {
    const { world, boxes, drift, top } = stack(8);
    expect(drift).toBeLessThan(0.03);
    expect(top.y).toBeGreaterThan(7.5 - 8 * 0.005);
    expect(boxes.every((box) => !world.isAwake(box))).toBe(true);
    expect(world.statistics.awakeBodyCount).toBe(0);
  });

  it("keeps a twelve-box stack standing with the stable-stacking preset", () => {
    const { drift, top } = stack(12, { preset: "stable-stacking" });
    expect(drift).toBeLessThan(0.02);
    expect(top.y).toBeGreaterThan(11.5 - 12 * 0.005);
  });

  it("wakes a sleeping body when struck and reports contact events", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    createGround(world);
    const resting = world.createBody({ position: [0, 0.5, 0] });
    const restingCollider = world.createCollider(resting, {
      shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }),
    });
    for (let i = 0; i < 120 && world.isAwake(resting); i++) world.simulate();
    expect(world.isAwake(resting)).toBe(false);
    const ball = world.createBody({
      position: [-3, 0.5, 0],
      linearVelocity: [6, 0, 0],
      gravityFactor: 0,
    });
    const ballCollider = world.createCollider(ball, { shape: new SphereShape(0.25) });
    let began = false;
    for (let i = 0; i < 60; i++) {
      world.simulate();
      began ||= world.contactBegan.some(
        (e) =>
          (e.colliderA === ballCollider && e.colliderB === restingCollider) ||
          (e.colliderB === ballCollider && e.colliderA === restingCollider),
      );
    }
    expect(began).toBe(true);
    expect(world.getPosition(resting).x).toBeGreaterThan(0.01);
  });

  it("lets a kinematic body push dynamic bodies", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    createGround(world);
    const pusher = world.createBody({
      type: "kinematic",
      position: [-2, 0.5, 0],
      linearVelocity: [1, 0, 0],
    });
    world.createCollider(pusher, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    const crate = world.createBody({ position: [0, 0.5, 0] });
    world.createCollider(crate, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.getPosition(pusher).x).toBeCloseTo(1, 9);
    expect(world.getPosition(crate).x).toBeGreaterThan(1.9);
  });

  it("supports capsules resting on boxes", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    createGround(world);
    const capsule = world.createBody({
      position: [0, 1, 0],
      orientation: [0, 0, Math.SQRT1_2, Math.SQRT1_2],
    });
    world.createCollider(capsule, { shape: new CapsuleShape(0.5, 0.25) });
    for (let i = 0; i < 240; i++) world.simulate();
    expect(world.getPosition(capsule).y).toBeCloseTo(0.25, 1);
    expect(world.getAngularVelocity(capsule).length()).toBeLessThan(0.05);
  });
});

describe("static geometry placed onto sleeping bodies", () => {
  it("wakes the bodies a new or teleported static collider overlaps", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock: fixedClock });
    const ball = world.createBody({ position: [0, 0, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 120; i++) world.simulate();
    expect(world.isAwake(ball)).toBe(false);
    const wall = world.createBody({ type: "static", position: [0.8, 0, 0] });
    world.createCollider(wall, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 60; i++) world.simulate();
    expect(world.getPosition(ball).x).toBeLessThan(-0.15);
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.isAwake(ball)).toBe(false);
    const x = world.getPosition(ball).x;
    world.setPosition(wall, [x + 0.8, 0, 0]);
    for (let i = 0; i < 60; i++) world.simulate();
    expect(world.getPosition(ball).x).toBeLessThan(x - 0.15);
  });
});

describe("runtime configuration", () => {
  it("applies world, body and group overrides at the next step", () => {
    const world = new PhysicsWorld3D({
      gravity: [0, -10, 0],
      clock: fixedClock,
      sleep: { enabled: false },
    });
    const floating = world.createBody({ position: [0, 0, 0], gravityFactor: 0 });
    const grouped = world.createBody({ position: [5, 0, 0], group: "debris" });
    const plain = world.createBody({ position: [10, 0, 0] });
    world.configureGroup("debris", { gravityFactor: 2 });
    world.simulate();
    expect(world.getLinearVelocity(floating).y).toBe(0);
    expect(world.getLinearVelocity(grouped).y).toBeCloseTo(-20 / 60, 12);
    expect(world.getLinearVelocity(plain).y).toBeCloseTo(-10 / 60, 12);
    world.configure({ gravity: [0, 0, 0] });
    world.configureBody(floating, { gravityFactor: 1 });
    world.simulate();
    expect(world.getLinearVelocity(plain).y).toBeCloseTo(-10 / 60, 12);
  });

  it("wakes sleeping bodies when gravity or their gravity factor changes", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock: fixedClock });
    const a = world.createBody({ position: [0, 5, 0] });
    world.createCollider(a, { shape: new SphereShape(0.5) });
    const b = world.createBody({ position: [5, 5, 0], gravityFactor: 0 });
    world.createCollider(b, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 120; i++) world.simulate();
    expect(world.isAwake(a) || world.isAwake(b)).toBe(false);
    world.configure({ gravity: [0, -10, 0] });
    world.simulate();
    expect(world.getLinearVelocity(a).y).toBeCloseTo(-10 / 60, 12);
    for (let i = 0; i < 120; i++) world.simulate();
    expect(world.isAwake(b)).toBe(false);
    world.configureBody(b, { gravityFactor: 1 });
    world.simulate();
    expect(world.getLinearVelocity(b).y).toBeCloseTo(-10 / 60, 12);
  });

  it("applies presets, system overrides and snapshots", () => {
    const world = new PhysicsWorld3D({ preset: "performance", clock: fixedClock });
    expect(world.configuration.resolve(solverSchema).velocityIterations).toBe(4);
    world.configureSystem("solver", { velocityIterations: 12 });
    expect(world.configuration.resolve(solverSchema, { system: "solver" }).velocityIterations).toBe(
      12,
    );
    const snapshot = world.configuration.snapshot();
    world.applyPreset("high-precision");
    world.configure({ substeps: 3 });
    world.configuration.restore(snapshot);
    expect(world.configuration.activePresets).toEqual(["performance"]);
    expect(world.configuration.resolve(solverSchema, { system: "solver" }).velocityIterations).toBe(
      12,
    );
    expect(() => world.applyPreset("unknown")).toThrow(ValidationError);
  });
});

describe("lifecycle", () => {
  it("destroys colliders and contacts with their body, through the API or the ECS", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    createGround(world);
    const a = world.createBody({ position: [0, 0.5, 0] });
    const collider = world.createCollider(a, { shape: new SphereShape(0.5) });
    const b = world.createBody({ position: [3, 0.5, 0] });
    world.createCollider(b, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 10; i++) world.simulate();
    expect(world.statistics.touchingContactCount).toBe(2);
    world.destroyBody(a);
    expect(world.hasCollider(collider)).toBe(false);
    expect(() => world.getPosition(a)).toThrow(RangeError);
    world.ecs.despawn(b);
    expect(world.colliders.size).toBe(1);
    world.simulate();
    expect(world.statistics.contactCount).toBe(0);
    expect(world.broadPhase.proxyCount).toBe(1);
  });

  it("rejects structural changes during a step and after disposal", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    const body = world.createBody();
    world.pipeline.add({
      name: "test.mutator",
      after: [STAGE.forces],
      run: () => {
        expect(() => world.createBody()).toThrow(ContractError);
        expect(() => world.destroyBody(body)).toThrow(ContractError);
      },
    });
    world.simulate();
    world.dispose();
    expect(() => world.step(1)).toThrow(ContractError);
  });
});

describe("sleep", () => {
  it("keeps an explicitly sleeping body asleep until disturbed", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    const body = world.createBody({ position: [0, 5, 0] });
    world.createCollider(body, { shape: new SphereShape(0.5) });
    world.putToSleep(body);
    for (let i = 0; i < 10; i++) world.simulate();
    expect(world.isAwake(body)).toBe(false);
    expect(world.getPosition(body).y).toBe(5);
  });
  it("keeps moving bodies awake when timeToSleep is 0", () => {
    const world = new PhysicsWorld3D({
      gravity: [0, -10, 0],
      sleep: { timeToSleep: 0 },
      clock: fixedClock,
    });
    const body = world.createBody({ position: [0, 5, 0] });
    world.createCollider(body, { shape: new SphereShape(0.5) });
    world.simulate();
    expect(world.isAwake(body)).toBe(true);
    world.putToSleep(body);
    world.simulate();
    expect(world.isAwake(body)).toBe(false);
  });

  it("lets bodies resting on a still kinematic platform sleep", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    const platform = world.createBody({ type: "kinematic", position: [0, -0.5, 0] });
    world.createCollider(platform, { shape: new BoxShape({ x: 5, y: 0.5, z: 5 }) });
    const box = world.createBody({ position: [0, 0.5, 0] });
    world.createCollider(box, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    for (let i = 0; i < 180; i++) world.simulate();
    expect(world.isAwake(box)).toBe(false);
    world.setLinearVelocity(platform, [1, 0, 0]);
    world.simulate();
    expect(world.isAwake(box)).toBe(true);
  });
});

describe("sleeping bodies losing support", () => {
  function sleepingOnGround() {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
    const ground = createGround(world);
    const ball = world.createBody({ position: [0, 0.5, 0] });
    world.createCollider(ball, { shape: new SphereShape(0.5) });
    for (let i = 0; i < 120 && world.isAwake(ball); i++) world.simulate();
    expect(world.isAwake(ball)).toBe(false);
    return { world, ground, ball };
  }

  it("wakes when the supporting body is destroyed", () => {
    const { world, ground, ball } = sleepingOnGround();
    world.destroyBody(ground);
    for (let i = 0; i < 10; i++) world.simulate();
    expect(world.getPosition(ball).y).toBeLessThan(0.4);
  });

  it("wakes when the supporting body is teleported away", () => {
    const { world, ground, ball } = sleepingOnGround();
    world.setPosition(ground, [0, -100, 0]);
    for (let i = 0; i < 10; i++) world.simulate();
    expect(world.getPosition(ball).y).toBeLessThan(0.4);
  });
});

describe("forces across substeps", () => {
  function pushedVelocity(substeps: number, field: boolean): number {
    const world = new PhysicsWorld3D({
      gravity: [0, 0, 0],
      timeStep: 0.1,
      substeps,
      body: { linearDamping: 0, angularDamping: 0 },
      clock: fixedClock,
    });
    const body = world.createBody();
    world.createCollider(body, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
    if (field) world.forceFields.push(new UniformAccelerationField3({ x: 10, y: 0, z: 0 }));
    else world.applyForce(body, [10 * world.getMass(body), 0, 0]);
    world.simulate();
    return world.getLinearVelocity(body).x;
  }

  it("applies API forces and force fields for the whole fixed step", () => {
    for (const substeps of [1, 2, 4]) {
      expect(pushedVelocity(substeps, false)).toBeCloseTo(1, 12);
      expect(pushedVelocity(substeps, true)).toBeCloseTo(1, 12);
    }
  });
});

describe("deferred structural changes", () => {
  it("applies commands queued by stages after the substep", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock: fixedClock });
    const doomed = world.createBody({ position: [0, 0, 0] });
    world.createCollider(doomed, { shape: new SphereShape(0.5) });
    const neighbour = world.createBody({ position: [0.9, 0, 0] });
    world.createCollider(neighbour, { shape: new SphereShape(0.5) });
    const bystander = world.createBody({ position: [100, 0, 0] });
    world.createCollider(bystander, { shape: new SphereShape(0.5) });
    world.pipeline.add({
      name: "test.despawner",
      after: [STAGE.prepareConstraints],
      before: [STAGE.solveVelocities],
      run: () => {
        if (world.ecs.isAlive(doomed)) world.ecs.commands.despawn(doomed);
      },
    });
    world.simulate();
    expect(world.ecs.isAlive(doomed)).toBe(false);
    for (let i = 0; i < 10; i++) world.simulate();
    expect(world.getPosition(bystander).x).toBe(100);
    expect(world.getLinearVelocity(bystander).x).toBe(0);
  });
});

describe("queries, ECS integration and determinism", () => {
  it("ray casts against colliders", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    createGround(world);
    const target = world.createBody({ type: "static", position: [0, 2, 5] });
    world.createCollider(target, { shape: new SphereShape(1) });
    const hit = world.raycast([0, 2, -5], [0, 0, 1], 100);
    expect(hit?.body).toBe(target);
    expect(hit?.distance).toBeCloseTo(9, 12);
    const down = world.raycast([0, 5, 0], [0, -1, 0], 100);
    expect(down?.point.y).toBeCloseTo(0, 12);
  });

  it("applies a runtime broad-phase margin and covers the speculative distance", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    world.configure({ collision: { aabbMargin: 0.5 } });
    world.simulate();
    world.simulate();
    expect(world.broadPhase.margin).toBe(0.5);
    const restored = new PhysicsWorld3D({ clock: fixedClock });
    restored.loadState(world.saveState());
    expect(restored.broadPhase.margin).toBe(0.5);
  });

  it("keeps speculative contacts when the margin is below the speculative distance", () => {
    const world = new PhysicsWorld3D({
      gravity: [0, 0, 0],
      timeStep: 0.1,
      collision: { aabbMargin: 0, speculativeDistance: 0.02 },
      clock: fixedClock,
    });
    const wall = world.createBody({ type: "static" });
    world.createCollider(wall, { shape: new SphereShape(1) });
    const ball = world.createBody({ position: [2.01, 0, 0], linearVelocity: [-0.2, 0, 0] });
    world.createCollider(ball, { shape: new SphereShape(1) });
    world.simulate();
    expect(world.statistics.contactCount).toBe(1);
    expect(world.getPosition(ball).x).toBeGreaterThanOrEqual(2 - 1e-6);
  });

  it("queries the collider poses of the last step", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], timeStep: 0.1, clock: fixedClock });
    const mover = world.createBody({ type: "kinematic", linearVelocity: [100, 0, 0] });
    world.createCollider(mover, { shape: new SphereShape(0.5) });
    world.simulate();
    expect(world.getPosition(mover).x).toBeCloseTo(10, 12);
    expect(world.raycast([10, 5, 0], [0, -1, 0], 10)?.body).toBe(mover);
    expect(world.raycast([0, 5, 0], [0, -1, 0], 10)).toBeUndefined();
  });

  it("joins physics bodies with user components through ECS queries", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    const Health = defineObjectComponent<number>("Health");
    const player = world.createBody();
    world.createBody();
    world.ecs.add(player, Health, 100);
    expect(world.ecs.query({ all: [RigidBody3, Health] }).collect()).toEqual([player]);
  });

  it("runs extension stages in declared order", () => {
    const world = new PhysicsWorld3D({ clock: fixedClock });
    const order: string[] = [];
    world.pipeline.add({
      name: "test.after-sleep",
      after: [STAGE.sleep],
      before: [STAGE.finalize],
      run: () => order.push("custom"),
    });
    world.pipeline.add({
      name: "test.observer",
      after: [STAGE.finalize],
      run: () => order.push("end"),
    });
    world.simulate();
    expect(order).toEqual(["custom", "end"]);
  });

  it("produces bit-identical results for identical inputs", () => {
    const run = () => {
      const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: fixedClock });
      createGround(world);
      const bodies = [];
      for (let i = 0; i < 20; i++) {
        const body = world.createBody({
          position: [Math.sin(i) * 2, 1 + i * 0.6, Math.cos(i * 1.3) * 2],
          orientation: [0, Math.sin(i), 0, Math.cos(i)],
        });
        world.createCollider(body, {
          shape:
            i % 3 === 0
              ? new SphereShape(0.3)
              : i % 3 === 1
                ? new BoxShape({ x: 0.3, y: 0.2, z: 0.4 })
                : new CapsuleShape(0.3, 0.2),
        });
        bodies.push(body);
      }
      for (let i = 0; i < 200; i++) world.simulate();
      return bodies.flatMap((b) => {
        const p = world.getPosition(b);
        const q = world.getOrientation(b);
        return [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
      });
    };
    expect(run()).toEqual(run());
  });
});
