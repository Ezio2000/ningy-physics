import { describe, expect, it } from "vitest";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import { ContractError, ValidationError } from "@ningy/physics-core";
import {
  BoxShape,
  CapsuleShape,
  CapsuleShape2,
  CircleShape2,
  ConvexHullShape,
  PolygonShape2,
  SphereShape,
} from "@ningy/physics-collision";
import type { BodyId } from "@ningy/physics-dynamics";
import {
  PhysicsWorld2D,
  PhysicsWorld3D,
  type PhysicsWorldState,
  RollbackSession,
  decodeWorldState,
  encodeWorldState,
  replay,
} from "@ningy/physics-world";

const clock = () => 0;

/** A 3D scene with stacks, mixed shapes, joints, a kinematic paddle and sleeping. */
function scene3(): { world: PhysicsWorld3D; bodies: BodyId[] } {
  const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 20, y: 0.5, z: 20 }) });
  const bodies: BodyId[] = [];
  const box = new BoxShape({ x: 0.5, y: 0.5, z: 0.5 });
  for (let level = 0; level < 5; level++) {
    for (let i = 0; i <= 4 - level; i++) {
      const body = world.createBody({ position: [i - (4 - level) / 2, 0.5 + level, 0] });
      world.createCollider(body, { shape: box });
      bodies.push(body);
    }
  }
  const rock = world.createBody({ position: [4, 3, 0.3] });
  world.createCollider(rock, {
    shape: new ConvexHullShape([
      1, 0, 0, -1, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 1, 0, 0, -1, 0.3, 0.4, 0.5,
    ]),
  });
  const ball = world.createBody({ position: [-4, 5, 0] });
  world.createCollider(ball, { shape: new SphereShape(0.4) });
  const pill = world.createBody({ position: [-2, 6, 1] });
  world.createCollider(pill, {
    shape: new CapsuleShape(0.4, 0.2),
    position: [0, 0.1, 0],
  });
  world.createCollider(pill, {
    shape: new SphereShape(0.25),
    position: [0, -0.5, 0],
  });
  bodies.push(rock, ball, pill);
  // A pendulum chain of capsules with revolute and spherical joints.
  let previous = world.createBody({ type: "static", position: [8, 6, 0] });
  for (let i = 0; i < 4; i++) {
    const link = world.createBody({ position: [8 + 0.6 * (i + 1), 6, 0] });
    world.createCollider(link, {
      shape: new CapsuleShape(0.2, 0.08),
      orientation: new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2),
    });
    const anchor: [number, number, number] = [8 + 0.6 * i + 0.3, 6, 0];
    if (i % 2 === 0) {
      world.createJoint({
        type: "revolute",
        bodyA: previous,
        bodyB: link,
        anchor,
        axis: [0, 0, 1],
      });
    } else {
      world.createJoint({ type: "spherical", bodyA: previous, bodyB: link, anchor });
    }
    previous = link;
    bodies.push(link);
  }
  const paddle = world.createBody({
    type: "kinematic",
    position: [-8, 0.5, 0],
    linearVelocity: [2, 0, 0],
  });
  world.createCollider(paddle, { shape: new BoxShape({ x: 0.2, y: 0.5, z: 1 }) });
  return { world, bodies };
}

/** Deterministic inputs applied before step k. */
function input3(world: PhysicsWorld3D, bodies: BodyId[], k: number): void {
  if (k % 7 === 0) {
    const body = bodies[k % bodies.length]!;
    if (world.hasBody(body)) world.applyImpulse(body, [Math.sin(k), 2, Math.cos(k)]);
  }
}

function run3(world: PhysicsWorld3D, bodies: BodyId[], from: number, count: number): void {
  for (let k = from; k < from + count; k++) {
    input3(world, bodies, k);
    world.simulate();
  }
}

const bytes = (world: PhysicsWorld3D | PhysicsWorld2D) => encodeWorldState(world.saveState());

describe("3D world state", () => {
  it("continues bit for bit after loading a saved state, in place and in a fresh world", () => {
    const { world, bodies } = scene3();
    run3(world, bodies, 0, 40);
    const saved = world.saveState();
    run3(world, bodies, 40, 80);
    const expected = bytes(world);
    expect(world.statistics.touchingContactCount).toBeGreaterThan(10);

    world.loadState(saved);
    run3(world, bodies, 40, 80);
    expect(bytes(world)).toEqual(expected);

    const fresh = new PhysicsWorld3D({ clock });
    fresh.loadState(decodeWorldState(encodeWorldState(saved), 3));
    run3(fresh, bodies, 40, 80);
    expect(bytes(fresh)).toEqual(expected);
    for (const body of bodies) {
      const a = fresh.getPosition(body);
      const b = world.getPosition(body);
      expect([a.x, a.y, a.z]).toEqual([b.x, b.y, b.z]);
    }
  });

  it("undoes structural and configuration changes made after the save", () => {
    const { world, bodies } = scene3();
    run3(world, bodies, 0, 20);
    const saved = world.saveState();
    run3(world, bodies, 20, 30);
    const expected = bytes(world);

    world.loadState(saved);
    world.destroyBody(bodies[3]!);
    world.destroyJoint(world.getBodyJoints(bodies[bodies.length - 1]!)[0]!);
    const extra = world.createBody({ position: [0, 9, 0] });
    world.createCollider(extra, { shape: new SphereShape(1) });
    world.configure({ gravity: [0, -3, 0], solver: { velocityIterations: 2 } });
    world.simulate();
    world.loadState(saved);
    expect(world.hasBody(bodies[3]!)).toBe(true);
    expect(world.hasBody(extra)).toBe(false);
    run3(world, bodies, 20, 30);
    expect(bytes(world)).toEqual(expected);
  });

  it("keeps configuration changes that were pending at the save", () => {
    const make = () => {
      const s = scene3();
      run3(s.world, s.bodies, 0, 10);
      s.world.configure({ gravity: [1, -12, 0] });
      return s;
    };
    const { world, bodies } = make();
    const saved = world.saveState();
    run3(world, bodies, 10, 20);
    const expected = bytes(world);
    const other = make();
    other.world.configure({ gravity: [0, -10, 0] });
    other.world.loadState(saved);
    run3(other.world, bodies, 10, 20);
    expect(bytes(other.world)).toEqual(expected);
  });

  it("saves and loads registered extension state", () => {
    const { world } = scene3();
    let counter = 0;
    world.registerStateExtension("counter", {
      saveState: () => counter,
      loadState: (state) => {
        if (typeof state !== "number") throw new ValidationError("counter", "expected a number");
        counter = state;
      },
    });
    counter = 5;
    const saved = world.saveState();
    counter = 9;
    world.loadState(saved);
    expect(counter).toBe(5);
    const plain = new PhysicsWorld3D({ clock });
    expect(() => plain.loadState(decodeWorldState(encodeWorldState(saved), 3))).toThrow(
      ValidationError,
    );
    expect(() =>
      world.registerStateExtension("counter", { saveState: () => 0, loadState: () => {} }),
    ).toThrow(ContractError);
  });

  it("rejects invalid state and leaves the world unchanged", () => {
    const { world, bodies } = scene3();
    run3(world, bodies, 0, 15);
    const good = encodeWorldState(world.saveState());
    const target = scene3();
    run3(target.world, target.bodies, 0, 3);
    const before = bytes(target.world);
    const attempt = (mutate: (state: PhysicsWorldState) => void) => {
      const state = decodeWorldState(good, 3);
      mutate(state);
      expect(() => target.world.loadState(state)).toThrow(ValidationError);
      expect(bytes(target.world)).toEqual(before);
    };
    type Rows = Record<string, Float64Array | Int32Array>;
    const component = (state: PhysicsWorldState, name: string) =>
      state.ecs.components.find((c) => c.name === name)!.state as { store: { rows: Rows } };
    // A collider whose proxy is not its tree leaf.
    attempt((s) => {
      component(s, "Collider3").store.rows.proxy![0] = 9999;
    });
    // A collider attached to a body that does not exist.
    attempt((s) => {
      component(s, "Collider3").store.rows.body![1] = 123456;
    });
    // A joint of an unknown body.
    attempt((s) => {
      component(s, "Joint3").store.rows.bodyA![0] = 654321;
    });
    // A truncated column.
    attempt((s) => {
      const rows = component(s, "RigidBody3").store.rows;
      rows.position = (rows.position as Float64Array).slice(1);
    });
    // Wrong dimension and corrupt bytes.
    expect(() => decodeWorldState(good, 2)).toThrow(ValidationError);
    expect(() => decodeWorldState(good.slice(0, good.length - 3), 3)).toThrow(ValidationError);
    // The good state still loads.
    target.world.loadState(decodeWorldState(good, 3));
    expect(bytes(target.world)).toEqual(good);
  });

  it("refuses to save or load during a step", () => {
    const { world } = scene3();
    let error: unknown;
    world.pipeline.add({
      name: "probe",
      run: () => {
        try {
          world.saveState();
        } catch (e) {
          error = e;
        }
      },
    });
    world.simulate();
    expect(error).toBeInstanceOf(ContractError);
  });
});

function scene2(): { world: PhysicsWorld2D; bodies: BodyId[] } {
  const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5] });
  world.createCollider(ground, { shape: PolygonShape2.box(20, 0.5) });
  const bodies: BodyId[] = [];
  for (let level = 0; level < 6; level++) {
    for (let i = 0; i <= 5 - level; i++) {
      const body = world.createBody({ position: [i - (5 - level) / 2, 0.5 + level] });
      world.createCollider(body, { shape: PolygonShape2.box(0.5, 0.5) });
      bodies.push(body);
    }
  }
  const ball = world.createBody({ position: [-5, 4] });
  world.createCollider(ball, { shape: new CircleShape2(0.3) });
  const pill = world.createBody({ position: [5, 4] });
  world.createCollider(pill, { shape: new CapsuleShape2(0.4, 0.2) });
  const wedge = world.createBody({ position: [3, 7] });
  world.createCollider(wedge, {
    shape: new PolygonShape2([
      { x: -0.5, y: 0 },
      { x: 0.5, y: 0 },
      { x: 0.1, y: 0.7 },
    ]),
  });
  bodies.push(ball, pill, wedge);
  let previous = world.createBody({ type: "static", position: [9, 6] });
  for (let i = 0; i < 5; i++) {
    const link = world.createBody({ position: [9 + 0.5 * (i + 1), 6] });
    world.createCollider(link, { shape: PolygonShape2.box(0.25, 0.05) });
    world.createJoint({
      type: "revolute",
      bodyA: previous,
      bodyB: link,
      anchor: [9 + 0.5 * i + 0.25, 6],
    });
    previous = link;
    bodies.push(link);
  }
  return { world, bodies };
}

function run2(world: PhysicsWorld2D, bodies: BodyId[], from: number, count: number): void {
  for (let k = from; k < from + count; k++) {
    if (k % 5 === 0) {
      const body = bodies[k % bodies.length]!;
      if (world.hasBody(body)) world.applyImpulse(body, [Math.cos(k), 1.5]);
    }
    world.simulate();
  }
}

describe("2D world state", () => {
  it("continues bit for bit after loading, in place and from bytes", () => {
    const { world, bodies } = scene2();
    run2(world, bodies, 0, 50);
    const saved = world.saveState();
    run2(world, bodies, 50, 100);
    const expected = bytes(world);
    world.loadState(saved);
    run2(world, bodies, 50, 100);
    expect(bytes(world)).toEqual(expected);
    const fresh = new PhysicsWorld2D({ clock });
    fresh.loadState(decodeWorldState(encodeWorldState(saved), 2));
    run2(fresh, bodies, 50, 100);
    expect(bytes(fresh)).toEqual(expected);
    // A state of the other dimension, or of a world with other extensions, changes nothing.
    const other = new PhysicsWorld3D({ clock });
    const empty = bytes(other);
    expect(() => other.loadState(saved)).toThrow(ValidationError);
    const extended = new PhysicsWorld2D({ clock });
    extended.registerStateExtension("x", { saveState: () => 0, loadState: () => {} });
    const before = bytes(extended);
    expect(() => extended.loadState(saved)).toThrow(ValidationError);
    expect(bytes(other)).toEqual(empty);
    expect(bytes(extended)).toEqual(before);
  });
});

describe("rollback and replay", () => {
  type Push = readonly [number, number] | undefined;
  const apply = (bodies: BodyId[]) => (world: PhysicsWorld2D, input: Push) => {
    if (input !== undefined) world.applyImpulse(bodies[input[0]]!, [input[1], 1]);
  };
  const actual = (step: number): Push => (step % 3 === 0 ? [step % 20, Math.sin(step)] : undefined);

  it("corrects mispredicted inputs to the state of a run that had them all along", () => {
    for (const keyframeInterval of [1, 4]) {
      const reference = scene2();
      const truth = new RollbackSession(reference.world, { apply: apply(reference.bodies) });
      for (let step = 0; step < 60; step++) truth.advance(actual(step));

      const { world, bodies } = scene2();
      const session = new RollbackSession(world, {
        apply: apply(bodies),
        capacity: 30,
        keyframeInterval,
      });
      // Predict "no input" for steps 0–59, receiving the real ones late.
      for (let step = 0; step < 60; step++) {
        session.advance(step < 40 ? actual(step) : undefined);
      }
      expect(bytes(world)).not.toEqual(bytes(reference.world));
      const late: Push[] = [];
      for (let step = 40; step < 60; step++) late.push(actual(step));
      session.correct(41, late.slice(1));
      session.correct(40, late.slice(0, 1));
      expect(session.step).toBe(60);
      expect(bytes(world)).toEqual(bytes(reference.world));
      expect(session.oldestStep).toBe(keyframeInterval === 1 ? 30 : 28);
      expect(() => session.correct(10, [])).toThrow(ValidationError);
    }
  });

  it("rewinds to an earlier step and replays a recording", () => {
    const { world, bodies } = scene2();
    const initial = world.saveState();
    const session = new RollbackSession(world, { apply: apply(bodies), keyframeInterval: 5 });
    const recording: Push[] = [];
    for (let step = 0; step < 50; step++) {
      recording.push(actual(step));
      session.advance(actual(step));
    }
    const at50 = bytes(world);
    session.rewind(23);
    const replayed = scene2();
    replay(replayed.world, initial, recording.slice(0, 23), apply(replayed.bodies));
    expect(bytes(world)).toEqual(bytes(replayed.world));
    expect(session.step).toBe(23);
    for (let step = 23; step < 50; step++) session.advance(recording[step]);
    expect(bytes(world)).toEqual(at50);
  });
});
