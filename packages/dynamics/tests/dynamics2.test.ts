import { describe, expect, it } from "vitest";
import type { Entity } from "@ningy/physics-core";
import { MassProperties2, polygonMassProperties } from "@ningy/physics-geometry";
import { Vector2 } from "@ningy/physics-math";
import {
  BODY_DYNAMIC,
  BODY_STATIC,
  LOCK_ROTATION_Z,
  RigidBodyStore2,
  UniformAccelerationField2,
  clearForces2,
  integratePositions2,
  integrateVelocities2,
} from "@ningy/physics-dynamics";

const entity = (index: number) => index as Entity;
const square = [
  new Vector2(-0.5, -0.5),
  new Vector2(0.5, -0.5),
  new Vector2(0.5, 0.5),
  new Vector2(-0.5, 0.5),
];

function step(store: RigidBodyStore2, gravity: Vector2, dt: number): void {
  integrateVelocities2(store, gravity, dt);
  integratePositions2(store, dt);
  clearForces2(store);
}

describe("RigidBodyStore2", () => {
  it("keeps the origin fixed when mass moves the centre and when rotating", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC, position: new Vector2(1, 2) }, 0);
    const props = polygonMassProperties(square, 2, new MassProperties2());
    props.center.set(0.5, 0);
    store.setMassProperties(0, props);
    store.setAngle(0, Math.PI / 2);
    expect(store.getOrigin(0, new Vector2()).equals(new Vector2(1, 2), 1e-12)).toBe(true);
    expect(store.columns.position[1]).toBeCloseTo(2.5, 12);
    expect(store.getAngle(0)).toBeCloseTo(Math.PI / 2, 12);
    expect(store.columns.mass[0]).toBe(2);
  });

  it("removes rotation for fixed-rotation bodies and gives static bodies no mass", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC, locks: LOCK_ROTATION_Z }, 0);
    store.insert(entity(2), { type: BODY_STATIC }, 0);
    const props = polygonMassProperties(square, 1, new MassProperties2());
    store.setMassProperties(0, props);
    store.setMassProperties(1, props);
    expect(store.columns.inverseInertia[0]).toBe(0);
    expect(store.columns.inverseMass[0]).toBe(1);
    expect(store.columns.inverseMass[1]).toBe(0);
  });

  it("decomposes off-centre impulses into linear and angular momentum", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC }, 0);
    const props = polygonMassProperties(square, 1, new MassProperties2());
    store.setMassProperties(0, props);
    store.applyImpulse(0, new Vector2(0, 1), new Vector2(0.5, 0));
    expect(store.columns.linearVelocity[1]).toBe(1);
    expect(store.columns.angularVelocity[0]).toBeCloseTo(0.5 / props.inertia, 12);
  });
});

describe("2D integration", () => {
  it("matches the symplectic Euler free-fall solution", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC, position: new Vector2(0, 10) }, 0);
    const dt = 1 / 60;
    for (let i = 0; i < 60; i++) step(store, new Vector2(0, -10), dt);
    expect(store.columns.position[1]).toBeCloseTo(10 - (10 * dt * dt * 60 * 61) / 2, 9);
  });

  it("rotates at constant angular velocity and applies torque through the inertia", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC, angularVelocity: Math.PI }, 0);
    for (let i = 0; i < 1000; i++) step(store, new Vector2(), 1e-3);
    expect(Math.abs(store.getAngle(0))).toBeCloseTo(Math.PI, 4);
    const props = polygonMassProperties(square, 1, new MassProperties2());
    store.setMassProperties(0, props);
    store.columns.angularVelocity[0] = 0;
    store.applyTorque(0, props.inertia);
    integrateVelocities2(store, new Vector2(), 1);
    expect(store.columns.angularVelocity[0]).toBeCloseTo(1, 12);
  });
});

describe("2D force fields", () => {
  it("accelerates awake dynamic bodies only", () => {
    const store = new RigidBodyStore2();
    store.insert(entity(1), { type: BODY_DYNAMIC }, 0);
    store.insert(entity(2), { type: BODY_STATIC }, 0);
    store.insert(entity(3), { type: BODY_DYNAMIC }, 0);
    store.setMassProperties(0, polygonMassProperties(square, 3, new MassProperties2()));
    store.setAwake(2, false);
    new UniformAccelerationField2(new Vector2(2, -1)).apply(store, 0.5);
    const v = store.columns.linearVelocity;
    expect([v[0], v[1]]).toEqual([1, -0.5]);
    expect([v[2], v[3], v[4], v[5]]).toEqual([0, 0, 0, 0]);
    expect([...store.columns.force]).toEqual(new Array(store.columns.force.length).fill(0));
  });
});
