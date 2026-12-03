import { describe, expect, it } from "vitest";
import type { Entity } from "@ningy/physics-core";
import { MassProperties3, boxMassProperties, sphereMassProperties } from "@ningy/physics-geometry";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  BODY_DYNAMIC,
  BODY_KINEMATIC,
  BODY_STATIC,
  DragField3,
  LOCK_ROTATION_X,
  LOCK_ROTATION_Z,
  PointGravityField3,
  RigidBodyStore3,
  UniformAccelerationField3,
  applyExplosionImpulse3,
  clearForces3,
  integratePositions3,
  integrateVelocities3,
} from "@ningy/physics-dynamics";

const entity = (index: number) => index as Entity;

function step(store: RigidBodyStore3, gravity: Vector3, dt: number): void {
  integrateVelocities3(store, gravity, dt);
  integratePositions3(store, dt);
  clearForces3(store);
}

describe("RigidBodyStore3", () => {
  it("keeps the origin fixed when the centre of mass moves", () => {
    const store = new RigidBodyStore3(1);
    store.insert(entity(1), { type: BODY_DYNAMIC, position: new Vector3(1, 2, 3) }, 0);
    const props = boxMassProperties(new Vector3(1, 1, 1), 1, new MassProperties3());
    props.center.set(0.5, 0, 0);
    const row = store.rowOf(entity(1));
    store.setOrientation(row, new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2));
    store.setMassProperties(row, props);
    expect(store.getOrigin(row, new Vector3()).equals(new Vector3(1, 2, 3), 1e-12)).toBe(true);
    const p = store.columns.position;
    expect([p[row * 3], p[row * 3 + 1]]).toEqual([1, 2.5]);
    expect(store.columns.mass[row]).toBe(8);
  });

  it("gives massless dynamic bodies unit mass and static bodies none", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC }, 0);
    store.insert(entity(2), { type: BODY_STATIC }, 0);
    store.setMassProperties(0, new MassProperties3());
    expect(store.columns.inverseMass[0]).toBe(1);
    expect(store.columns.inverseInertiaLocal[0]).toBe(0);
    store.setMassProperties(1, boxMassProperties(new Vector3(1, 1, 1), 1, new MassProperties3()));
    expect(store.columns.inverseMass[1]).toBe(0);
  });

  it("swap-removes rows and rejects removed entities", () => {
    const store = new RigidBodyStore3(1);
    for (let i = 1; i <= 3; i++)
      store.insert(entity(i), { type: BODY_DYNAMIC, position: new Vector3(i, 0, 0) }, 0);
    const removed: number[] = [];
    store.onRemove = (_row, e) => removed.push(e);
    expect(store.remove(entity(1))).toBe(true);
    expect(store.remove(entity(1))).toBe(false);
    expect(removed).toEqual([1]);
    expect(store.size).toBe(2);
    expect(store.columns.position[store.rowOf(entity(3)) * 3]).toBe(3);
  });

  it("zeroes inverse inertia about locked axes", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC, locks: LOCK_ROTATION_X | LOCK_ROTATION_Z }, 0);
    store.setMassProperties(0, boxMassProperties(new Vector3(1, 2, 3), 1, new MassProperties3()));
    const s = store.columns.inverseInertiaLocal;
    expect(s[0]).toBe(0);
    expect(s[2]).toBe(0);
    expect(s[1]).toBeCloseTo(1 / ((48 / 3) * (1 + 9)), 12);
  });

  it("inverts the inertia of small bodies", () => {
    // A 1 cm sphere: diagonal ≈ 1.68e-7, determinant ≈ 4.7e-21.
    const props = sphereMassProperties(0.01, 1000, new MassProperties3());
    const inertia = props.inertia.m00;
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC }, 0);
    store.insert(entity(2), { type: BODY_DYNAMIC, locks: LOCK_ROTATION_X }, 0);
    store.setMassProperties(0, props);
    store.setMassProperties(1, props);
    const s = store.columns.inverseInertiaLocal;
    for (let i = 0; i < 3; i++) expect(s[i]! * inertia).toBeCloseTo(1, 12);
    expect(s[6]).toBe(0);
    expect(s[7]! * inertia).toBeCloseTo(1, 12);
    expect(s[8]! * inertia).toBeCloseTo(1, 12);
  });
});

describe("integration", () => {
  it("matches the symplectic Euler free-fall solution and leaves static bodies alone", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC, position: new Vector3(0, 10, 0) }, 0);
    store.insert(entity(2), { type: BODY_STATIC, position: new Vector3(0, 10, 0) }, 0);
    store.insert(entity(3), { type: BODY_KINEMATIC, linearVelocity: new Vector3(1, 0, 0) }, 0);
    const gravity = new Vector3(0, -10, 0);
    const dt = 1 / 60;
    const steps = 120;
    for (let i = 0; i < steps; i++) step(store, gravity, dt);
    // y_n = y0 − g·dt²·n(n+1)/2 for semi-implicit Euler.
    expect(store.columns.position[1]).toBeCloseTo(
      10 - (10 * dt * dt * (steps * (steps + 1))) / 2,
      9,
    );
    expect(store.columns.linearVelocity[1]).toBeCloseTo(-10 * dt * steps, 9);
    expect(store.columns.position[4]).toBe(10);
    expect(store.columns.position[6]).toBeCloseTo(2, 12);
    expect(store.columns.position[7]).toBe(0);
  });

  it("applies implicit damping and speed limits", () => {
    const store = new RigidBodyStore3();
    store.insert(
      entity(1),
      {
        type: BODY_DYNAMIC,
        linearVelocity: new Vector3(10, 0, 0),
        linearDamping: 2,
        maxLinearSpeed: 100,
      },
      0,
    );
    step(store, new Vector3(), 0.5);
    expect(store.columns.linearVelocity[0]).toBeCloseTo(10 / 2, 12);
    store.columns.linearVelocity[0] = 1000;
    step(store, new Vector3(), 0.001);
    expect(store.columns.linearVelocity[0]).toBeCloseTo(100, 9);
  });

  it("turns torque into angular acceleration through the world inertia", () => {
    const store = new RigidBodyStore3();
    store.insert(
      entity(1),
      {
        type: BODY_DYNAMIC,
        orientation: new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), Math.PI / 2),
      },
      0,
    );
    const props = boxMassProperties(new Vector3(1, 2, 3), 1, new MassProperties3());
    store.setMassProperties(0, props);
    // Rotated 90° about x: world y is local z, so I_world,yy = I_local,zz.
    store.applyTorque(0, new Vector3(0, props.inertia.m22, 0));
    integrateVelocities3(store, new Vector3(), 1);
    expect(store.columns.angularVelocity[1]).toBeCloseTo(1, 12);
  });

  it("rotates at constant angular velocity", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC, angularVelocity: new Vector3(0, Math.PI, 0) }, 0);
    for (let i = 0; i < 1000; i++) step(store, new Vector3(), 1e-3);
    const q = new Quaternion().fromArray(store.columns.orientation, 0);
    expect(
      q.equalsRotation(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI), 1e-5),
    ).toBe(true);
  });

  it("applies impulses at offsets as linear and angular momentum", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC }, 0);
    store.setMassProperties(0, boxMassProperties(new Vector3(1, 1, 1), 1, new MassProperties3()));
    store.applyImpulse(0, new Vector3(0, 8, 0), new Vector3(1, 0, 0));
    expect(store.columns.linearVelocity[1]).toBe(1);
    const inertia = (8 / 3) * 2;
    expect(store.columns.angularVelocity[2]).toBeCloseTo(8 / inertia, 12);
  });
});

describe("force fields", () => {
  it("compose velocity changes from several fields", () => {
    const store = new RigidBodyStore3();
    store.insert(
      entity(1),
      { type: BODY_DYNAMIC, position: new Vector3(2, 0, 0), linearVelocity: new Vector3(1, 0, 0) },
      0,
    );
    store.setMassProperties(
      0,
      boxMassProperties(new Vector3(0.5, 0.5, 0.5), 2, new MassProperties3()),
    );
    // Mass 2, dt 1: +3 along z, then -μ·r/|r|³ = -2 along x, then drag
    // -k·u/m = -0.25·(-1, 0, 3).
    new UniformAccelerationField3(new Vector3(0, 0, 3)).apply(store, 1);
    new PointGravityField3(new Vector3(), 8).apply(store, 1);
    new DragField3(0.5).apply(store, 1);
    const v = store.columns.linearVelocity;
    expect(v[0]).toBeCloseTo(-0.75, 12);
    expect(v[2]).toBeCloseTo(2.25, 12);
    expect(store.columns.force[0]).toBe(0);
  });

  it("pushes bodies radially and wakes them with explosions", () => {
    const store = new RigidBodyStore3();
    store.insert(entity(1), { type: BODY_DYNAMIC, position: new Vector3(0, 1, 0) }, 0);
    store.setAwake(0, false);
    applyExplosionImpulse3(store, new Vector3(), 2, 4);
    expect(store.isAwake(0)).toBe(true);
    expect(store.columns.linearVelocity[1]).toBeCloseTo(2, 12);
  });
});
