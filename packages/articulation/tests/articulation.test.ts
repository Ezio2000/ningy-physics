import { expect, it } from "vitest";
import {
  Articulation,
  createRagdoll,
  crossForce,
  crossMotion,
  motionTransform,
  spatialInertia,
  type ArticulationLink,
  type SpatialVector,
} from "@ningy/physics-articulation";
import { MassProperties3D } from "@ningy/physics-dynamics";
import { axisAngle, Symmetric3, Transform3D, Vector3 } from "@ningy/physics-math";
const ball = MassProperties3D.sphere(0.2, 2),
  weight = { ...ball, center: [1, 0, 0] as const },
  hinge = { kind: "revolute", axis: [0, 0, 1] } as const;
const frame = (x = 0, y = 0, z = 0): Transform3D => ({
  position: [x, y, z],
  orientation: [0, 0, 0, 1],
});
const zero = { gravity: [0, 0, 0] as const };
function chain() {
  return new Articulation([
    { name: "upper", parent: -1, joint: hinge, properties: weight },
    { name: "fore", parent: 0, joint: hinge, frame: frame(2), properties: weight },
  ]);
}
it("preserves spatial power and transforms a central inertia into equivalent offset kinetic energy", () => {
  const a: SpatialVector = [0.1, 0.2, 0.3, 3, -2, 1],
    b: SpatialVector = [3, 1, 0, 0, 3, 5],
    f: SpatialVector = [2, 0, 1, 3, 4, -4];
  const v = new Float64Array(6),
    w = new Float64Array(6);
  crossMotion(a, b, v);
  crossForce(a, f, w);
  const dot = (a: ArrayLike<number>, b: ArrayLike<number>) =>
    Array.from(a).reduce((s, x, i) => s + x * b[i]!, 0);
  expect(dot(v, f) + dot(w, b)).toBeCloseTo(0, 13);
  const p = { position: [2, 3, 4] as Vector3, orientation: axisAngle([2, 1, -1], 0.6) },
    x = motionTransform(p),
    child = v.map((_, r) => dot(x.subarray(6 * r, 6 * r + 6), a));
  const worldV = Vector3.add([a[3], a[4], a[5]], Vector3.cross([a[0], a[1], a[2]], p.position));
  const inverse = Transform3D.inverse({ position: [0, 0, 0], orientation: p.orientation });
  expect([...child.slice(3)]).toEqual(
    Transform3D.point(inverse, worldV).map((n) => expect.closeTo(n, 13)),
  );
  const i = spatialInertia(weight),
    momentum = v.map((_, r) => dot(i.subarray(6 * r, 6 * r + 6), a)),
    spin: Vector3 = [a[0], a[1], a[2]],
    linear = Vector3.add([a[3], a[4], a[5]], Vector3.cross(spin, weight.center));
  expect(dot(momentum, a)).toBeCloseTo(
    weight.mass * Vector3.dot(linear, linear) +
      Vector3.dot(spin, Symmetric3.apply(weight.inertia, spin)),
    13,
  );
});
it("recovers pendulum, vertical slider, static base and floating center-of-mass solutions", () => {
  const p = new Articulation([{ name: "rod", parent: -1, joint: hinge, properties: weight }]);
  p.positions[0] = 0.37;
  p.efforts[0] = 1.2;
  const m = weight.mass + weight.inertia[2],
    bias = weight.mass * 9.81 * Math.cos(0.37);
  expect(p.inverseDynamics([0])[0]).toBeCloseTo(bias, 12);
  expect(p.forwardDynamics()[0]).toBeCloseTo((1.2 - bias) / m, 12);
  const slider = new Articulation([
    { name: "fixed", parent: -1, joint: { kind: "fixed" }, properties: ball },
    { name: "slider", parent: 0, joint: { kind: "prismatic", axis: [0, 1, 0] }, properties: ball },
  ]);
  slider.efforts[0] = 2;
  expect(slider.forwardDynamics()[0]).toBeCloseTo(-8.81, 14);
  const free = new Articulation([
    { name: "base", parent: -1, joint: { kind: "free" }, properties: ball },
  ]);
  expect([...free.forwardDynamics()]).toEqual(
    [0, 0, 0, 0, -9.81, 0].map((x) => expect.closeTo(x, 13)),
  );
  free.applyPointImpulse(0, [1, 0, 0], [0, 2, 0]);
  expect(free.velocities[2]).toBeCloseTo(2 / ball.inertia[2], 12);
  expect(free.velocities[4]).toBeCloseTo(1, 13);
});
it("matches the closed-form mass matrix and Coriolis terms of a two-link pendulum", () => {
  const rig = chain(),
    mass = 2,
    I = weight.inertia[2];
  for (let i = 0; i < 50; i++) {
    const a = i / 11,
      b = (i - 20) / 7,
      v1 = Math.sin(i),
      v2 = Math.cos(i),
      a1 = 0.25 - i / 13,
      a2 = i / 17;
    rig.positions.set([a, b]);
    rig.velocities.set([v1, v2]);
    const h = -2 * mass * Math.sin(b),
      m11 = 2 * I + mass * (6 + 4 * Math.cos(b)),
      m12 = I + mass * (1 + 2 * Math.cos(b)),
      m22 = I + mass;
    const torque = [
      m11 * a1 + m12 * a2 + h * (2 * v1 * v2 + v2 * v2),
      m12 * a1 + m22 * a2 - h * v1 * v1,
    ];
    expect([...rig.inverseDynamics([a1, a2], zero)]).toEqual(
      torque.map((x) => expect.closeTo(x, 10)),
    );
    rig.efforts.set(torque);
    expect([...rig.forwardDynamics(zero)]).toEqual([a1, a2].map((x) => expect.closeTo(x, 10)));
  }
});
it("inverts spatial dynamics on a branching floating ragdoll under link wrenches", () => {
  const rig = createRagdoll();
  expect(rig.linkCount).toBe(11);
  expect(rig.degrees).toBe(28);
  rig.positions.set(axisAngle([1, 2, 3], 0.4), 3);
  const w = Float64Array.from({ length: 6 * rig.linkCount }, (_, i) => Math.sin(i / 3) * 9);
  for (let k = 0; k < 12; k++) {
    for (let j = 0; j < rig.degrees; j++) rig.velocities[j] = 0.8 * Math.sin(k + j);
    const acc = Float64Array.from(rig.velocities, (_, i) => Math.cos(i + k) * 2);
    rig.efforts.set(rig.inverseDynamics(acc, { wrenches: w }));
    const next = rig.forwardDynamics({ wrenches: w });
    for (let i = 0; i < rig.degrees; i++) expect(next[i]).toBeCloseTo(acc[i]!, 10);
  }
  const copy = Articulation.fromState(rig.captureState());
  for (let i = 0; i < 10; i++) {
    rig.step(1 / 240);
    copy.step(1 / 240);
  }
  expect(copy.captureState()).toEqual(rig.captureState());
});
it("computes world point Jacobians and reduces reachable IK error monotonically with limits", () => {
  const rig = chain();
  rig.positions.set([0.2, -0.3]);
  const tip: Vector3 = [1.2, 0.1, 0],
    j = rig.pointJacobian("fore", tip);
  for (let i = 0; i < 2; i++) {
    const start = rig.positions[i]!,
      h = 1e-6;
    rig.positions[i] = start + h;
    const a = Transform3D.point(rig.pose("fore"), tip);
    rig.positions[i] = start - h;
    const b = Transform3D.point(rig.pose("fore"), tip);
    rig.positions[i] = start;
    for (let r = 0; r < 3; r++) expect(j[r * 2 + i]).toBeCloseTo((a[r]! - b[r]!) / (2 * h), 8);
  }
  const goal: [number, number, number] = [1.7, 1.5, 0],
    solved = rig.inverseKinematics("fore", tip, goal);
  expect(solved.converged).toBe(true);
  expect(solved.error).toBeLessThan(1e-6);
  const unreachable = rig.inverseKinematics("fore", tip, [100, 0, 0], { iterationLimit: 20 });
  expect(unreachable.converged).toBe(false);
  expect(unreachable.error).toBeGreaterThan(90);
  const slider = new Articulation([
    {
      name: "slide",
      parent: -1,
      joint: { kind: "prismatic", axis: [1, 0, 0], limits: [0, 1] },
      properties: ball,
    },
  ]);
  expect(slider.inverseKinematics(0, [0, 0, 0], [5, 0, 0]).error).toBeCloseTo(4);
  slider.velocities[0] = 3;
  slider.step(0.1, zero);
  expect(slider.velocities[0]).toBe(0);
});
it("rejects cyclic topology, invalid state and foreign coordinate dimensions", () => {
  const link: ArticulationLink = { name: "a", parent: 0, joint: hinge, properties: weight };
  expect(() => new Articulation([link])).toThrow();
  const rig = chain();
  expect(() => rig.inverseDynamics([0])).toThrow();
  expect(() => rig.pose(-1)).toThrow();
  const f = createRagdoll();
  f.positions[6] = 2;
  expect(() => f.forwardDynamics()).toThrow(/unit length/);
});

it("transfers a hard stop's reaction to a floating base by effective mass", () => {
  const rig = new Articulation([
    { name: "base", parent: -1, joint: { kind: "free" }, properties: ball },
    {
      name: "slide",
      parent: 0,
      joint: { kind: "prismatic", axis: [1, 0, 0], limits: [0, 1] },
      properties: ball,
    },
  ]);
  rig.positions[7] = 1;
  rig.velocities[6] = 3;
  rig.step(1 / 120, zero);
  expect(rig.velocities[3]).toBeCloseTo(1.5, 13);
  expect(rig.velocities[6]).toBeCloseTo(0, 13);
});
