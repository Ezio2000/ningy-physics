import { describe, expect, it } from "vitest";
import {
  Matrix2,
  Matrix3,
  Matrix4,
  Quaternion,
  Rotation2,
  Transform2,
  Transform3,
  Vector2,
  Vector3,
  approxEqual,
  orthonormalBasis,
  wrapAngle,
} from "@ningy/physics-math";

function randomUnit(seed: number): Vector3 {
  const v = new Vector3(Math.sin(seed * 12.9898), Math.cos(seed * 78.233), Math.sin(seed * 3.7));
  v.normalize();
  return v;
}

describe("scalars", () => {
  it("wraps angles into (-π, π]", () => {
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI);
    expect(wrapAngle(-Math.PI)).toBe(Math.PI);
    expect(wrapAngle(0.5)).toBe(0.5);
    expect(approxEqual(1e9, 1e9 + 0.5, 1e-9)).toBe(true);
  });
});

describe("Vector3", () => {
  it("satisfies cross product identities", () => {
    const a = new Vector3(1, 2, 3);
    const b = new Vector3(-4, 0.5, 2);
    const c = new Vector3().crossVectors(a, b);
    expect(c.dot(a)).toBeCloseTo(0, 12);
    expect(c.dot(b)).toBeCloseTo(0, 12);
    expect(c.length() ** 2).toBeCloseTo(a.lengthSquared() * b.lengthSquared() - a.dot(b) ** 2, 9);
    a.crossVectors(a, b);
    expect(a.equals(c)).toBe(true);
  });

  it("leaves zero vectors unchanged on normalize", () => {
    const zero = new Vector3();
    expect(zero.normalize()).toBe(0);
    expect(zero.equals(new Vector3())).toBe(true);
    expect(new Vector3(0, 3, 4).normalize()).toBe(5);
  });

  it("builds right-handed orthonormal bases for any direction", () => {
    const t1 = new Vector3();
    const t2 = new Vector3();
    const directions = [new Vector3(0, 0, 1), new Vector3(0, 0, -1), new Vector3(1, 0, 0)];
    for (let i = 1; i < 50; i++) directions.push(randomUnit(i));
    for (const n of directions) {
      orthonormalBasis(n, t1, t2);
      expect(t1.length()).toBeCloseTo(1, 12);
      expect(t2.length()).toBeCloseTo(1, 12);
      expect(t1.dot(n)).toBeCloseTo(0, 12);
      expect(t2.dot(t1)).toBeCloseTo(0, 12);
      expect(new Vector3().crossVectors(t1, t2).equals(n, 1e-12)).toBe(true);
    }
  });
});

describe("Quaternion", () => {
  it("rotates vectors consistently with its matrix", () => {
    const q = new Quaternion().setFromAxisAngle(randomUnit(3), 1.234);
    const m = new Matrix3().setFromQuaternion(q);
    const v = new Vector3(0.3, -2, 5);
    const byQuaternion = v.clone().applyQuaternion(q);
    const byMatrix = m.transformVector(v, new Vector3());
    expect(byQuaternion.equals(byMatrix, 1e-12)).toBe(true);
    expect(byQuaternion.clone().applyQuaternionInverse(q).equals(v, 1e-12)).toBe(true);
    expect(m.determinant()).toBeCloseTo(1, 12);
  });

  it("composes right to left", () => {
    const a = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2);
    const b = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), Math.PI / 2);
    const ab = new Quaternion().multiplyQuaternions(a, b);
    const v = new Vector3(0, 1, 0);
    const sequential = v.clone().applyQuaternion(b).applyQuaternion(a);
    expect(v.applyQuaternion(ab).equals(sequential, 1e-12)).toBe(true);
  });

  it("integrates a constant angular velocity to the exact rotation", () => {
    const axis = randomUnit(7);
    const omega = axis.clone().scale(2);
    const q = new Quaternion();
    const steps = 10000;
    for (let i = 0; i < steps; i++) q.integrate(omega, 1 / steps);
    const exact = new Quaternion().setFromAxisAngle(axis, 2);
    expect(q.equalsRotation(exact, 1e-6)).toBe(true);
  });

  it("finds shortest arcs, including antiparallel vectors", () => {
    const from = new Vector3(1, 0, 0);
    for (const to of [new Vector3(0, 1, 0), new Vector3(-1, 0, 0), randomUnit(11)]) {
      const q = new Quaternion().setFromUnitVectors(from, to);
      expect(from.clone().applyQuaternion(q).equals(to, 1e-9)).toBe(true);
    }
  });

  it("slerps between endpoints along the shorter arc", () => {
    const a = new Quaternion();
    const b = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), 1);
    expect(a.clone().slerp(b, 0.5).angle()).toBeCloseTo(0.5, 12);
    const negated = new Quaternion(-b.x, -b.y, -b.z, -b.w);
    expect(a.clone().slerp(negated, 1).equalsRotation(b, 1e-12)).toBe(true);
  });

  it("matches the Euler-angle convention", () => {
    const yaw = new Quaternion().setFromEuler(0, 0, Math.PI / 2);
    expect(new Vector3(1, 0, 0).applyQuaternion(yaw).equals(new Vector3(0, 1, 0), 1e-12)).toBe(
      true,
    );
  });
});

describe("Matrix3", () => {
  it("inverts and rejects singular matrices", () => {
    const m = new Matrix3(2, 1, 0, 1, 3, 1, 0, 1, 4);
    const inverse = m.clone();
    expect(inverse.invert()).toBe(true);
    expect(new Matrix3().multiplyMatrices(m, inverse).equals(new Matrix3(), 1e-12)).toBe(true);
    const singular = new Matrix3(1, 2, 3, 2, 4, 6, 0, 0, 1);
    expect(singular.invert(1e-12)).toBe(false);
    expect(singular.m00).toBe(1);
  });

  it("rotates tensors as R I Rᵀ", () => {
    const r = new Matrix3().setFromQuaternion(
      new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2),
    );
    const inertia = new Matrix3().setDiagonal(1, 2, 3).rotateTensor(r);
    expect(inertia.equals(new Matrix3().setDiagonal(2, 1, 3), 1e-12)).toBe(true);
    const skew = new Matrix3().setSkew(new Vector3(1, 2, 3));
    const u = new Vector3(-1, 4, 2);
    const expected = new Vector3().crossVectors(new Vector3(1, 2, 3), u);
    expect(skew.transformVector(u, new Vector3()).equals(expected)).toBe(true);
  });
});

describe("2D types", () => {
  it("solves 2×2 systems and rotates", () => {
    const m = new Matrix2(3, 1, 1, 2);
    const x = new Vector2();
    expect(m.solve(new Vector2(9, 8), x)).toBe(true);
    expect(x.equals(new Vector2(2, 3), 1e-12)).toBe(true);
    const r = new Rotation2().setAngle(Math.PI / 2);
    expect(r.rotate(new Vector2(1, 0), new Vector2()).equals(new Vector2(0, 1), 1e-12)).toBe(true);
    const integrated = new Rotation2();
    for (let i = 0; i < 1000; i++) integrated.integrate(1, 1e-3);
    expect(integrated.angle()).toBeCloseTo(1, 6);
    expect(new Vector2(1, 0).cross(new Vector2(0, 1))).toBe(1);
  });
});

describe("transforms", () => {
  it("compose and invert in 3D, including aliasing", () => {
    const a = new Transform3();
    a.position.set(1, 2, 3);
    a.rotation.setFromAxisAngle(randomUnit(5), 0.7);
    const b = new Transform3();
    b.position.set(-2, 0, 1);
    b.rotation.setFromAxisAngle(randomUnit(9), -1.1);
    const p = new Vector3(0.5, 0.25, -3);
    const sequential = a.transformPoint(b.transformPoint(p, new Vector3()), new Vector3());
    const ab = new Transform3().multiplyTransforms(a, b);
    expect(ab.transformPoint(p, new Vector3()).equals(sequential, 1e-12)).toBe(true);
    a.multiplyTransforms(a, b);
    expect(a.transformPoint(p, new Vector3()).equals(sequential, 1e-12)).toBe(true);
    const inverse = new Transform3().copy(ab).invert();
    expect(inverse.transformPoint(sequential, new Vector3()).equals(p, 1e-12)).toBe(true);
    expect(ab.inverseTransformPoint(sequential, new Vector3()).equals(p, 1e-12)).toBe(true);
  });

  it("compose in 2D", () => {
    const a = new Transform2();
    a.position.set(1, 1);
    a.rotation.setAngle(0.3);
    const b = new Transform2();
    b.position.set(-1, 2);
    b.rotation.setAngle(1.2);
    const p = new Vector2(0.4, -0.7);
    const sequential = a.transformPoint(b.transformPoint(p, new Vector2()), new Vector2());
    const ab = new Transform2().multiplyTransforms(a, b);
    expect(ab.transformPoint(p, new Vector2()).equals(sequential, 1e-12)).toBe(true);
    expect(ab.inverseTransformPoint(sequential, new Vector2()).equals(p, 1e-12)).toBe(true);
  });

  it("composes Matrix4 consistently with Transform3", () => {
    const q = new Quaternion().setFromAxisAngle(randomUnit(2), 0.9);
    const position = new Vector3(3, -1, 2);
    const m = new Matrix4().compose(position, q, new Vector3(1, 1, 1));
    const t = new Transform3();
    t.position.copy(position);
    t.rotation.copy(q);
    const p = new Vector3(1, 2, 3);
    expect(
      m.transformPoint(p, new Vector3()).equals(t.transformPoint(p, new Vector3()), 1e-12),
    ).toBe(true);
    const product = new Matrix4().multiplyMatrices(m, new Matrix4());
    expect(product.get(0, 3)).toBe(3);
  });
});
