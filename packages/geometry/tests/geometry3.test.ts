import { describe, expect, it } from "vitest";
import { SeededRandom } from "@ningy/physics-core";
import { Matrix3, Quaternion, Vector3 } from "@ningy/physics-math";
import {
  Aabb3,
  MassProperties3,
  NO_HIT,
  accumulateMassProperties,
  boxMassProperties,
  capsuleMassProperties,
  closestPointOnTriangle,
  closestPointsSegmentBox,
  closestPointsSegmentSegment,
  cylinderMassProperties,
  polyhedronMassProperties,
  rayAabb,
  rayCapsule,
  raySphere,
  rayTriangle,
  sphereMassProperties,
  supportBox,
  supportCapsule,
  supportPoints,
} from "@ningy/physics-geometry";

describe("Aabb3", () => {
  it("bounds rotated boxes exactly", () => {
    const rotation = new Matrix3().setFromQuaternion(
      new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 4),
    );
    const box = new Aabb3().setFromOrientedBox(
      new Vector3(1, 0, 0),
      rotation,
      new Vector3(1, 1, 2),
    );
    expect(box.max.x).toBeCloseTo(1 + Math.SQRT2, 12);
    expect(box.max.z).toBeCloseTo(2, 12);
    expect(box.surfaceArea()).toBeCloseTo(2 * (8 + 8 * Math.SQRT2 * 2), 9);
  });

  it("tests overlap, containment and union", () => {
    const a = new Aabb3().set(new Vector3(0, 0, 0), new Vector3(1, 1, 1));
    const b = new Aabb3().set(new Vector3(1, 1, 1), new Vector3(2, 2, 2));
    expect(a.overlaps(b)).toBe(true);
    expect(a.containsBox(b)).toBe(false);
    const u = new Aabb3().copy(a).union(b);
    expect(u.containsBox(a) && u.containsBox(b)).toBe(true);
    expect(new Aabb3().isEmpty()).toBe(true);
  });
});

describe("closest points", () => {
  it("matches brute-force sampling for segment pairs", () => {
    const rng = new SeededRandom(4);
    const randomPoint = () => new Vector3(rng.range(-3, 3), rng.range(-3, 3), rng.range(-3, 3));
    const c1 = new Vector3();
    const c2 = new Vector3();
    for (let trial = 0; trial < 50; trial++) {
      const [p1, q1, p2, q2] = [0, 0, 0, 0].map(randomPoint);
      const d2 = closestPointsSegmentSegment(p1!, q1!, p2!, q2!, c1, c2);
      let best = Infinity;
      const a = new Vector3();
      const b = new Vector3();
      for (let i = 0; i <= 60; i++) {
        a.copy(p1!).lerp(q1!, i / 60);
        for (let j = 0; j <= 60; j++)
          best = Math.min(best, a.distanceSquared(b.copy(p2!).lerp(q2!, j / 60)));
      }
      expect(d2).toBeLessThanOrEqual(best + 1e-12);
      expect(d2).toBeGreaterThan(best - 0.05);
    }
  });

  it("handles parallel and degenerate segments", () => {
    const c1 = new Vector3();
    const c2 = new Vector3();
    const d2 = closestPointsSegmentSegment(
      new Vector3(0, 0, 0),
      new Vector3(2, 0, 0),
      new Vector3(1, 1, 0),
      new Vector3(3, 1, 0),
      c1,
      c2,
    );
    expect(d2).toBeCloseTo(1, 12);
    expect(
      closestPointsSegmentSegment(
        new Vector3(),
        new Vector3(),
        new Vector3(0, 2, 0),
        new Vector3(0, 2, 0),
        c1,
        c2,
      ),
    ).toBe(4);
  });

  it("classifies every Voronoi region of a triangle", () => {
    const a = new Vector3(0, 0, 0);
    const b = new Vector3(1, 0, 0);
    const c = new Vector3(0, 1, 0);
    const out = new Vector3();
    const bary = new Vector3();
    const cases: [Vector3, Vector3][] = [
      [new Vector3(-1, -1, 1), a],
      [new Vector3(2, -0.5, 0), b],
      [new Vector3(-0.5, 2, 0), c],
      [new Vector3(0.5, -1, 0), new Vector3(0.5, 0, 0)],
      [new Vector3(-1, 0.5, 3), new Vector3(0, 0.5, 0)],
      [new Vector3(1, 1, 0), new Vector3(0.5, 0.5, 0)],
      [new Vector3(0.2, 0.3, 5), new Vector3(0.2, 0.3, 0)],
    ];
    for (const [p, expected] of cases) {
      closestPointOnTriangle(p, a, b, c, out, bary);
      expect(out.equals(expected, 1e-12)).toBe(true);
      expect(bary.x + bary.y + bary.z).toBeCloseTo(1, 12);
    }
  });
});

describe("ray queries", () => {
  const origin = new Vector3(-5, 0, 0);
  const direction = new Vector3(1, 0, 0);
  const normal = new Vector3();

  it("hits spheres, boxes and triangles at analytic distances", () => {
    expect(raySphere(origin, direction, new Vector3(), 1, 100, normal)).toBeCloseTo(4, 12);
    expect(normal.equals(new Vector3(-1, 0, 0), 1e-12)).toBe(true);
    expect(raySphere(origin, direction, new Vector3(0, 2, 0), 1, 100)).toBe(NO_HIT);
    expect(raySphere(new Vector3(), direction, new Vector3(), 1, 100)).toBe(0);
    expect(
      rayAabb(origin, direction, new Vector3(-1, -1, -1), new Vector3(1, 1, 1), 100, normal),
    ).toBe(4);
    expect(normal.equals(new Vector3(-1, 0, 0))).toBe(true);
    expect(
      rayAabb(origin, new Vector3(0, 1, 0), new Vector3(-1, -1, -1), new Vector3(1, 1, 1), 100),
    ).toBe(NO_HIT);
    const t = rayTriangle(
      origin,
      direction,
      new Vector3(0, -1, -1),
      new Vector3(0, 1, -1),
      new Vector3(0, 0, 1),
      100,
      normal,
    );
    expect(t).toBe(5);
    expect(normal.equals(new Vector3(-1, 0, 0), 1e-12)).toBe(true);
  });

  it("hits capsule bodies and caps, including axis-parallel rays", () => {
    const a = new Vector3(0, -1, 0);
    const b = new Vector3(0, 1, 0);
    expect(rayCapsule(origin, direction, a, b, 0.5, 100, normal)).toBeCloseTo(4.5, 12);
    expect(normal.equals(new Vector3(-1, 0, 0), 1e-12)).toBe(true);
    expect(
      rayCapsule(new Vector3(0, -5, 0), new Vector3(0, 1, 0), a, b, 0.5, 100, normal),
    ).toBeCloseTo(3.5, 12);
    expect(normal.equals(new Vector3(0, -1, 0), 1e-12)).toBe(true);
    expect(rayCapsule(new Vector3(0, 5, 0), new Vector3(0, -1, 0), a, b, 0.5, 100)).toBeCloseTo(
      3.5,
      12,
    );
    expect(rayCapsule(new Vector3(-5, 3, 0), direction, a, b, 0.5, 100)).toBe(NO_HIT);
    expect(rayCapsule(new Vector3(0, 0.3, 0), direction, a, b, 0.5, 100)).toBe(0);
  });
});

describe("support mappings", () => {
  it("maximize the dot product over the shape", () => {
    const out = new Vector3();
    const d = new Vector3(1, -2, 0.5);
    supportBox(new Vector3(1, 2, 3), d, out);
    expect(out.equals(new Vector3(1, -2, 3))).toBe(true);
    supportCapsule(1, 0.5, new Vector3(0, 1, 0), out);
    expect(out.equals(new Vector3(0, 1.5, 0))).toBe(true);
    const points = new Float64Array([0, 0, 0, 1, 1, 1, -2, 0, 0]);
    supportPoints(points, 3, new Vector3(-1, 0, 0), out);
    expect(out.x).toBe(-2);
  });
});

describe("mass properties", () => {
  const props = new MassProperties3();

  it("match analytic sphere, box, cylinder and capsule values", () => {
    sphereMassProperties(2, 3, props);
    expect(props.mass).toBeCloseTo(3 * (4 / 3) * Math.PI * 8, 9);
    expect(props.inertia.m00).toBeCloseTo(0.4 * props.mass * 4, 9);
    boxMassProperties(new Vector3(1, 2, 3), 1, props);
    expect(props.mass).toBe(48);
    expect(props.inertia.m00).toBeCloseTo((48 / 12) * (16 + 36), 9);
    cylinderMassProperties(1, 1, 1, props);
    expect(props.inertia.m11).toBeCloseTo(0.5 * props.mass, 12);
    // A capsule with zero cylinder part is a sphere.
    capsuleMassProperties(0, 1, 1, props);
    const sphere = sphereMassProperties(1, 1, new MassProperties3());
    expect(props.mass).toBeCloseTo(sphere.mass, 12);
    expect(props.inertia.m00).toBeCloseTo(sphere.inertia.m00, 12);
  });

  it("integrates a closed box mesh to the analytic box", () => {
    const h = new Vector3(0.5, 1, 1.5);
    const offset = new Vector3(3, -1, 2);
    const vertices: number[] = [];
    for (let i = 0; i < 8; i++) {
      vertices.push(
        offset.x + (i & 1 ? h.x : -h.x),
        offset.y + (i & 2 ? h.y : -h.y),
        offset.z + (i & 4 ? h.z : -h.z),
      );
    }
    // Outward counter-clockwise faces of the corner-indexed cube.
    const indices = [
      0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1,
      3, 5, 3, 7, 5,
    ];
    polyhedronMassProperties(vertices, indices, 2, props);
    const expected = boxMassProperties(h, 2, new MassProperties3());
    expect(props.mass).toBeCloseTo(expected.mass, 12);
    expect(props.center.equals(offset, 1e-12)).toBe(true);
    expect(props.inertia.equals(expected.inertia, 1e-10)).toBe(true);
    expect(() => polyhedronMassProperties(vertices, indices.slice().reverse(), 1, props)).toThrow(
      RangeError,
    );
  });

  it("combines parts with the parallel axis theorem", () => {
    // Two unit cubes side by side equal one 2×1×1 box.
    const cube = boxMassProperties(new Vector3(0.5, 0.5, 0.5), 1, new MassProperties3());
    const total = new MassProperties3();
    const identity = new Matrix3();
    accumulateMassProperties(total, cube, identity, new Vector3(-0.5, 0, 0));
    accumulateMassProperties(total, cube, identity, new Vector3(0.5, 0, 0));
    const expected = boxMassProperties(new Vector3(1, 0.5, 0.5), 1, new MassProperties3());
    expect(total.mass).toBe(2);
    expect(total.center.equals(new Vector3(), 1e-12)).toBe(true);
    expect(total.inertia.equals(expected.inertia, 1e-12)).toBe(true);
  });

  it("rotates part inertia into the compound frame", () => {
    const rod = boxMassProperties(new Vector3(2, 0.1, 0.1), 1, new MassProperties3());
    const rotation = new Matrix3().setFromQuaternion(
      new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2),
    );
    const total = accumulateMassProperties(new MassProperties3(), rod, rotation, new Vector3());
    expect(total.inertia.m00).toBeCloseTo(rod.inertia.m11, 12);
    expect(total.inertia.m11).toBeCloseTo(rod.inertia.m00, 12);
  });
});

describe("closestPointsSegmentBox", () => {
  it("matches dense sampling for random segments", () => {
    const rng = new SeededRandom(21);
    const h = new Vector3(1, 0.5, 2);
    const onSegment = new Vector3();
    const onBox = new Vector3();
    const sample = new Vector3();
    const clamped = new Vector3();
    for (let trial = 0; trial < 200; trial++) {
      const p0 = new Vector3(rng.range(-4, 4), rng.range(-4, 4), rng.range(-4, 4));
      const p1 = new Vector3(rng.range(-4, 4), rng.range(-4, 4), rng.range(-4, 4));
      const d2 = closestPointsSegmentBox(p0, p1, h, onSegment, onBox);
      let best = Infinity;
      for (let i = 0; i <= 2000; i++) {
        sample.copy(p0).lerp(p1, i / 2000);
        clamped.set(
          Math.max(-h.x, Math.min(h.x, sample.x)),
          Math.max(-h.y, Math.min(h.y, sample.y)),
          Math.max(-h.z, Math.min(h.z, sample.z)),
        );
        best = Math.min(best, sample.distanceSquared(clamped));
      }
      expect(d2).toBeLessThanOrEqual(best + 1e-12);
      expect(Math.sqrt(d2)).toBeGreaterThan(Math.sqrt(best) - 1e-2);
      expect(onSegment.distanceSquared(onBox)).toBeCloseTo(d2, 12);
    }
  });
});
