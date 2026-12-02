import { describe, expect, it } from "vitest";
import { Vector3 } from "@ningy/physics-math";
import {
  ConvexHull3,
  type ConvexProxy3,
  DistanceOutput2,
  DistanceOutput3,
  MassProperties3,
  NO_HIT,
  PenetrationOutput3,
  TOI_HIT,
  TOI_OVERLAPPED,
  TOI_SEPARATED,
  TimeOfImpactOutput,
  boxMassProperties,
  epaPenetration3,
  gjkDistance2,
  gjkDistance3,
  timeOfImpact2,
  timeOfImpact3,
} from "@ningy/physics-geometry";

/** Deterministic pseudo-random sequence (xorshift32). */
function random(seed: number): () => number {
  let state = seed >>> 0 || 1;
  return () => {
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    return (state >>> 0) / 4294967296;
  };
}

const identity = (x = 0, y = 0, z = 0) => new Float64Array([x, y, z, 0, 0, 0, 1]);

function boxProxy(hx: number, hy: number, hz: number): ConvexProxy3 {
  const points: number[] = [];
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) for (const sz of [-1, 1]) points.push(sx * hx, sy * hy, sz * hz);
  }
  return { points: new Float64Array(points), count: 8, radius: 0 };
}

const sphereProxy = (radius: number): ConvexProxy3 => ({
  points: new Float64Array(3),
  count: 1,
  radius,
});

describe("ConvexHull3", () => {
  it("merges coplanar triangles into the six faces and twelve edges of a box", () => {
    const hull = ConvexHull3.box(1, 2, 3);
    expect(hull.vertexCount).toBe(8);
    expect(hull.faceCount).toBe(6);
    expect(hull.edgeCount).toBe(12);
    for (let f = 0; f < hull.faceCount; f++) {
      expect(hull.faceStart[f + 1]! - hull.faceStart[f]!).toBe(4);
    }
    // Every edge borders two different faces.
    for (let e = 0; e < hull.edgeCount; e++) {
      expect(hull.edges[e * 4 + 2]).not.toBe(hull.edges[e * 4 + 3]);
      expect(hull.edges[e * 4 + 3]).toBeGreaterThanOrEqual(0);
    }
    const mass = hull.computeMassProperties(2, new MassProperties3());
    const expected = boxMassProperties({ x: 1, y: 2, z: 3 }, 2, new MassProperties3());
    expect(mass.mass).toBeCloseTo(expected.mass, 9);
    const actual = new Float64Array(9);
    const reference = new Float64Array(9);
    mass.inertia.toArray(actual);
    expected.inertia.toArray(reference);
    for (let i = 0; i < 9; i++) expect(actual[i]).toBeCloseTo(reference[i]!, 8);
  });

  it("contains every input point, ignores interior points and satisfies Euler's formula", () => {
    const next = random(7);
    const points: number[] = [];
    for (let i = 0; i < 200; i++) {
      // Points on a sphere plus interior points.
      const u = next() * 2 - 1;
      const phi = next() * 2 * Math.PI;
      const r = i % 4 === 0 ? 0.5 * next() : 1;
      const s = Math.sqrt(1 - u * u);
      points.push(r * s * Math.cos(phi), r * s * Math.sin(phi), r * u);
    }
    const hull = ConvexHull3.fromPoints(points)!;
    expect(hull).toBeDefined();
    expect(hull.vertexCount - hull.edgeCount + hull.faceCount).toBe(2);
    for (let i = 0; i < points.length; i += 3) {
      for (let f = 0; f < hull.faceCount; f++) {
        const p = hull.planes;
        const d =
          p[f * 4]! * points[i]! +
          p[f * 4 + 1]! * points[i + 1]! +
          p[f * 4 + 2]! * points[i + 2]! -
          p[f * 4 + 3]!;
        expect(d).toBeLessThan(1e-9);
      }
    }
    // Volume approaches the sphere's from below.
    const volume = hull.computeMassProperties(1, new MassProperties3()).mass;
    expect(volume).toBeLessThan((4 / 3) * Math.PI);
    expect(volume).toBeGreaterThan(0.85 * (4 / 3) * Math.PI);
  });

  it("rejects degenerate input", () => {
    expect(ConvexHull3.fromPoints([0, 0, 0, 1, 0, 0, 0, 1, 0])).toBeUndefined();
    expect(ConvexHull3.fromPoints([0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 2, 3, 0])).toBeUndefined();
    expect(ConvexHull3.fromPoints([0, 0, 0, 1, 0, 0, 0, 1, Number.NaN, 0, 0, 1])).toBeUndefined();
  });

  it("casts rays against the solid", () => {
    const hull = ConvexHull3.box(1, 1, 1);
    const normal = new Vector3();
    expect(hull.raycast({ x: -5, y: 0.3, z: 0 }, { x: 1, y: 0, z: 0 }, 10, normal)).toBeCloseTo(
      4,
      12,
    );
    expect(normal.x).toBe(-1);
    expect(hull.raycast({ x: -5, y: 3, z: 0 }, { x: 1, y: 0, z: 0 }, 10)).toBe(NO_HIT);
    expect(hull.raycast({ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, 10, normal)).toBe(0);
    expect(normal.length()).toBe(0);
  });
});

describe("GJK and EPA", () => {
  it("finds distances and witness points between boxes and spheres", () => {
    const out = new DistanceOutput3();
    gjkDistance3(boxProxy(1, 1, 1), identity(), boxProxy(1, 1, 1), identity(3, 0.5, 0), out);
    expect(out.distance).toBeCloseTo(1, 12);
    expect(out.pointA[0]).toBeCloseTo(1, 12);
    expect(out.pointB[0]).toBeCloseTo(2, 12);
    // Corner to corner: box at (3, 3, 3) is √3·1 away diagonally.
    gjkDistance3(boxProxy(1, 1, 1), identity(), boxProxy(1, 1, 1), identity(3, 3, 3), out);
    expect(out.distance).toBeCloseTo(Math.sqrt(3), 12);
    // Rotated box (45° about z) against a sphere core point.
    const s = Math.sin(Math.PI / 8);
    const c = Math.cos(Math.PI / 8);
    const rotated = new Float64Array([0, 0, 0, 0, 0, s, c]);
    gjkDistance3(boxProxy(1, 1, 1), rotated, sphereProxy(0.5), identity(3, 0, 0), out);
    expect(out.distance).toBeCloseTo(3 - Math.SQRT2, 12);
  });

  it("matches brute-force distances between random hulls", () => {
    const next = random(11);
    const out = new DistanceOutput3();
    for (let trial = 0; trial < 50; trial++) {
      const make = (cx: number) => {
        const points = new Float64Array(3 * 12);
        for (let i = 0; i < points.length; i++) points[i] = next() * 2 - 1 + (i % 3 === 0 ? cx : 0);
        return { points, count: 12, radius: 0 };
      };
      const a = make(0);
      const b = make(3 + next());
      gjkDistance3(a, identity(), b, identity(), out);
      // Lower bound: every separating direction gives min_b − max_a ≤ distance.
      const dx = out.pointB[0]! - out.pointA[0]!;
      const dy = out.pointB[1]! - out.pointA[1]!;
      const dz = out.pointB[2]! - out.pointA[2]!;
      const n = Math.hypot(dx, dy, dz);
      let maxA = -Infinity;
      let minB = Infinity;
      for (let i = 0; i < 12; i++) {
        maxA = Math.max(
          maxA,
          (a.points[i * 3]! * dx + a.points[i * 3 + 1]! * dy + a.points[i * 3 + 2]! * dz) / n,
        );
        minB = Math.min(
          minB,
          (b.points[i * 3]! * dx + b.points[i * 3 + 1]! * dy + b.points[i * 3 + 2]! * dz) / n,
        );
      }
      // The witness distance is attained and certified by the separating plane.
      expect(out.distance).toBeCloseTo(n, 12);
      expect(minB - maxA).toBeCloseTo(out.distance, 9);
    }
  });

  it("reports overlap and recovers penetration depth and normal with EPA", () => {
    const out = new DistanceOutput3();
    const a = boxProxy(1, 1, 1);
    const b = boxProxy(1, 1, 1);
    const tb = identity(1.7, 0.2, -0.1);
    gjkDistance3(a, identity(), b, tb, out);
    expect(out.distance).toBe(0);
    const penetration = new PenetrationOutput3();
    expect(epaPenetration3(a, identity(), b, tb, penetration)).toBe(true);
    expect(penetration.depth).toBeCloseTo(0.3, 9);
    expect(penetration.normal[0]).toBeCloseTo(1, 9);
    // A sphere core sunk into a box face.
    const sphere = sphereProxy(0.2);
    const ts = identity(0.1, 0.9, 0);
    gjkDistance3(a, identity(), sphere, ts, out);
    expect(out.distance).toBe(0);
    expect(epaPenetration3(a, identity(), sphere, ts, penetration)).toBe(true);
    expect(penetration.depth).toBeCloseTo(0.1, 9);
    expect(penetration.normal[1]).toBeCloseTo(1, 9);
  });
});

describe("time of impact", () => {
  it("finds the moment a fast sphere reaches a thin wall", () => {
    const wall = boxProxy(0.05, 2, 2);
    const ball = sphereProxy(0.1);
    const still = {
      localCenter: new Float64Array(3),
      c0: new Float64Array([0, 0, 0]),
      c1: new Float64Array([0, 0, 0]),
      q0: new Float64Array([0, 0, 0, 1]),
      q1: new Float64Array([0, 0, 0, 1]),
    };
    const moving = {
      localCenter: new Float64Array(3),
      c0: new Float64Array([-5, 0.3, 0]),
      c1: new Float64Array([5, 0.3, 0]),
      q0: new Float64Array([0, 0, 0, 1]),
      q1: new Float64Array([0, 0, 0, 1]),
    };
    const out = new TimeOfImpactOutput();
    timeOfImpact3(ball, moving, wall, still, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_HIT);
    // Surface gap 0.005 at x = −0.155: t = (5 − 0.155) / 10.
    expect(out.t).toBeCloseTo(0.4845, 4);
    // Passing beside the wall never hits; starting inside reports overlap.
    moving.c0[1] = 3;
    moving.c1[1] = 3;
    timeOfImpact3(ball, moving, wall, still, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_SEPARATED);
    moving.c0.set([0, 0, 0]);
    timeOfImpact3(ball, moving, wall, still, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_OVERLAPPED);
  });

  it("accounts for rotation of a long spinning bar", () => {
    // A bar of half length 1 turning a quarter turn about z towards a wall
    // whose face is at x = 0.85; the corner (0.05, −1) sweeps outward.
    const bar = boxProxy(0.05, 1, 0.05);
    const wall = boxProxy(0.05, 5, 5);
    const s = Math.sin(Math.PI / 4);
    const sweep = {
      localCenter: new Float64Array(3),
      c0: new Float64Array([0, 0, 0]),
      c1: new Float64Array([0, 0, 0]),
      q0: new Float64Array([0, 0, 0, 1]),
      q1: new Float64Array([0, 0, s, s]),
    };
    const fixed = {
      localCenter: new Float64Array(3),
      c0: new Float64Array([0.9, 0, 0]),
      c1: new Float64Array([0.9, 0, 0]),
      q0: new Float64Array([0, 0, 0, 1]),
      q1: new Float64Array([0, 0, 0, 1]),
    };
    const out = new TimeOfImpactOutput();
    timeOfImpact3(bar, sweep, wall, fixed, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_HIT);
    // At θ = t·π/2 the corner is at x = 0.05·cos θ + sin θ = 0.85 − 0.005.
    const theta = out.t * (Math.PI / 2);
    const x = 0.05 * Math.cos(theta) + Math.sin(theta);
    expect(x).toBeCloseTo(0.845, 3);
  });
});

describe("2D GJK and time of impact", () => {
  const square = (h: number) => ({
    points: new Float64Array([-h, -h, h, -h, h, h, -h, h]),
    count: 4,
    radius: 0,
  });
  const at = (x: number, y: number, angle = 0) =>
    new Float64Array([x, y, Math.cos(angle), Math.sin(angle)]);

  it("finds distances, corner distances and overlap", () => {
    const out = new DistanceOutput2();
    gjkDistance2(square(1), at(0, 0), square(1), at(3, 0.5), out);
    expect(out.distance).toBeCloseTo(1, 12);
    gjkDistance2(square(1), at(0, 0), square(1), at(3, 3), out);
    expect(out.distance).toBeCloseTo(Math.SQRT2, 12);
    gjkDistance2(square(1), at(0, 0, Math.PI / 4), square(1), at(3, 0), out);
    expect(out.distance).toBeCloseTo(2 - Math.SQRT2, 12);
    gjkDistance2(square(1), at(0, 0), square(1), at(1.5, 0.2), out);
    expect(out.distance).toBe(0);
  });

  it("matches separating-plane certificates on random polygons", () => {
    const next = random(5);
    const out = new DistanceOutput2();
    for (let trial = 0; trial < 100; trial++) {
      const make = (cx: number) => {
        const points = new Float64Array(2 * 7);
        for (let i = 0; i < points.length; i++) points[i] = next() * 2 - 1 + (i % 2 === 0 ? cx : 0);
        return { points, count: 7, radius: 0 };
      };
      const a = make(0);
      const b = make(2.2 + next());
      gjkDistance2(a, at(0, 0), b, at(0, 0), out);
      const dx = out.pointB[0]! - out.pointA[0]!;
      const dy = out.pointB[1]! - out.pointA[1]!;
      const n = Math.hypot(dx, dy);
      let maxA = -Infinity;
      let minB = Infinity;
      for (let i = 0; i < 7; i++) {
        maxA = Math.max(maxA, (a.points[i * 2]! * dx + a.points[i * 2 + 1]! * dy) / n);
        minB = Math.min(minB, (b.points[i * 2]! * dx + b.points[i * 2 + 1]! * dy) / n);
      }
      expect(out.distance).toBeCloseTo(n, 12);
      expect(minB - maxA).toBeCloseTo(out.distance, 9);
    }
  });

  it("stops a fast disc at a thin wall and handles rotation", () => {
    const disc = { points: new Float64Array(2), count: 1, radius: 0.1 };
    const wall = {
      points: new Float64Array([-0.05, -2, 0.05, -2, 0.05, 2, -0.05, 2]),
      count: 4,
      radius: 0,
    };
    const still = {
      localCenter: new Float64Array(2),
      c0: new Float64Array(2),
      c1: new Float64Array(2),
      a0: 0,
      a1: 0,
    };
    const moving = {
      localCenter: new Float64Array(2),
      c0: new Float64Array([-5, 0.3]),
      c1: new Float64Array([5, 0.3]),
      a0: 0,
      a1: 0,
    };
    const out = new TimeOfImpactOutput();
    timeOfImpact2(disc, moving, wall, still, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_HIT);
    expect(out.t).toBeCloseTo(0.4845, 4);
    const bar = {
      points: new Float64Array([-0.05, -1, 0.05, -1, 0.05, 1, -0.05, 1]),
      count: 4,
      radius: 0,
    };
    const spin = {
      localCenter: new Float64Array(2),
      c0: new Float64Array(2),
      c1: new Float64Array(2),
      a0: 0,
      a1: Math.PI / 2,
    };
    const wallAt = {
      localCenter: new Float64Array(2),
      c0: new Float64Array([0.9, 0]),
      c1: new Float64Array([0.9, 0]),
      a0: 0,
      a1: 0,
    };
    timeOfImpact2(bar, spin, wall, wallAt, 0.005, 1e-4, out);
    expect(out.state).toBe(TOI_HIT);
    const theta = out.t * (Math.PI / 2);
    expect(0.05 * Math.cos(theta) + Math.sin(theta)).toBeCloseTo(0.845, 3);
  });
});
