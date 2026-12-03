import { expect, it } from "vitest";
import { ConvexProxy, ConvexQuery, castConvex, portalIntersection } from "@ningy/physics-collision";
import {
  box2D,
  box3D,
  sphere,
  capsule3D,
  convexHull2D,
  convexHull3D,
  cylinder,
  cone,
  triangle3D,
} from "@ningy/physics-geometry";
import { Vector3, axisAngle, rotateVector, type Quaternion } from "@ningy/physics-math";
const id: Quaternion = [0, 0, 0, 1],
  origin: Vector3 = [0, 0, 0],
  pose = (position: Vector3 = origin, orientation: Quaternion = id) => ({ position, orientation });
const axes: readonly Vector3[] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
it("agrees with a separate 15-axis OBB oracle on contact, penetration and paired witnesses", () => {
  const query = new ConvexQuery();
  let state = 7;
  const rng = () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 2 ** 32;
  for (let i = 0; i < 180; i++) {
    const h: Vector3 = [0.3 + rng(), 0.3 + rng(), 0.3 + rng()],
      g: Vector3 = [0.2 + rng(), 0.2 + rng(), 0.2 + rng()],
      p: Vector3 = [4 * rng() - 2, 4 * rng() - 2, 4 * rng() - 2];
    const q = axisAngle([rng(), rng(), rng()], rng() * Math.PI),
      r = axisAngle([rng(), rng(), rng()], rng() * Math.PI),
      a = ConvexProxy.spatial(box3D(h), pose(origin, q)),
      b = ConvexProxy.spatial(box3D(g), pose(p, r));
    const u = axes.map((v) => rotateVector(q, v)),
      v = axes.map((v) => rotateVector(r, v)),
      candidates = [...u, ...v, ...u.flatMap((x) => v.map((y) => Vector3.cross(x, y)))];
    let separation = -Infinity;
    for (const e of candidates) {
      if (Vector3.length(e) < 1e-10) continue;
      const n = Vector3.normalize(e);
      let r = 0;
      for (let j = 0; j < 3; j++)
        r += h[j]! * Math.abs(Vector3.dot(u[j]!, n)) + g[j]! * Math.abs(Vector3.dot(v[j]!, n));
      separation = Math.max(separation, Math.abs(Vector3.dot(p, n)) - r);
    }
    const hit = query.distance(a, b);
    expect(hit.converged).toBe(true);
    expect(hit.distance <= 0).toBe(separation <= 0);
    expect(portalIntersection(a, b).intersects).toBe(separation <= 0);
    if (separation <= 0) expect(hit.distance).toBeCloseTo(separation, 7);
    const diff = Vector3.subtract(
      Vector3.subtract(hit.pointB, hit.pointA),
      Vector3.scale(hit.normal, hit.distance),
    );
    expect(Vector3.length(diff)).toBeLessThan(2e-6);
  }
});
it("uses exact round skins and a meridian for coaxial cylinders and cones", () => {
  const q = new ConvexQuery(),
    ball = ConvexProxy.spatial(sphere(0.5)),
    cap = ConvexProxy.spatial(capsule3D(1, 2), pose([3, 0, 0])),
    same = ConvexProxy.spatial(sphere(1));
  expect(q.distance(ball, cap).distance).toBeCloseTo(1.5, 12);
  expect(q.distance(ball, same).distance).toBe(-1.5);
  const cyl = ConvexProxy.spatial(cylinder(1, 1)),
    taper = ConvexProxy.spatial(cone(1, 1));
  const hit = q.distance(cyl, taper);
  expect(hit.converged).toBe(true);
  expect(hit.distance).toBeCloseTo(-4 / Math.sqrt(5), 8);
  const p = ConvexProxy.spatial(cylinder(1, 0.8), pose([0, 2.6, 0]));
  expect(q.distance(cyl, p).distance).toBeCloseTo(0.8, 12);
});
it("returns TOI for a swept capsule, including end hits, tangencies, initial overlap and misses", () => {
  const query = new ConvexQuery(),
    box = ConvexProxy.spatial(box3D([1, 1, 1])),
    cap = ConvexProxy.spatial(capsule3D(0.5, 1), pose([-5, 0, 0]));
  expect(castConvex(cap, box, [100, 0, 0], query)?.fraction).toBeCloseTo(0.035, 12);
  expect(castConvex(cap, box, [3.5, 0, 0], query)?.fraction).toBeCloseTo(1);
  expect(castConvex(cap, box, [-4, 0, 0], query)).toBeUndefined();
  expect(castConvex(box, box, [0, 0, 0], query)?.fraction).toBe(0);
  const target = ConvexProxy.spatial(sphere(1)),
    ball = ConvexProxy.spatial(sphere(1), pose([-3, 2, 0]));
  expect(castConvex(ball, target, [6, 0, 0], query)?.fraction).toBeCloseTo(0.5, 4);
  expect(cap.x).toBe(-5);
});
it("solves planar Minkowski geometry and lower-dimensional spatial features", () => {
  const p = convexHull2D([
      [0, 0],
      [1, 0],
      [0, 1],
    ]),
    a = ConvexProxy.planar(p),
    b = ConvexProxy.planar(box2D([0.5, 0.5]), { position: [0.75, 0.75], angle: 0 });
  const q = new ConvexQuery(),
    hit = q.distance(a, b);
  expect(hit.distance).toBeCloseTo(-Math.sqrt(0.125), 10);
  expect(portalIntersection(a, b).intersects).toBe(true);
  const tri = ConvexProxy.spatial(triangle3D([0, 0, 0], [3, 0, 0], [0, 3, 0])),
    ball = ConvexProxy.spatial(sphere(0.5), pose([0.5, 0.5, 0.25]));
  expect(q.distance(tri, ball).distance).toBeCloseTo(-0.25, 11);
  expect(q.distance(tri, tri).distance).toBeCloseTo(0);
  expect(portalIntersection(tri, tri).intersects).toBe(true);
  const hull = ConvexProxy.spatial(
    convexHull3D([
      [0, 0, 0],
      [3, 0, 0],
      [0, 3, 0],
      [0, 0, 3],
    ]),
  );
  expect(q.distance(hull, ball).distance).toBeLessThan(-0.5);
});
