import { expect, it } from "vitest";
import {
  clipPolygon2D,
  convexHull2D,
  decomposePolygon2D,
  convexHull3D,
  closestOnTriangle,
  barycentric3D,
  rayTriangle,
  cone,
  cylinder,
  capsule3D,
  signedDistance3D,
  support3D,
} from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
it("builds oriented planar hulls, clips a boundary and decomposes a concave polygon preserving area", () => {
  const p = convexHull2D([
    [0, 0],
    [2, 0],
    [2, 2],
    [0, 2],
    [1, 1],
    [0, 0],
    [1, 0],
  ]);
  expect(p.vertices).toHaveLength(4);
  const clipped = clipPolygon2D(p.vertices, [1, 0], 1);
  expect(clipped).toHaveLength(4);
  expect(clipped.every((v) => v[0] <= 1)).toBe(true);
  const input = [
    [0, 0],
    [2, 0],
    [2, 1],
    [1, 1],
    [1, 2],
    [0, 2],
  ] as const;
  for (const vertices of [input, [...input].reverse()]) {
    const pieces = decomposePolygon2D(vertices);
    const areas = pieces.map((p) => {
      const [a, b, c] = p.vertices;
      return ((b![0] - a![0]) * (c![1] - a![1]) - (b![1] - a![1]) * (c![0] - a![0])) / 2;
    });
    expect(pieces).toHaveLength(4);
    expect(areas.reduce((a, b) => a + b)).toBe(3);
  }
  expect(() =>
    decomposePolygon2D([
      [0, 0],
      [1, 1],
      [0, 1],
      [1, 0],
    ]),
  ).toThrow();
});
it("constructs an outward closed hull containing every input and retains supporting vertices", () => {
  const pts: Vector3[] = [];
  for (const x of [-1, 1]) for (const y of [-1, 1]) for (const z of [-1, 1]) pts.push([x, y, z]);
  const hull = convexHull3D([...pts, [0, 0, 0], pts[0]!]);
  expect(hull.vertices).toHaveLength(8);
  expect(hull.indices).toHaveLength(36);
  expect(signedDistance3D(hull, [0, 0, 0])).toBeCloseTo(-1);
  expect(signedDistance3D(hull, [3, 3, 3])).toBeCloseTo(Math.sqrt(12));
  let seed = 7;
  const rand = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32 - 0.5;
  const cloud = Array.from({ length: 65 }, () => [rand(), rand(), rand()] as Vector3),
    h = convexHull3D(cloud);
  for (const v of cloud) expect(signedDistance3D(h, v)).toBeLessThan(1e-12);
  for (let i = 0; i < 60; i++) {
    const d: Vector3 = [rand(), rand(), rand()];
    expect(Vector3.dot(support3D(h, d), d)).toBeCloseTo(
      Math.max(...cloud.map((p) => Vector3.dot(p, d))),
      13,
    );
  }
  const edges = new Map<string, number>();
  for (let i = 0; i < h.indices.length; i += 3)
    for (let j = 0; j < 3; j++) {
      const a = h.indices[i + j]!,
        b = h.indices[i + ((j + 1) % 3)]!,
        k = [Math.min(a, b), Math.max(a, b)].join("/");
      edges.set(k, (edges.get(k) ?? 0) + (a < b ? 1 : -1));
    }
  expect([...edges.values()].every((n) => n === 0)).toBe(true);
  expect(() =>
    convexHull3D([
      [0, 0, 0],
      [1, 0, 0],
      [2, 0, 0],
      [0, 1, 0],
    ]),
  ).toThrow(/Coplanar/);
});
it("returns Voronoi witnesses and handles a collapsed triangle", () => {
  const a: Vector3 = [0, 0, 0],
    b: Vector3 = [1, 0, 0],
    c: Vector3 = [0, 1, 0];
  expect(barycentric3D(a, b, c, [0.25, 0.25, 3])).toEqual([0.5, 0.25, 0.25]);
  expect(closestOnTriangle(a, b, c, [1, 1, 1])).toEqual({
    point: [0.5, 0.5, 0],
    weights: [0, 0.5, 0.5],
    region: "bc",
  });
  expect(closestOnTriangle(a, a, b, [0.3, 2, 0]).point).toEqual([0.3, 0, 0]);
  expect(rayTriangle([0.2, 0.2, 2], [0, 0, -1], a, b, c)).toBe(2);
  expect(rayTriangle([1, 1, 2], [0, 0, -1], a, b, c)).toBeUndefined();
});
it("locates cap, base and curved-surface points of revolution", () => {
  for (const shape of [cone(2, 3), cylinder(2, 3), capsule3D(2, 3)]) {
    for (const d of [
      [1, 0, 0],
      [-1, 3, 2],
      [0, -1, 0],
      [0, 1, 0],
    ] as const)
      expect(signedDistance3D(shape, support3D(shape, d))).toBeCloseTo(0, 12);
    expect(signedDistance3D(shape, [0, 0, 0])).toBeLessThan(0);
    expect(signedDistance3D(shape, [0, 8, 0])).toBeGreaterThan(0);
  }
});
