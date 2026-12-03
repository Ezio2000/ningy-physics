import { it, expect } from "vitest";
import {
  convexHull2D,
  convexHull3D,
  minkowskiPolygon,
  minkowskiPolyhedron,
  minkowskiSupport2D,
  minkowskiSupport3D,
  support2D,
  support3D,
  barycentric2D,
  closestOnTriangle2D,
  intersectSegments2D,
} from "../src/index.js";
import { Vector2, Vector3 } from "@ningy/physics-math";
it("merges polygon boundaries in linear output size and matches all vertex sum supports", () => {
  const a = convexHull2D([
      [-2, -1],
      [2, -1],
      [2, 1],
      [-2, 1],
    ]),
    b = convexHull2D([
      [1, -1],
      [2, 0],
      [1, 2],
      [-1, 1],
    ]);
  for (const op of ["sum", "difference"] as const) {
    const m = minkowskiPolygon(a, b, op);
    expect(m.vertices.length).toBeLessThanOrEqual(a.vertices.length + b.vertices.length);
    for (let i = 0; i < 200; i++) {
      const d: Vector2 = [Math.cos(i), Math.sin(i)],
        expected = Math.max(
          ...a.vertices.flatMap((u) =>
            b.vertices.map((v) =>
              Vector2.dot(d, op === "sum" ? Vector2.add(u, v) : Vector2.subtract(u, v)),
            ),
          ),
        );
      expect(Vector2.dot(d, support2D(m, d))).toBeCloseTo(expected, 10);
      expect(Vector2.dot(d, minkowskiSupport2D(a, b, d, op))).toBeCloseTo(expected, 10);
    }
  }
});
it("matches a spatial materialized difference hull to direct support queries", () => {
  const a = convexHull3D([
      [3, 0, 0],
      [4, 0, 0],
      [3, 2, 0],
      [3, 0, 1],
    ]),
    b = convexHull3D([
      [-3, 0, 0],
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]),
    m = minkowskiPolyhedron(a, b, "difference");
  for (let i = 0; i < 35; i++) {
    const d: Vector3 = [Math.cos(i * 0.4), Math.sin(i), Math.cos(i * 0.17)];
    expect(Vector3.dot(support3D(m, d), d)).toBeCloseTo(
      Vector3.dot(minkowskiSupport3D(a, b, d, "difference"), d),
      10,
    );
  }
});
it("classifies planar Voronoi regions and distinguishes crossing, touching and overlapping segments", () => {
  expect(barycentric2D([0, 0], [2, 0], [0, 2], [0.4, 0.6])).toEqual([0.5, 0.2, 0.3]);
  expect(closestOnTriangle2D([0, 0], [2, 0], [0, 2], [4, 0]).region).toBe("b");
  expect(closestOnTriangle2D([0, 0], [2, 0], [0, 2], [0.2, 0.2]).region).toBe("face");
  const a = { a: [-2, 0] as Vector2, b: [2, 0] as Vector2 };
  expect(intersectSegments2D(a, { a: [-1, 0], b: [4, 0] })).toEqual({
    kind: "overlap",
    segment: { a: [-1, 0], b: [2, 0] },
  });
  expect(intersectSegments2D(a, { a: [1, 1], b: [1, -1] })).toEqual({
    kind: "point",
    point: [1, 0],
  });
  expect(intersectSegments2D(a, { a: [1, 1], b: [1, 1] })).toBeUndefined();
});
