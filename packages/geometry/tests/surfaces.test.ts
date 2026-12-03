import { expect, it } from "vitest";
import {
  aabb3D,
  boundsOf,
  StaticBvh,
  boundingSphere,
  TriangleMesh,
  HeightField,
  CompoundGeometry3D,
  box3D,
  sphere,
  convexHull2D,
  decomposePolygon2D,
  decomposeMesh3D,
  signedDistance3D,
  triangleNormal,
  intersectsAabb,
} from "@ningy/physics-geometry";
import { Vector3, axisAngle, type Vector2 } from "@ningy/physics-math";
const p = (x: number, y: number, z: number): Vector3 => [x, y, z];
it("refits an indexed BVH and returns exact overlap candidates, closest distances and ray bounds", () => {
  let boxes = Array.from({ length: 90 }, (_, i) =>
    aabb3D(p(i % 9, i % 5, i), p((i % 9) + 1, (i % 5) + 1, i + 1)),
  );
  const b = new StaticBvh(boxes, 3);
  for (let t = 0; t < 3; t++) {
    const a = aabb3D([2, 1, 3], [8, 3, 80]),
      hits: number[] = [];
    b.query(a, (i) => {
      hits.push(i);
    });
    expect(hits.sort((a, b) => a - b)).toEqual(
      boxes.flatMap((s, i) => (intersectsAabb(s, a) ? [i] : [])),
    );
    boxes = boxes.map((s) => ({ ...s, minX: s.minX + 0.5, maxX: s.maxX + 0.5 }));
    b.refit(boxes);
  }
  const pts = Array.from({ length: 150 }, (_, i) =>
      p(Math.sin(i), Math.cos(2 * i), Math.sin(i / 7) * 3),
    ),
    s = boundingSphere(pts);
  for (const v of pts)
    expect(Vector3.length(Vector3.subtract(v, s.center))).toBeLessThanOrEqual(s.radius + 1e-12);
  expect(() => b.refit([])).toThrow();
  expect(b.nodeCount).toBeGreaterThan(1);
});
it("matches mesh BVH rays, terrain DDA and nearest witnesses against brute triangle queries", () => {
  const nx = 9,
    nz = 7,
    h = new HeightField(
      nx,
      nz,
      Array.from(
        { length: nx * nz },
        (_, i) => Math.sin(i % nx) * 0.3 + Math.cos(Math.floor(i / nx)) * 0.4,
      ),
      [0.5, 0.7],
    ),
    vertices: Vector3[] = [],
    indices: number[] = [];
  for (let i = 0; i < h.triangleCount; i++) {
    const t = h.triangle(i);
    vertices.push(...t);
    indices.push(3 * i, 3 * i + 1, 3 * i + 2);
    expect(triangleNormal(t)[1]).toBeGreaterThan(0);
  }
  const mesh = new TriangleMesh(vertices, indices);
  for (let i = 0; i < 65; i++) {
    const position: Vector3 = [(i * 0.273) % 3.9, 2, (i * 0.417) % 4.19],
      direction: Vector3 = [Math.sin(i) * 0.25, -1, Math.cos(i) * 0.2],
      a = mesh.raycast(position, direction),
      b = h.raycast(position, direction);
    expect(!!a).toBe(!!b);
    if (a && b) {
      expect(a.distance).toBeCloseTo(b.distance, 11);
      expect(a.point).toEqual(b.point.map((x) => expect.closeTo(x, 11)));
    }
    const nearest = mesh.nearest(position)!,
      other = h.nearest(position)!;
    expect(other.distance).toBeCloseTo(nearest.distance, 11);
  }
  const ids: number[] = [];
  h.query(aabb3D([1.1, -1, 1], [1.2, 2, 1.2]), (i) => {
    ids.push(i);
  });
  expect(ids.length).toBeLessThanOrEqual(2);
  expect(mesh.raycast([10, 10, 10], [0, -1, 0])).toBeUndefined();
});
it("traverses flattened compound leaf bounds with nested rotation and independent filters", () => {
  const child = new CompoundGeometry3D([
    {
      shape: box3D([1, 2, 0.5]),
      transform: { position: [4, 0, 0], orientation: [0, 0, 0, 1] },
      layer: 7,
    },
  ]);
  const root = new CompoundGeometry3D([
    {
      shape: child,
      transform: { position: [0, 1, 0], orientation: axisAngle([0, 0, 1], Math.PI / 2) },
      layer: 3,
    },
    { shape: sphere(0.5) },
  ]);
  const hits: number[] = [];
  root.query(aabb3D([-0.1, 4, -0.1], [0.1, 6, 0.1]), (i, l) => {
    hits.push(i);
    expect(l.layer).toBe(3);
  });
  expect(hits).toEqual([0]);
  expect(root.bounds.maxY).toBeCloseTo(6, 12);
});
it("partitions a closed concave L-prism into convex solids while preserving its hole and volume", () => {
  const footprint: Vector2[] = [
      [0, 0],
      [2, 0],
      [2, 1],
      [1, 1],
      [1, 2],
      [0, 2],
    ],
    vertices = [0, 1].flatMap((y) => footprint.map(([x, z]) => p(x, y, z))),
    faces: number[] = [];
  for (const t of decomposePolygon2D(footprint)) {
    const [a, b, c] = t.vertices.map((v) =>
      footprint.findIndex((q) => q[0] === v[0] && q[1] === v[1]),
    ) as [number, number, number];
    faces.push(a, b, c, c + 6, b + 6, a + 6);
  }
  for (let a = 0; a < 6; a++) {
    const b = (a + 1) % 6;
    faces.push(b, a, a + 6, b, a + 6, b + 6);
  }
  const mesh = new TriangleMesh(vertices, faces);
  mesh.assertClosed();
  expect(mesh.windingNumber([0.5, 0.5, 0.5])).toBeCloseTo(1, 10);
  expect(mesh.windingNumber([1.5, 0.5, 1.5])).toBeCloseTo(0, 10);
  const pieces = decomposeMesh3D(mesh);
  expect(pieces.length).toBe(2);
  let volume = 0;
  for (const c of pieces) {
    for (let i = 0; i < c.indices.length; i += 3) {
      const [a, b, d] = c.indices.slice(i, i + 3).map((k) => c.vertices[k]!) as [
        Vector3,
        Vector3,
        Vector3,
      ];
      volume += Vector3.dot(a, Vector3.cross(b, d)) / 6;
    }
    expect(signedDistance3D(c, [1.5, 0.5, 1.5])).toBeGreaterThan(0);
  }
  expect(volume).toBeCloseTo(3, 10);
  expect(() => decomposeMesh3D(mesh, { maximumCells: 1 })).toThrow(/budget/);
  expect(() => new TriangleMesh(vertices, faces.slice(3)).assertClosed()).toThrow();
  expect(convexHull2D(footprint).vertices.length).toBe(5);
  expect(boundsOf(vertices).maxX).toBe(2);
});
it("tests both cells beside a heightfield grid line that an axis-parallel ray lies on", () => {
  const h = new HeightField(3, 3, new Array(9).fill(0)),
    down = p(0, -1, 0),
    lowerCell = (id: number) => id < 2;
  // Vertical rays on the interior line x = 1 and on the interior vertex (1, 1).
  expect(h.raycast(p(1, 1, 0.5), down, Infinity, lowerCell)?.distance).toBe(1);
  expect(h.raycast(p(1, 1, 1), down, Infinity, lowerCell)?.distance).toBe(1);
  // Oblique in z, still on x = 1: lands on the edge triangle 5 (cell 0,1) shares with cell 1,1.
  expect(h.raycast(p(1, 1, 0.5), p(0, -1, 1), Infinity, (id) => id === 5)?.triangle).toBe(5);
});
