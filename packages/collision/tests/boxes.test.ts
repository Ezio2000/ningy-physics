import { expect, it } from "vitest";
import { Colliders3D, Colliders2D, type ContactGeometry } from "@ningy/physics-collision";
import { box3D, box2D, circle, halfSpace3D } from "@ningy/physics-geometry";
import { SeededRandom } from "@ningy/physics-core";
import { rotateVector, unitQuaternion, Vector3, type Quaternion } from "@ningy/physics-math";
it("clips a square face to four distinct surface features with opposing witness points", () => {
  const c = new Colliders3D();
  c.add(0, box3D([1, 0.5, 0.5]));
  c.add(1, box3D([1, 0.5, 0.5]));
  c.sync(c.index, {
    x: Float64Array.of(0, 0.3),
    y: Float64Array.of(0, 0.9),
    z: Float64Array.of(0, 0),
  });
  const hits: ContactGeometry[] = [];
  c.detect((v) => hits.push({ ...v }));
  expect(hits).toHaveLength(4);
  expect(new Set(hits.map((h) => h.feature)).size).toBe(4);
  for (const h of hits) {
    expect(h.ny).toBe(1);
    expect(h.depth).toBeCloseTo(0.1);
    expect(h.ray).toBeCloseTo(0.5);
    expect(h.rby).toBeCloseTo(-0.5);
  }
});
it("distinguishes a thin rotated rectangle from its bounding sphere in rays and overlaps", () => {
  const c = new Colliders2D();
  c.add(0, box2D([2, 0.1]), Math.PI / 2);
  c.add(1, circle(0.1));
  c.sync(c.index, { x: Float64Array.of(0, 0.8), y: Float64Array.of(0, 1) });
  let hits = 0;
  c.detect(() => hits++);
  expect(hits).toBe(0);
  expect(c.raycast([1, 1], [-1, 0], 2)?.key).toBe(1);
  c.remove(1);
  expect(c.raycast([1, 1], [-1, 0], 2)?.distance).toBeCloseTo(0.9, 12);
  expect(c.raycast([0.2, 3], [0, -1])).toBeUndefined();
});
it("matches independent vertex projections on 15 axes for random oriented solids", () => {
  const rng = new SeededRandom(39851);
  const axes = (q: Quaternion) =>
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ].map((v) => rotateVector(q, v as unknown as Vector3));
  const vertices = (u: Vector3[], h: Vector3, p: Vector3) =>
    Array.from(
      { length: 8 },
      (_, mask) =>
        [0, 1, 2].map(
          (k) =>
            p[k]! + u.reduce((sum, e, j) => sum + ((mask >> j) & 1 ? 1 : -1) * h[j]! * e[k]!, 0),
        ) as unknown as Vector3,
    );
  for (let i = 0; i < 350; i++) {
    const spin = (): Quaternion =>
      unitQuaternion([rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5, rng.next() - 0.5]);
    const qa = spin(),
      qb = spin(),
      a = axes(qa),
      b = axes(qb),
      h: Vector3 = [1, 0.4, 0.2],
      k: Vector3 = [0.6, 0.9, 0.35],
      center: Vector3 = [rng.next() * 3 - 1.5, rng.next() * 3 - 1.5, rng.next() * 3 - 1.5];
    const va = vertices(a, h, [0, 0, 0]),
      vb = vertices(b, k, center);
    const expected = [...a, ...b, ...a.flatMap((u) => b.map((v) => Vector3.cross(u, v)))].every(
      (n) => {
        const aa = va.map((p) => Vector3.dot(p, n)),
          bb = vb.map((p) => Vector3.dot(p, n));
        return Math.min(...aa) <= Math.max(...bb) && Math.min(...bb) <= Math.max(...aa);
      },
    );
    const set = new Colliders3D();
    set.add(0, box3D(h), qa);
    set.add(1, box3D(k), qb);
    set.sync(set.index, {
      x: Float64Array.of(0, center[0]),
      y: Float64Array.of(0, center[1]),
      z: Float64Array.of(0, center[2]),
    });
    const hits: ContactGeometry[] = [];
    set.detect((v) => hits.push({ ...v }));
    expect(hits.length > 0).toBe(expected);
    expect(hits.length).toBeLessThanOrEqual(4);
    for (const v of hits) {
      expect(v.depth).toBeGreaterThanOrEqual(0);
      expect(Math.hypot(v.nx, v.ny, v.nz)).toBeCloseTo(1, 10);
    }
  }
});
it("retains all four corners of a flat box on a half-space", () => {
  const c = new Colliders3D();
  c.add(0, box3D([1, 0.5, 1]));
  c.add(1, halfSpace3D([0, 1, 0]));
  c.sync(c.index, { x: new Float64Array(2), y: Float64Array.of(0.49, 0), z: new Float64Array(2) });
  let count = 0;
  c.detect((p) => {
    expect(p.depth).toBeCloseTo(0.01);
    count++;
  });
  expect(count).toBe(4);
});
