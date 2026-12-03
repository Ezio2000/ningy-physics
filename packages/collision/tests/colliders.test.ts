import { expect, it } from "vitest";
import { Colliders2D, Colliders3D, type ContactGeometry } from "@ningy/physics-collision";
import { circle, sphere, halfSpace2D } from "@ningy/physics-geometry";
import { SeededRandom } from "@ningy/physics-core";
it("matches a brute-force oracle for a randomized three-dimensional cloud", () => {
  const rng = new SeededRandom(42),
    c = new Colliders3D(),
    n = 150,
    x = new Float64Array(n),
    y = x.slice(),
    z = x.slice(),
    r = x.slice();
  for (let i = 0; i < n; i++) {
    x[i] = rng.next() * 15;
    y[i] = rng.next() * 15;
    z[i] = rng.next() * 15;
    r[i] = 0.25 + rng.next();
    c.add(i, sphere(r[i]!));
  }
  c.sync(c.index, { x, y, z });
  const hits: string[] = [];
  c.detect((k) => hits.push(k.a + "/" + k.b));
  const expected: string[] = [];
  for (let i = 0; i < n; i++)
    for (let j = i + 1; j < n; j++)
      if (Math.hypot(x[j]! - x[i]!, y[j]! - y[i]!, z[j]! - z[i]!) <= r[i]! + r[j]!)
        expected.push(i + "/" + j);
  expect(hits.sort()).toEqual(expected.sort());
  expect(c.candidateCount).toBeLessThan((n * (n - 1)) / 2);
});
it("uses the correct normal for a rotated plane and filters layers in contacts and queries", () => {
  const c = new Colliders2D();
  c.add(0, circle(1), 0, { layer: 2 });
  c.add(1, halfSpace2D([0, 1]), Math.PI / 2, { mask: 2 });
  c.add(2, circle(1), 0, { mask: 0 });
  c.sync(c.index, { x: Float64Array.of(-0.5, 0, -0.5), y: new Float64Array(3) });
  const hits: ContactGeometry[] = [];
  c.detect((k) => hits.push({ ...k }));
  expect(hits).toHaveLength(1);
  expect(hits[0]!.nx).toBeCloseTo(1);
  expect(hits[0]!.depth).toBeCloseTo(0.5);
  expect(c.raycast([-3, 0], [2, 0], 2, 2)).toEqual({ key: 0, distance: 1.5 });
  expect(c.raycast([-3, 0], [1, 0], 1, 2)).toBeUndefined();
});
it("keeps tangencies, coincident centers and rays starting inside a shape well-defined", () => {
  const c = new Colliders3D();
  c.add(2, sphere(1));
  c.add(5, sphere(1));
  let seen = 0;
  c.detect((k) => {
    expect(k.nx).toBe(1);
    expect(k.depth).toBe(2);
    seen++;
  });
  expect(seen).toBe(1);
  expect(c.raycast([0, 0, 0], [0, 0, 1], 0)).toEqual({ key: 2, distance: 0 });
  expect(c.raycast([1, 0, -2], [0, 0, 1], 2)?.distance).toBe(2);
});
