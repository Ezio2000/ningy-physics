import { expect, it } from "vitest";
import { createWorld3D, sphere, halfSpace3D } from "@ningy/physics";
it("prunes thousands of colliders, refits on motion and rebuilds after swap removal", () => {
  const w = createWorld3D({ gravity: [0, 0, 0], frequency: 100 }),
    shape = sphere(0.25),
    ids = Array.from({ length: 2048 }, (_, i) =>
      w.createBody({ type: i === 10 ? "dynamic" : "static", shape, position: [i * 2, 0, 0] }),
    );
  const id = ids[10]!;
  expect(w.raycast([20, 0, 3], [0, 0, -1], 6)?.body).toBe(id);
  expect(w.queryStatistics.candidates).toBeLessThan(6);
  for (let j = 0; j < 12; j++) expect(w.queries.nearest([20, 0.4, 0], 0.3)?.body).toBe(id);
  expect(w.queryStatistics.refits).toBe(0);
  expect(w.queryStatistics.rebuilds).toBe(1);
  w.setPosition(id, [-3, 0, 0]);
  expect(w.queries.raycast([20, 0, 3], [0, 0, -1], 6)).toBeUndefined();
  expect(w.queries.nearest([-3, 0, 0], 0.4)?.body).toBe(id);
  expect(w.queryStatistics.refits).toBe(1);
  w.setLinearVelocity(id, [10, 0, 0]);
  w.step();
  expect(
    w.queries.shapeCast(
      sphere(0.1),
      { position: [-2.9, 0, 2], orientation: [0, 0, 0, 1] },
      [0, 0, -4],
    )?.body,
  ).toBe(id);
  w.destroyBody(id);
  expect(w.queries.aabb([-3.5, -1, -1], [-2.5, 1, 1])).toEqual([]);
  expect(w.queryStatistics.rebuilds).toBe(2);
  const recycled = w.createBody({ shape, position: [-3, 0, 0] });
  expect(w.queries.nearest([-3, 0, 0])?.body).toBe(recycled);
  expect(recycled.generation).not.toBe(id.generation);
});
it("returns the analytic sorted hit list and respects negative signed distances and infinite planes", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] });
  const centers = Array.from(
      { length: 64 },
      (_, i) => [i * 0.5, Math.sin(i) * 0.5, Math.cos(i) * 0.2] as const,
    ),
    ids = centers.map((p, i) =>
      w.createBody({ position: p, shape: sphere(0.3), collider: { layer: i % 2 ? 2 : 1 } }),
    );
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), position: [0, -5, 0] });
  for (let k = 0; k < 40; k++) {
    const y = Math.sin(k * 0.2) * 0.6,
      z = Math.cos(k * 0.5) * 0.25,
      expected = centers
        .flatMap(([x, cy, cz], i) => {
          const disc = 0.3 ** 2 - (y - cy) ** 2 - (z - cz) ** 2;
          return i % 2 === 0 && disc >= 0 ? [{ id: ids[i], d: x + 2 - Math.sqrt(disc) }] : [];
        })
        .sort((a, b) => a.d - b.d);
    const hits = w.queries.raycast([-2, y, z], [1, 0, 0], 40, { mask: 1 }, "all");
    expect(hits.map((h) => h.body)).toEqual(expected.map((e) => e.id));
    hits.forEach((h, i) => expect(h.distance).toBeCloseTo(expected[i]!.d, 6));
  }
  expect(w.queries.nearest([100, -6, 0])?.separation).toBeCloseTo(-1);
  expect(w.queries.nearest(centers[8]!, 0)?.body).toBe(ids[8]);
});
