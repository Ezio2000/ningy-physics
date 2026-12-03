import { expect, it } from "vitest";
import {
  createWorld3D,
  createWorld2D,
  box3D,
  sphere,
  capsule3D,
  halfSpace3D,
  convexHull2D,
  saveWorld,
  type BodyId,
} from "@ningy/physics";
const pose = (x: number, y = 0, z = 0) => ({
  position: [x, y, z] as const,
  orientation: [0, 0, 0, 1] as const,
});
it("filters and sorts ray and shape hits, including sensors, layers and initial overlaps", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    ground = w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), position: [0, -4, 0] });
  const back = w.createBody({
      type: "static",
      shape: box3D([0.25, 1, 1]),
      position: [4, 0, 0],
      collider: { layer: 2 },
    }),
    front = w.createBody({
      type: "kinematic",
      shape: sphere(0.5),
      position: [2, 0, 0],
      collider: { sensor: true },
    });
  const hits = w.queries.raycast([0, 0, 0], [7, 0, 0], Infinity, {}, "all");
  expect(hits.map((x) => x.body)).toEqual([front, back]);
  expect(hits[0]!.distance).toBeCloseTo(1.5);
  expect(hits[1]!.normal[0]).toBeCloseTo(-1, 10);
  expect(w.queries.raycast([0, 0, 0], [1, 0, 0], 4, { sensors: "exclude", mask: 2 })?.body).toEqual(
    back,
  );
  expect(w.queries.raycast([0, 0, 0], [1, 0, 0], 3, { exclude: front })).toBeUndefined();
  expect(
    w.queries.shapeCast(capsule3D(0.3, 0.4), pose(0), [10, 0, 0], { bodyTypes: ["static"] })
      ?.fraction,
  ).toBeCloseTo(0.345, 10);
  expect(w.queries.shapeCast(sphere(0.7), pose(0), [0, -10, 0])?.point[1]).toBeCloseTo(-4, 11);
  expect(w.queries.pointQuery([2, 0, 0]).map((h) => h.body)).toEqual([front]);
  expect(w.queries.nearest([0, -3.8, 0])?.body).toEqual(ground);
  expect(w.queries.aabb([3.5, -0.1, -0.1], [4.5, 0.1, 0.1])).toEqual([back]);
  expect(w.queries.aabb([0, -5, 0], [0, -4, 0])).toEqual([ground]);
  expect(
    w.queries.raycast([0, 0, 0], [1, 0, 0], 4, { accept: (b) => b.index === back.index }, "any")
      ?.body,
  ).toEqual(back);
});
it("batches against one synchronized state and computes rigid point velocities", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    id = w.createBody({
      shape: box3D([0.5, 0.5, 0.5]),
      position: [3, 0, 0],
      velocity: [1, 2, 3],
      angularVelocity: [0, 0, 2],
    });
  expect(w.getBodyType(id)).toBe("dynamic");
  expect(w.velocityAtPoint(id, [4, 0, 0])).toEqual([1, 4, 3]);
  const before = saveWorld(w),
    results = w.queries.batch([
      { kind: "ray", origin: [0, 0, 0], direction: [1, 0, 0] },
      { kind: "nearest", point: [3, 0, 0] },
      { kind: "cast", shape: sphere(0.5), pose: pose(0), displacement: [5, 0, 0] },
    ]);
  expect(results.map((x) => x?.body)).toEqual([id, id, id]);
  expect(saveWorld(w)).toEqual(before);
  const flat = createWorld2D(),
    poly = flat.createBody({
      shape: convexHull2D([
        [0, 0],
        [2, 0],
        [0, 2],
      ]),
      position: [0, 1],
      angularVelocity: 3,
    });
  expect(flat.velocityAtPoint(poly, [2, 1])).toEqual([0, 6]);
  const near = flat.queries.nearest([0, 3]);
  expect(near?.body).toEqual(poly);
  expect(near?.normal).toHaveLength(2);
});
it("does not exclude a recycled entity with an old query handle", () => {
  const w = createWorld3D(),
    old = w.createBody({ shape: sphere(1) });
  w.destroyBody(old);
  const next: BodyId = w.createBody({ shape: sphere(1) });
  expect(w.queries.pointQuery([0, 0, 0], { exclude: old })[0]?.body).toEqual(next);
});

it("keeps exclusions local to the owning world and invalidates supports on teleport", () => {
  const w = createWorld3D(),
    other = createWorld3D(),
    id = w.createBody({ shape: sphere(1) }),
    foreign = other.createBody({ shape: sphere(1) });
  expect(w.queries.pointQuery([0, 0, 0], { exclude: foreign })[0]?.body).toBe(id);
  w.setPosition(id, [4, 0, 0]);
  w.setLinearVelocity(id, [1, 0, 0]);
  expect(w.queries.pointQuery([0, 0, 0])).toHaveLength(0);
  expect(w.resolveBody(id.index, id.generation)).toBe(id);
  expect(w.getBody(id).velocity).toEqual([1, 0, 0]);
});
