import { expect, it } from "vitest";
import { SpatialHash3D } from "@ningy/physics-particles";
it("visits coincident particles in distant clouds exactly once per pair", () => {
  const grid = new SpatialHash3D(),
    axis = Float64Array.of(0, 2 ** 55, 2 ** 55, -(2 ** 55), -(2 ** 55));
  grid.rebuild({ x: axis, y: axis, z: axis }, axis.length, 1);
  const visits: string[] = [];
  grid.forEachPair((a, b) => visits.push(a + "/" + b));
  expect(visits.sort()).toEqual(["1/2", "3/4"]);
});
