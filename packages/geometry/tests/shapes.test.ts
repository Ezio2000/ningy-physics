import { expect, it } from "vitest";
import {
  circle,
  sphere,
  halfSpace2D,
  halfSpace3D,
  signedDistance2D,
  signedDistance3D,
} from "@ningy/physics-geometry";
it("measures signed distances in both dimensions", () => {
  expect(signedDistance2D(circle(2), [3, 4])).toBe(3);
  expect(signedDistance2D(halfSpace2D([0, 2]), [2, -3])).toBe(-3);
  expect(signedDistance3D(sphere(2), [1, 2, 2])).toBe(1);
  expect(signedDistance3D(halfSpace3D([0, 0, 5]), [1, 2, -1])).toBe(-1);
  expect(() => circle(-1)).toThrow();
  expect(() => halfSpace3D([0, 0, 0])).toThrow();
});
