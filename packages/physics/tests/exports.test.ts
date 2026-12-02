import { expect, it } from "vitest";
import { createWorld2D } from "@ningy/physics/d2";
import { createWorld3D } from "@ningy/physics/d3";
import * as physics from "@ningy/physics";
it("exposes working ESM entry points with shared factory identities", () => {
  expect(createWorld2D).toBe(physics.createWorld2D);
  expect(createWorld3D).toBe(physics.createWorld3D);
  expect(createWorld2D().bodyCount).toBe(0);
  expect(createWorld3D().bodyCount).toBe(0);
});
