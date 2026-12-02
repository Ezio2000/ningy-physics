import { it, expect } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld3D,
  box2D,
  box3D,
  openWorld,
  saveWorld,
} from "@ningy/physics";
it("inherits mass or density as one choice and honors local inertia and centers independently", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] });
  w.createBodyGroup("stock", { density: 2, linearDamping: 0.1 });
  const shape = box3D([1, 1, 1]),
    a = w.createBody({ shape, group: "stock" }),
    b = w.createBody({ shape, position: [5, 0, 0], group: "stock", mass: 3, inertia: 2 });
  expect(w.getMassDistribution(a).mass).toBe(16);
  expect(w.getMassDistribution(b).mass).toBe(3);
  w.configureBodyGroup("stock", { density: 4, centerOfMass: [0.25, 0, 0] });
  expect(w.getMassDistribution(a).mass).toBe(32);
  expect(w.getMassDistribution(b).inertia).toEqual([2, 2, 2, 0, 0, 0]);
  expect(w.getMassDistribution(b).centerOfMass).toEqual([0.25, 0, 0]);
  w.configureBody(a, { mass: 5 });
  w.configureBodyGroup("stock", { mass: 6 });
  expect(w.getMassDistribution(a).mass).toBe(5);
  const copy = openWorld(saveWorld(w));
  if (!(copy instanceof PhysicsWorld3D)) throw Error("dimension");
  const A = copy.bodyAt(a.index);
  copy.resetBodyParameters(A, "mass");
  expect(copy.getMassDistribution(A).mass).toBe(6);
  copy.setBodyGroup(A);
  expect(copy.getMassDistribution(A).mass).toBe(1);
  expect(copy.getMassDistribution(A).centerOfMass).toEqual([0, 0, 0]);
  expect(w.getMassDistribution(a).mass).toBe(5);
});
it("rejects an unsatisfiable group update before changing any member", () => {
  const w = createWorld2D();
  w.createBodyGroup("assorted", { mass: 3, gravityFactor: 0.4 });
  const finite = w.createBody({ shape: box2D([1, 1]), group: "assorted" }),
    point = w.createBody({ group: "assorted" });
  expect(() => w.configureBodyGroup("assorted", { density: 4, gravityFactor: 1 })).toThrow(
    /finite geometry/,
  );
  expect(w.getMassDistribution(finite).mass).toBe(3);
  expect(w.getMassDistribution(point).mass).toBe(3);
  expect(w.getBodyParameters(finite).gravityFactor).toBe(0.4);
  expect(w.getMassDistribution(w.createBody({ group: "assorted" })).mass).toBe(3);
});
