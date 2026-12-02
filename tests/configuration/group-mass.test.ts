import { it, expect } from "vitest";
import {
  createParameterCatalog,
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

it("keeps friction-only overrides independent of density and migrates mass authored before layers existed", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    shape = box3D([1, 1, 1]);
  const implicit = w.createBody({
      shape,
      collider: { materialOverride: { dynamicFriction: 0.1 } },
    }),
    material = w.createBody({
      position: [4, 0, 0],
      shape,
      collider: { material: w.createMaterial({ density: 4 }) },
    }),
    authored = w.createBody({
      position: [8, 0, 0],
      shape,
      mass: 6,
      inertia: 2,
      centerOfMass: [0.25, 0, 0],
    });
  const { massLayers, ...legacy } = w.snapshot();
  expect(massLayers).toBeDefined();
  const c = PhysicsWorld3D.fromSnapshot(legacy),
    i = c.bodyAt(implicit.index),
    m = c.bodyAt(material.index),
    a = c.bodyAt(authored.index);
  c.createBodyGroup("override", { mass: 3 });
  c.setBodyGroup(i, "override");
  c.setBodyGroup(i);
  expect(c.getMassDistribution(i).mass).toBe(1);
  c.setBodyGroup(m, "override");
  expect(c.getMassDistribution(m).mass).toBe(3);
  c.setBodyGroup(m);
  expect(c.getMassDistribution(m).mass).toBe(32);
  c.setBodyGroup(a, "override");
  expect(c.getMassDistribution(a)).toMatchObject({
    mass: 6,
    inertia: [2, 2, 2, 0, 0, 0],
    centerOfMass: [0.25, 0, 0],
  });
});

it("edits independent mass sources atomically and uses the same dimensioned schemas in editors", () => {
  const w = createWorld2D(),
    shape = box2D([1, 1]),
    b = w.createBody({ shape, mass: 2, inertia: 7 });
  w.configureBody(b, { mass: 5 });
  expect(w.getMassDistribution(b).inertia).toBe(7);
  expect(() => w.configureBodyGroup("missing", { mass: 2 })).toThrow();
  w.createBodyGroup("missing");
  w.setBodyGroup(b, "missing");
  w.replaceBodyGroupMassOverrides("missing", { density: 2 });
  w.replaceBodyMassOverrides(b, {});
  expect(w.getMassDistribution(b).mass).toBe(8);
  expect(w.getMassDistribution(b).inertia).toBeCloseTo(16 / 3);
  const flat = createParameterCatalog(2),
    spatial = createParameterCatalog(3);
  expect(flat.get("body.density").parameter.unit).toBe("kg/m²");
  expect(spatial.get("body.density").parameter.unit).toBe("kg/m³");
  expect(() => spatial.get("body.inertia").parameter.parse([1, 1, 5, 0, 0, 0])).toThrow();
  expect(spatial.get("angular-drive.maximum").parameter.unit).toBe("N·m");
  expect(flat.get("joint-linear-axis.lower").parameter.parse(-1)).toBe(-1);
});
