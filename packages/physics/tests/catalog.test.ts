import { it, expect } from "vitest";
import { createParameterCatalog } from "@ningy/physics/configuration";
it("publishes the domain-owned editable parameters for each physical dimension", () => {
  const two = createParameterCatalog(2),
    three = createParameterCatalog(3);
  expect(two.get("fluid.restDensity").parameter.unit).toBe("kg/m²");
  expect(three.get("fluid.restDensity").parameter.unit).toBe("kg/m³");
  expect(three.entries("vehicle").some((p) => p.category === "vehicle")).toBe(true);
  expect(two.entries().some((p) => p.category === "vehicle")).toBe(false);
  expect(two.get("material.anisotropicFriction").parameter.defaultValue).toEqual([1, 1, 1]);
  expect(two.get("distance-joint.breakForce").parameter.parse("unlimited")).toBe(Infinity);
  expect(three.get("joint.frequency").parameter.unit).toBe("Hz");
});

it("describes every scalar control with independent hard, recommended and display bounds", () => {
  for (const dim of [2, 3] as const) {
    const catalog = createParameterCatalog(dim);
    for (const entry of catalog.entries()) {
      const p = entry.parameter;
      expect(p.description.length, entry.id).toBeGreaterThan(0);
      expect(p.unit, entry.id).toBeTruthy();
      expect(p.mutability, entry.id).toBeTruthy();
      expect(p.updatePolicy, entry.id).toBeTruthy();
      expect(p.scopes?.length, entry.id).toBeGreaterThan(0);
      if (p.type !== "integer" && p.type !== "float") continue;
      const limits = p as typeof p & { min: number; max: number };
      const r = p.recommendedRange!,
        d = p.displayRange!;
      expect(r[0], entry.id).toBeGreaterThanOrEqual(limits.min);
      expect(r[1], entry.id).toBeLessThanOrEqual(limits.max);
      expect(r[1], entry.id).toBeGreaterThan(r[0]);
      expect(d[0], entry.id).toBeLessThanOrEqual(r[0]);
      expect(d[1], entry.id).toBeGreaterThanOrEqual(r[1]);
      expect(p.step, entry.id).toBeGreaterThan(0);
    }
  }
  const p = createParameterCatalog(3).get("solver.velocityIterations").parameter;
  expect(p.recommendedRange).toEqual([4, 20]);
  expect(p.displayRange).toEqual([1, 48]);
  expect(p.parse(128)).toBe(128);
});
