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
