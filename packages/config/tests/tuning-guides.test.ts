import { it, expect } from "vitest";
import { numberParameter, withNumericGuides } from "../src/index.js";
it("keeps input validity independent of editor and starting ranges", () => {
  const original = numberParameter(10, 1, 1000, { description: "Rows per pass" }, "integer"),
    schema = withNumericGuides({ count: original }, { count: [[4, 20], [1, 48], 1] });
  expect(schema.count.parse(256)).toBe(256);
  expect(() => schema.count.parse(1001)).toThrow();
  expect(schema.count.recommendedRange).toEqual([4, 20]);
  expect(original.recommendedRange).toEqual([5, 20]);
  expect(Object.isFrozen(schema.count.displayRange)).toBe(true);
  expect(() => withNumericGuides(schema, { count: [[4, 20], [0, 48], 1] })).toThrow(/display/);
  expect(() => withNumericGuides(schema, { count: [[4, 20], [1, 48], 0.1] })).toThrow(/step/);
});
it("normalizes units, mutability and update boundaries for metadata-only clients", () => {
  const p = numberParameter(
    16,
    1,
    1024,
    { description: "Initial rows", mutability: "initialization" },
    "integer",
  );
  expect(p.updatePolicy).toBe("restart");
  expect(p.unit).toBe("1");
  expect(p.scopes).toContain("world");
});
