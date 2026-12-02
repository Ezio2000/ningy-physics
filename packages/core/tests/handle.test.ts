import { expect, it } from "vitest";
import { HandleTable } from "@ningy/physics-core";

it("recycles slots while rejecting old and foreign identities", () => {
  const a = new HandleTable<"entity">();
  const b = new HandleTable<"entity">();
  const first = a.allocate();
  expect(a.has(b.allocate())).toBe(false);
  a.release(first);
  const replacement = a.allocate();
  expect(replacement.index).toBe(first.index);
  expect(replacement.generation).toBe(first.generation + 1);
  expect(a.at(first.index)).toBe(replacement);
  expect(() => a.release(first)).toThrow(RangeError);
  expect(a.size).toBe(1);
});
