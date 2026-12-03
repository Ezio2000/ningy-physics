import { expect, it } from "vitest";
import { World } from "@ningy/physics-ecs";
it("queries component combinations and defers destruction until flush", () => {
  const world = new World(),
    position = world.component<number>(),
    tag = world.component<boolean>();
  const a = world.create(),
    b = world.create(),
    c = world.create();
  world.set(a, position, 1);
  world.set(b, position, 2);
  world.set(b, tag, true);
  world.set(c, tag, true);
  const found: number[] = [];
  world.forEach({ all: [position], none: [tag] }, (e) => {
    found.push(e.index);
    world.defer(() => world.destroy(e));
  });
  expect(found).toEqual([a.index]);
  expect(world.has(a)).toBe(true);
  world.flush();
  expect(world.get(b, position)).toBe(2);
  expect(() => world.get(a, position)).toThrow();
  const both: number[] = [];
  world.forEach({ any: [position, tag] }, (e) => both.push(e.index));
  expect(both.sort()).toEqual([b.index, c.index]);
  expect(() => world.get(b, new World().component())).toThrow();
});
it("retains subsequent commands after a failure and forbids mutation while querying", () => {
  const world = new World(),
    e = world.create();
  expect(() => world.forEach({}, () => world.destroy(e))).toThrow();
  world.defer(() => {
    throw new Error("command failed");
  });
  world.defer(() => world.destroy(e));
  expect(() => world.flush()).toThrow();
  expect(world.has(e)).toBe(true);
  world.flush();
  expect(world.has(e)).toBe(false);
});
