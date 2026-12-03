import { expect, it } from "vitest";
import { World } from "@ningy/physics-ecs";
it("migrates numeric archetypes atomically and repairs compacted rows across chunks", () => {
  const w = new World(),
    store = w.archetypes(
      "motion",
      { position: { x: "f64", y: "f32" }, mass: { kg: "f64" }, tag: { id: "u8" } },
      2,
    );
  const ids = Array.from({ length: 6 }, () => w.create());
  ids.forEach((e, i) => store.set(e.index, { position: { x: i, y: 0 }, mass: { kg: 2 } }));
  store.patch(ids[1]!.index, { tag: { id: 7 } });
  store.removeComponent(ids[3]!.index, "mass");
  w.destroy(ids[2]!);
  expect(store.get(ids[5]!.index)?.position?.x).toBe(5);
  const visited: number[] = [];
  store.editChunks(["mass", "position"], (f, keys, first, count) => {
    for (let i = 0; i < count; i++) {
      visited.push(keys[first + i]!);
      f.position.y.write(i, f.position.x.read(i) / f.mass.kg.read(i));
    }
  });
  expect(visited.sort()).toEqual([0, 1, 4, 5]);
  expect(store.get(5)?.position?.y).toBe(2.5);
  expect(store.get(1)?.tag?.id).toBe(7);
  expect(() => store.patch(1, { tag: { id: 256 } })).toThrow();
  expect(store.get(1)?.tag?.id).toBe(7);
  expect(() => store.forEachChunk(["position"], () => w.destroy(ids[0]!))).toThrow(/Defer/);
  expect(w.has(ids[0]!)).toBe(true);
});
