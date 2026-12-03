import { expect, it } from "vitest";
import { World, ResourceKey } from "@ningy/physics-ecs";
const clock = new ResourceKey<number>("clock");
function register(w: World) {
  const position = w.component<number>({ name: "position" }),
    tag = w.tag("selected"),
    material = w.shared<{ name: string }>({ name: "material" }, (s) => s.name),
    path = w.buffer<number>("path");
  const table = w.archetypes("simulation", { p: { x: "f64" }, v: { x: "f64" } }, 2);
  w.resources.declare(clock);
  w.systems.register({
    name: "move",
    run(world) {
      table.editChunks(["p", "v"], (f, _, __, n) => {
        for (let i = 0; i < n; i++)
          f.p.x.write(i, f.p.x.read(i) + f.v.x.read(i) * world.resources.get(clock));
      });
    },
  });
  return { position, tag, material, path, table };
}
it("restores registry, dense order, change stamps, resources and the next entity allocation", () => {
  const original = new World(),
    s = register(original);
  original.resources.set(clock, 0.5);
  const ids = Array.from({ length: 8 }, () => original.create());
  ids.forEach((id, i) => {
    original.set(id, s.position, i);
    original.set(id, s.material, { name: "wood" });
    original.set(id, s.path, [i, i + 1]);
    s.table.set(id.index, { p: { x: i }, v: { x: 1 } });
    if (i % 2 === 0) original.addTag(id, s.tag);
  });
  s.table.removeComponent(0, "v");
  s.table.removeComponent(2, "v");
  s.table.patch(0, { v: { x: 3 } });
  original.destroy(ids[1]!);
  original.destroy(ids[6]!);
  original.update();
  const saved = original.snapshot();
  const restored = World.fromSnapshot(saved, register);
  expect(restored.snapshot()).toEqual(saved);
  expect(restored.has(ids[0]!)).toBe(false);
  expect(restored.resources.get(clock)).toBe(0.5);
  const a = original.create(),
    b = restored.create();
  expect([a.index, a.generation]).toEqual([b.index, b.generation]);
  original.update();
  restored.update();
  expect(restored.snapshot()).toEqual(original.snapshot());
});
it("requires a matching registry and rejects stale entity references before returning a restored world", () => {
  const w = new World(),
    component = w.component<number>({ name: "n" }),
    e = w.create();
  w.set(e, component, 10);
  const s = w.snapshot();
  expect(() =>
    World.fromSnapshot(s, (other) => {
      other.tag("n");
    }),
  ).toThrow();
  const invalid = { ...s, stores: [{ ...s.stores[0]!, state: { clock: 1, rows: [[99, 1, 10]] } }] };
  expect(() =>
    World.fromSnapshot(invalid, (other) => {
      other.component({ name: "n" });
    }),
  ).toThrow();
  expect(w.get(e, component)).toBe(10);
  w.defer(() => w.destroy(e));
  expect(() => w.snapshot()).toThrow(/Flush/);
});
