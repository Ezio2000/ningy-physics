import { it, expect } from "vitest";
import { World, SystemScheduler, SystemGroup, ResourceKey, EventQueue } from "@ningy/physics-ecs";
it("topologically schedules groups, preserves registration ties and rejects cycles before execution", () => {
  const s = new SystemScheduler<string[]>(),
    g = new SystemGroup<string[]>("update");
  g.systems.register({
    name: "integrate",
    after: ["force"],
    run: (a) => {
      a.push("integrate");
    },
  });
  g.systems.register({
    name: "force",
    run: (a) => {
      a.push("force");
    },
  });
  s.register({
    name: "present",
    after: ["update"],
    run: (a) => {
      a.push("present");
    },
  });
  s.register(g);
  s.register({
    name: "begin",
    before: ["update"],
    run: (a) => {
      a.push("begin");
    },
  });
  const ran: string[] = [];
  s.run(ran);
  expect(ran).toEqual(["begin", "force", "integrate", "present"]);
  s.register({ name: "cycle", after: ["present"], before: ["begin"], run: (a) => a.push("bad") });
  expect(() => s.run(ran)).toThrow(/Cyclic/);
  expect(ran).toHaveLength(4);
  s.remove("cycle");
  s.remove("update");
  expect(() => s.run(ran)).toThrow(/Unknown dependency/);
});
it("reuses cached matches across value updates and invalidates them on same-size structural edits", () => {
  const w = new World(),
    a = w.create(),
    b = w.create(),
    c = w.create(),
    pos = w.component<number>({ name: "position" }),
    tag = w.tag("active"),
    optional = w.component<number>();
  w.set(a, pos, 1);
  w.set(b, pos, 2);
  w.addTag(a, tag);
  const q = w.compile({ all: [pos, tag], optional: [optional] });
  expect(q.size).toBe(1);
  const version = pos.version;
  q.forEach((e) => w.set(e, pos, 9));
  expect(w.get(a, pos)).toBe(9);
  expect(q.size).toBe(1);
  expect(q.refreshCount).toBe(1);
  const changed: number[] = [];
  pos.forEachChanged(version, (k) => changed.push(k));
  expect(changed).toEqual([a.index]);
  w.remove(a, tag);
  w.addTag(b, tag);
  const matches: number[] = [];
  q.forEachBatch(1, (keys) => matches.push(...keys));
  expect(matches).toEqual([b.index]);
  expect(q.refreshCount).toBe(2);
  expect(() => q.forEach(() => w.set(c, pos, 7))).toThrow(/Defer/);
  expect(w.lookup("active")).toBe(tag);
  expect(() => w.tag("active")).toThrow();
});
it("interns shared values, validates atomic buffers and keeps resources world-local", () => {
  const w = new World(),
    a = w.create(),
    b = w.create();
  const shared = w.shared<{ id: string }>({ name: "material" }, (v) => v.id);
  w.set(a, shared, { id: "wood" });
  w.set(b, shared, { id: "wood" });
  expect(w.get(a, shared)).toBe(w.get(b, shared));
  expect(shared.distinctValues).toBe(1);
  w.destroy(b);
  w.remove(a, shared);
  expect(shared.distinctValues).toBe(0);
  const buf = w.buffer<number>("weights", (v) => {
    if (typeof v !== "number" || v < 0) throw new Error("Invalid weight");
    return v;
  });
  w.set(a, buf, [2]);
  expect(() => buf.edit(a.index, (v) => v.push(-1))).toThrow();
  expect(w.get(a, buf)).toEqual([2]);
  const r = new ResourceKey<number>("dt");
  w.resources.set(r, 0.1);
  expect(w.resources.get(r)).toBe(0.1);
  expect(() => new World().resources.get(r)).toThrow();
});
it("defers emissions made by observers and still delivers after one observer fails", () => {
  const q = new EventQueue<number>(),
    seen: number[] = [];
  q.subscribe((x) => {
    if (x === 1) {
      q.emit(2);
      throw new Error("observer failure");
    }
  });
  q.subscribe((x) => seen.push(x));
  q.emit(1);
  expect(() => q.dispatch()).toThrow();
  expect(seen).toEqual([1]);
  q.dispatch();
  expect(seen).toEqual([1, 2]);
  const w = new World(),
    events: string[] = [];
  w.events.subscribe((e) => events.push(e.type));
  w.systems.register({
    name: "spawn",
    run: (world) =>
      world.defer(() => {
        world.create();
      }),
  });
  w.update();
  expect(events).toEqual(["created"]);
});
