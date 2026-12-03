import { describe, expect, it } from "vitest";
import { ContractError, SeededRandom, ValidationError } from "@ningy/physics-core";
import {
  DependencyGraph,
  type Entity,
  SystemGroup,
  SystemScheduler,
  World,
  defineEvent,
  defineObjectComponent,
  defineResource,
  defineSoaComponent,
  defineTag,
  type System,
} from "@ningy/physics-ecs";

const Position = defineSoaComponent("Position", { value: { type: "f64", components: 3 } });
const Mass = defineSoaComponent("Mass", { value: "f64" });
const Name = defineObjectComponent<string>("Name");
const Frozen = defineTag("Frozen");

describe("World entities and components", () => {
  it("adds, reads and removes SoA, object and tag components", () => {
    const world = new World();
    const e = world.spawn();
    world.add(e, Position, { value: [1, 2, 3] });
    world.add(e, Name, "box");
    world.add(e, Frozen);
    const positions = world.storage(Position);
    const row = positions.rowOf(e);
    expect([...positions.columns.value.subarray(row * 3, row * 3 + 3)]).toEqual([1, 2, 3]);
    expect(world.storage(Name).get(e)).toBe("box");
    expect(world.has(e, Frozen)).toBe(true);
    expect(world.remove(e, Frozen)).toBe(true);
    expect(world.remove(e, Frozen)).toBe(false);
    expect(() => world.add(e, Name, "again")).toThrow(ContractError);
    expect(() => world.add(world.spawn(), Position, { value: [1, 2] })).toThrow(RangeError);
  });

  it("removes all components on despawn and rejects stale handles", () => {
    const world = new World();
    const a = world.spawn();
    const b = world.spawn();
    world.add(a, Mass, { value: 1 });
    world.add(b, Mass, { value: 2 });
    world.despawn(a);
    expect(world.isAlive(a)).toBe(false);
    expect(world.storage(Mass).size).toBe(1);
    expect(world.storage(Mass).columns.value[world.storage(Mass).rowOf(b)]).toBe(2);
    const reused = world.spawn();
    expect(world.has(reused, Mass)).toBe(false);
    expect(world.has(a, Mass)).toBe(false);
    expect(() => world.add(a, Mass, { value: 3 })).toThrow(RangeError);
    expect(() => world.despawn(a)).toThrow(RangeError);
  });

  it("keeps storages consistent with a reference model under random operations", () => {
    const world = new World({ initialEntityCapacity: 4 });
    const rng = new SeededRandom(17);
    const alive: Entity[] = [];
    const masses = new Map<Entity, number>();
    for (let step = 0; step < 3000; step++) {
      const roll = rng.nextFloat();
      if (roll < 0.4 || alive.length === 0) {
        const e = world.spawn();
        alive.push(e);
        if (rng.nextFloat() < 0.7) {
          const m = rng.range(0, 10);
          world.add(e, Mass, { value: m });
          masses.set(e, m);
        }
      } else if (roll < 0.7) {
        const index = rng.int(0, alive.length);
        const e = alive[index]!;
        alive[index] = alive[alive.length - 1]!;
        alive.pop();
        world.despawn(e);
        masses.delete(e);
      } else {
        const e = alive[rng.int(0, alive.length)]!;
        if (masses.has(e)) {
          world.remove(e, Mass);
          masses.delete(e);
        }
      }
    }
    const storage = world.storage(Mass);
    expect(storage.size).toBe(masses.size);
    for (const [entity, mass] of masses) {
      expect(storage.columns.value[storage.rowOf(entity)]).toBe(mass);
    }
    expect(world.entityCount).toBe(alive.length);
  });
});

describe("Query", () => {
  it("matches all/any/none and refreshes after structural changes", () => {
    const world = new World();
    const entities = Array.from({ length: 6 }, () => world.spawn());
    entities.forEach((e, i) => {
      world.add(e, Mass, { value: i });
      if (i % 2 === 0) world.add(e, Position);
      if (i % 3 === 0) world.add(e, Frozen);
    });
    const query = world.query({ all: [Mass, Position], none: [Frozen] });
    expect(world.query({ none: [Frozen], all: [Position, Mass] })).toBe(query);
    expect(query.collect()).toEqual([entities[2], entities[4]]);
    world.remove(entities[0]!, Frozen);
    expect(query.count).toBe(3);
    const anyQuery = world.query({ any: [Position, Frozen] });
    expect(new Set(anyQuery.collect())).toEqual(
      new Set([entities[0], entities[2], entities[3], entities[4]]),
    );
    expect(() => world.query({ none: [Frozen] })).toThrow(ContractError);
  });

  it("filters by change ticks", () => {
    const world = new World();
    const a = world.spawn();
    const b = world.spawn();
    world.advanceTick();
    world.add(a, Mass, { value: 1 });
    world.add(b, Mass, { value: 2 });
    const query = world.query({ all: [Mass], changed: [Mass] });
    const since = world.tick;
    world.advanceTick();
    world.markChanged(b, Mass);
    const changed: Entity[] = [];
    query.forEach((e) => changed.push(e), since);
    expect(changed).toEqual([b]);
    expect(query.collect().length).toBe(2);
  });
});

describe("CommandBuffer", () => {
  it("defers structural changes until flush", () => {
    const world = new World();
    const e = world.spawn();
    world.add(e, Mass, { value: 1 });
    const spawned = world.commands.spawn();
    world.commands.add(spawned, Name, "deferred");
    world.commands.despawn(e);
    world.commands.despawn(e);
    expect(world.isAlive(e)).toBe(true);
    expect(world.has(spawned, Name)).toBe(false);
    world.flush();
    expect(world.isAlive(e)).toBe(false);
    expect(world.storage(Name).get(spawned)).toBe("deferred");
    world.commands.add(e, Frozen);
    expect(() => world.flush()).toThrow(RangeError);
  });

  it("drops the commands of a failed flush instead of replaying them", () => {
    const world = new World();
    const dead = world.spawn();
    world.despawn(dead);
    let runs = 0;
    world.commands.run(() => runs++);
    world.commands.add(dead, Frozen);
    expect(() => world.flush()).toThrow(RangeError);
    expect(world.commands.size).toBe(0);
    world.flush();
    expect(runs).toBe(1);
  });
});

describe("resources and events", () => {
  it("stores typed singletons and ordered events", () => {
    const world = new World();
    const Gravity = defineResource<number>("gravity");
    expect(() => world.resources.require(Gravity)).toThrow(RangeError);
    world.resources.insert(Gravity, -9.81);
    expect(world.resources.require(Gravity)).toBe(-9.81);
    const Hit = defineEvent<{ a: number }>("hit");
    world.events(Hit).send({ a: 1 });
    world.events(Hit).send({ a: 2 });
    const seen: number[] = [];
    world.events(Hit).drain((event) => seen.push(event.a));
    expect(seen).toEqual([1, 2]);
    expect(world.events(Hit).size).toBe(0);
  });

  it("keeps worlds independent", () => {
    const first = new World();
    const second = new World();
    const e = first.spawn();
    first.add(e, Mass, { value: 5 });
    expect(second.storage(Mass).size).toBe(0);
  });
});

describe("scheduling", () => {
  function recorder(log: string[], name: string, after?: string[], before?: string[]): System {
    return {
      name,
      ...(after ? { after } : {}),
      ...(before ? { before } : {}),
      run: () => log.push(name),
    };
  }

  it("orders systems by constraints, keeping insertion order otherwise", () => {
    const log: string[] = [];
    const scheduler = new SystemScheduler()
      .add(recorder(log, "integrate", ["forces"]))
      .add(recorder(log, "broadphase"))
      .add(recorder(log, "forces", undefined, ["broadphase"]));
    scheduler.run(new World(), 1 / 60);
    expect(log).toEqual(["forces", "integrate", "broadphase"]);
  });

  it("notifies an observer around every system run", () => {
    const log: string[] = [];
    const scheduler = new SystemScheduler().add(recorder(log, "a")).add(recorder(log, "b", ["a"]));
    scheduler.observer = {
      systemStarted: (name) => log.push(`start ${name}`),
      systemFinished: (name) => log.push(`end ${name}`),
    };
    scheduler.run(new World(), 1 / 60);
    expect(log).toEqual(["start a", "a", "end a", "start b", "b", "end b"]);
    scheduler.observer = undefined;
    scheduler.run(new World(), 1 / 60);
    expect(log.slice(6)).toEqual(["a", "b"]);
  });

  it("rejects cycles and unknown dependencies", () => {
    const graph = new DependencyGraph<string>();
    graph.addNode("a", "a");
    graph.addNode("b", "b");
    graph.addEdge("a", "b");
    graph.addEdge("b", "a");
    expect(() => graph.sort()).toThrow(/cycle/);
    const scheduler = new SystemScheduler().add(recorder([], "x", ["missing"]));
    expect(() => scheduler.order).toThrow(/unknown node "missing"/);
  });

  it("runs groups as composites and passes per-system change ticks", () => {
    const log: string[] = [];
    const ticks: [number, number][] = [];
    const group = new SystemGroup("physics", ["input"]).add(recorder(log, "step")).add({
      name: "sync",
      after: ["step"],
      run: ({ tick, lastRunTick }) => {
        log.push("sync");
        ticks.push([tick, lastRunTick]);
      },
    });
    const scheduler = new SystemScheduler().add(group).add(recorder(log, "input"));
    const world = new World();
    scheduler.run(world, 0.1);
    scheduler.run(world, 0.1);
    expect(log).toEqual(["input", "step", "sync", "input", "step", "sync"]);
    expect(ticks[0]![1]).toBe(0);
    expect(ticks[1]![1]).toBe(ticks[0]![0]);
  });

  function changeReader(world: World, seen: number[]): System {
    const query = world.query({ all: [Mass], changed: [Mass] });
    return {
      name: "reader",
      run: ({ lastRunTick }) => {
        let count = 0;
        query.forEach(() => count++, lastRunTick);
        seen.push(count);
      },
    };
  }

  it("sees changes made before the first run and between runs", () => {
    const world = new World();
    const e = world.spawn();
    world.add(e, Mass, { value: 1 });
    const seen: number[] = [];
    const scheduler = new SystemScheduler().add(changeReader(world, seen));
    scheduler.run(world, 0.1);
    scheduler.run(world, 0.1);
    world.markChanged(e, Mass);
    scheduler.run(world, 0.1);
    expect(seen).toEqual([1, 0, 1]);
  });

  it("restores change-detection boundaries with the world state", () => {
    const world = new World();
    const e = world.spawn();
    world.add(e, Mass, { value: 1 });
    const seen: number[] = [];
    const scheduler = new SystemScheduler()
      .add({ name: "writer", run: () => world.markChanged(e, Mass) })
      .add({ ...changeReader(world, seen), after: ["writer"] });
    scheduler.run(world, 0.1);
    const savedWorld = world.saveState();
    const savedScheduler = scheduler.saveState();
    for (let i = 0; i < 10; i++) scheduler.run(world, 0.1);
    world.loadState(savedWorld);
    scheduler.loadState(savedScheduler);
    seen.length = 0;
    scheduler.run(world, 0.1);
    expect(seen).toEqual([1]);
  });
});

describe("large mementos", () => {
  it("loads event queues longer than the engine's argument limit", () => {
    const world = new World();
    const Tick = defineEvent<number>("Tick");
    const events = Array.from({ length: 300_000 }, (_, i) => i);
    world.events(Tick).loadState(events);
    expect(world.events(Tick).size).toBe(300_000);
  });
});

describe("world mementos", () => {
  const Hit = defineEvent<{ readonly entity: Entity }>("Hit");

  function populate(world: World): Entity[] {
    const entities: Entity[] = [];
    for (let i = 0; i < 4; i++) {
      const e = world.spawn();
      world.add(e, Position, { value: [i, 0, 0] });
      world.add(e, Name, `e${i}`);
      if (i % 2 === 0) world.add(e, Frozen);
      entities.push(e);
    }
    world.events(Hit).send({ entity: entities[0]! });
    return entities;
  }

  it("restores entities, components, events and tick, and invalidates cached queries", () => {
    const world = new World();
    const entities = populate(world);
    world.advanceTick();
    const query = world.query({ all: [Position, Frozen] });
    expect(query.count).toBe(2);
    const saved = world.saveState();
    // Diverge: despawn, spawn, edit.
    world.despawn(entities[0]!);
    const late = world.spawn();
    world.add(late, Position, { value: [9, 9, 9] });
    world.add(late, Frozen);
    world.storage(Position).columns.value[0] = 42;
    world.events(Hit).clear();
    world.advanceTick();
    expect(query.count).toBe(2);
    world.loadState(saved);
    expect(world.tick).toBe(2);
    expect(world.isAlive(entities[0]!)).toBe(true);
    expect(world.isAlive(late)).toBe(false);
    expect(world.storage(Name).get(entities[0]!)).toBe("e0");
    expect(
      world.storage(Position).columns.value[world.storage(Position).rowOf(entities[0]!) * 3],
    ).toBe(0);
    expect(query.count).toBe(2);
    const matched = new Set<Entity>();
    query.forEach((e) => matched.add(e));
    expect(matched).toEqual(new Set([entities[0], entities[2]]));
    expect(world.events(Hit).size).toBe(1);
    // Allocation continues exactly as from the saved state.
    const twin = new World();
    twin.storage(Position);
    twin.storage(Name);
    twin.storage(Frozen);
    twin.events(Hit);
    twin.loadState(saved);
    expect([world.spawn(), world.spawn()]).toEqual([twin.spawn(), twin.spawn()]);
  });

  it("loads into a fresh world with the same components", () => {
    const source = new World();
    const entities = populate(source);
    const saved = source.saveState();
    const target = new World();
    target.storage(Position);
    target.storage(Name);
    target.storage(Frozen);
    target.events(Hit);
    target.loadState(saved);
    expect(target.entityCount).toBe(4);
    expect(target.has(entities[2]!, Frozen)).toBe(true);
    expect(target.storage(Name).get(entities[3]!)).toBe("e3");
    // A component missing from the target cannot hold the saved entities.
    const partial = new World();
    partial.storage(Position);
    expect(() => partial.loadState(saved)).toThrow(ValidationError);
  });

  it("empties components registered after the save and refuses pending commands", () => {
    const world = new World();
    populate(world);
    const saved = world.saveState();
    const e = world.spawn();
    world.add(e, Mass, { value: 2 });
    world.loadState(saved);
    expect(world.storage(Mass).size).toBe(0);
    world.commands.despawn(e);
    expect(() => world.saveState()).toThrow(ContractError);
    expect(() => world.loadState(saved)).toThrow(ContractError);
  });

  it("refuses to save two event types with the same name", () => {
    const world = new World();
    world.events(defineEvent<string>("hit")).send("A");
    world.events(defineEvent<string>("hit")).send("B");
    expect(() => world.saveState()).toThrow(ContractError);
  });
});
