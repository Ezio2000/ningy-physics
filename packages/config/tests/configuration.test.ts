import { describe, expect, it } from "vitest";
import { ContractError, ValidationError } from "@ningy/physics-core";
import {
  ChangeTracker,
  ConfigurationStore,
  ParameterRegistry,
  PresetRegistry,
  bitmask,
  boolean,
  curve,
  defineSchema,
  enumeration,
  evaluateCurve,
  float,
  integer,
  range,
  vector,
  type ParameterChange,
} from "@ningy/physics-config";

const solver = defineSchema("solver", {
  strategy: enumeration(["pgs", "tgs"], { default: "pgs", description: "Solver algorithm" }),
  velocityIterations: integer({
    default: 8,
    min: 1,
    max: 256,
    recommended: [4, 30],
    description: "Velocity iterations",
    scopes: ["world", "system", "group", "object"],
  }),
  warmStarting: boolean({ default: true, description: "Reuse impulses", update: "immediate" }),
});

const material = defineSchema(
  "material",
  {
    staticFriction: float({ default: 0.6, min: 0, description: "μs", scopes: ["world", "object"] }),
    dynamicFriction: float({
      default: 0.5,
      min: 0,
      description: "μk",
      scopes: ["world", "object"],
    }),
  },
  {
    validate: (v) =>
      v.dynamicFriction > v.staticFriction ? "dynamic friction exceeds static" : undefined,
  },
);

const world = defineSchema("world", {
  gravity: vector(3, { default: [0, -9.81, 0], unit: "m/s^2", description: "Gravity" }),
  bounds: range({ default: [-1000, 1000], unit: "m", description: "World extent" }),
  layers: bitmask({ default: 0xffffffff, description: "Enabled layers" }),
  falloff: curve({
    default: [
      [0, 1],
      [10, 0],
    ],
    description: "Force falloff",
  }),
  capacity: integer({ default: 1024, min: 1, update: "restart", description: "Bodies" }),
});

function createStore(): ConfigurationStore {
  const registry = new ParameterRegistry().register(solver).register(material).register(world);
  const presets = new PresetRegistry()
    .register({ name: "precise", values: { solver: { velocityIterations: 20 } } })
    .register({
      name: "precise-tgs",
      extends: ["precise"],
      values: { solver: { strategy: "tgs" } },
    });
  return new ConfigurationStore(registry, presets);
}

describe("parameter definitions", () => {
  it("validate types, bounds and canonical forms", () => {
    const iterations = solver.parameters.velocityIterations;
    expect(() => iterations.parse(0, "p")).toThrow(ValidationError);
    expect(() => iterations.parse(2.5, "p")).toThrow(/integer/);
    expect(() => solver.parameters.strategy.parse("jacobi", "p")).toThrow(/one of/);
    const gravity = world.parameters.gravity.parse([0, -1, 0], "g");
    expect(Object.isFrozen(gravity)).toBe(true);
    expect(() => world.parameters.gravity.parse([0, 1], "g")).toThrow(/3 numbers/);
    expect(() => world.parameters.bounds.parse([5, 1], "b")).toThrow(/exceeds/);
    expect(() => world.parameters.layers.parse(-1, "l")).toThrow(ValidationError);
    expect(() =>
      world.parameters.falloff.parse(
        [
          [1, 0],
          [1, 1],
        ],
        "c",
      ),
    ).toThrow(/increase/);
    expect(evaluateCurve(world.parameters.falloff.default, 5)).toBe(0.5);
    expect(evaluateCurve(world.parameters.falloff.default, 20)).toBe(0);
  });

  it("stores the canonical frozen default instead of the caller's array", () => {
    const callerDefault = [0, -9.81, 0];
    const gravity = vector(3, { default: callerDefault, description: "Gravity" });
    expect(gravity.default).not.toBe(callerDefault);
    expect(Object.isFrozen(gravity.default)).toBe(true);
    callerDefault[1] = 42;
    expect(gravity.default).toEqual([0, -9.81, 0]);
  });

  it("rejects schemas with invalid defaults", () => {
    expect(() =>
      defineSchema("bad", { x: float({ default: -1, min: 0, description: "x" }) }),
    ).toThrow(ValidationError);
    expect(() => defineSchema("Bad_Id", {})).toThrow(RangeError);
  });
});

describe("ConfigurationStore", () => {
  it("resolves defaults → preset → world → system → group → object", () => {
    const store = createStore();
    expect(store.resolve(solver).velocityIterations).toBe(8);
    store.applyPreset("precise");
    expect(store.resolve(solver).velocityIterations).toBe(20);
    store.set(solver, { velocityIterations: 12 });
    store.set(solver, { velocityIterations: 6 }, { system: "contacts" });
    store.set(solver, { velocityIterations: 4 }, { group: "debris" });
    store.set(solver, { velocityIterations: 2 }, { object: 7 });
    expect(store.resolve(solver).velocityIterations).toBe(12);
    expect(store.resolve(solver, { system: "contacts" }).velocityIterations).toBe(6);
    expect(store.resolve(solver, { system: "contacts", group: "debris" }).velocityIterations).toBe(
      4,
    );
    expect(store.resolve(solver, { group: "debris", object: 7 }).velocityIterations).toBe(2);
    store.clear(solver, ["velocityIterations"], { object: 7 });
    expect(store.resolve(solver, { group: "debris", object: 7 }).velocityIterations).toBe(4);
    store.clear(solver);
    expect(store.resolve(solver).velocityIterations).toBe(20);
  });

  it("enforces permitted levels", () => {
    const store = createStore();
    expect(() => store.set(solver, { strategy: "tgs" }, { object: 1 })).toThrow(/object level/);
    expect(() => store.set(material, { staticFriction: 1 }, { system: "x" })).toThrow(
      ValidationError,
    );
    expect(() => store.set(solver, {}, { system: "a", group: "b" })).toThrow(ContractError);
  });

  it("caches world resolutions until the version changes", () => {
    const store = createStore();
    const first = store.resolve(solver);
    expect(store.resolve(solver)).toBe(first);
    store.set(solver, { warmStarting: false });
    expect(store.resolve(solver)).not.toBe(first);
    expect(store.version).toBe(1);
    store.set(solver, { warmStarting: false });
    expect(store.version).toBe(1);
  });

  it("commits transactions atomically and rolls back failures", () => {
    const store = createStore();
    const seen: ParameterChange[][] = [];
    store.observe((changes) => seen.push([...changes]));
    store.transaction(() => {
      store.set(solver, { velocityIterations: 10 });
      store.set(solver, { velocityIterations: 11, strategy: "tgs" });
    });
    expect(seen).toHaveLength(1);
    expect(seen[0]!.map((c) => [c.key, c.previous, c.next])).toEqual([
      ["velocityIterations", undefined, 11],
      ["strategy", undefined, "tgs"],
    ]);
    expect(() =>
      store.transaction(() => {
        store.set(solver, { velocityIterations: 99 });
        store.set(solver, { velocityIterations: -1 });
      }),
    ).toThrow(ValidationError);
    expect(store.resolve(solver).velocityIterations).toBe(11);
    expect(seen).toHaveLength(1);
  });

  it("checks cross-parameter invariants at every touched level", () => {
    const store = createStore();
    expect(() => store.set(material, { dynamicFriction: 0.9 })).toThrow(/exceeds static/);
    store.set(material, { staticFriction: 1, dynamicFriction: 0.9 });
    expect(() => store.set(material, { staticFriction: 0.1 }, { object: "ice" })).toThrow(
      /exceeds static/,
    );
    expect(store.hasObjectOverrides("ice")).toBe(false);
  });

  it("revalidates overriding layers when an inherited world or preset value changes", () => {
    const store = createStore();
    store.set(material, { dynamicFriction: 0.55 }, { object: "ice" });
    expect(() => store.set(material, { staticFriction: 0.52 })).toThrow(/exceeds static/);
    expect(store.resolve(material).staticFriction).toBe(0.6);
    const ice = store.resolve(material, { object: "ice" });
    expect(ice.dynamicFriction).toBeLessThanOrEqual(ice.staticFriction);

    const presets = new PresetRegistry().register({
      name: "slippery",
      values: { material: { staticFriction: 0.52 } },
    });
    const withPresets = new ConfigurationStore(store.registry, presets);
    withPresets.set(material, { dynamicFriction: 0.55 }, { object: 3 });
    expect(() => withPresets.applyPreset("slippery")).toThrow(/exceeds static/);
    expect(withPresets.activePresets).toEqual([]);
  });

  it("keeps numeric and string object keys distinct when coalescing and validating", () => {
    const store = createStore();
    const seen: ParameterChange[][] = [];
    store.observe((changes) => seen.push([...changes]));
    store.transaction(() => {
      store.set(material, { dynamicFriction: 0.3 }, { object: 1 });
      store.set(material, { dynamicFriction: 0.4 }, { object: "1" });
    });
    expect(seen[0]!.map((c) => [c.target, c.next])).toEqual([
      [1, 0.3],
      ["1", 0.4],
    ]);
    expect(() =>
      store.transaction(() => {
        store.set(material, { dynamicFriction: 0.2 }, { object: 2 });
        store.set(material, { dynamicFriction: 0.9 }, { object: "2" });
      }),
    ).toThrow(/exceeds static/);
    expect(store.hasObjectOverrides("2")).toBe(false);
  });

  it("reports update policies and supports a change tracker", () => {
    const store = createStore();
    const tracker = new ChangeTracker(store);
    store.set(solver, { warmStarting: false });
    store.set(world, { capacity: 4096 });
    expect(tracker.isDirty("solver")).toBe(true);
    const changes = tracker.take();
    expect(changes.map((c) => c.update)).toEqual(["immediate", "restart"]);
    expect(tracker.hasPending).toBe(false);
    tracker.dispose();
    store.set(solver, { warmStarting: true });
    expect(tracker.hasPending).toBe(false);
  });

  it("composes presets with inheritance and rejects unknown names", () => {
    const store = createStore();
    store.applyPreset("precise-tgs");
    expect(store.resolve(solver)).toMatchObject({ strategy: "tgs", velocityIterations: 20 });
    expect(store.activePresets).toEqual(["precise-tgs"]);
    expect(() => store.applyPreset("missing")).toThrow(ValidationError);
    expect(store.activePresets).toEqual(["precise-tgs"]);
  });

  it("round-trips snapshots and JSON documents", () => {
    const store = createStore();
    store.applyPreset("precise");
    store.set(world, { gravity: [0, -1.62, 0] });
    store.set(solver, { velocityIterations: 3 }, { system: "contacts" });
    store.set(solver, { velocityIterations: 5 }, { group: "ragdoll" });
    store.set(material, { staticFriction: 0.9 }, { object: 42 });
    const snapshot = store.snapshot();
    const json = JSON.parse(JSON.stringify(snapshot)) as unknown;

    store.set(world, { gravity: [0, 0, 0] });
    store.clear(material, undefined, { object: 42 });
    store.set(solver, { velocityIterations: 1 }, { object: 9 });
    store.restore(snapshot);
    expect(store.snapshot()).toEqual(snapshot);

    const fresh = createStore();
    fresh.restore(json);
    expect(fresh.resolve(world).gravity).toEqual([0, -1.62, 0]);
    expect(fresh.resolve(solver, { system: "contacts" }).velocityIterations).toBe(3);
    expect(fresh.resolve(material, { object: 42 }).staticFriction).toBe(0.9);
    expect(fresh.resolve(solver).velocityIterations).toBe(20);
  });

  it("validates untrusted documents without partial application", () => {
    const store = createStore();
    store.set(solver, { velocityIterations: 9 });
    const base = store.snapshot();
    expect(() => store.restore({ format: "other" })).toThrow(ValidationError);
    expect(() =>
      store.restore({ ...base, world: { solver: { velocityIterations: "x" } } }),
    ).toThrow(ValidationError);
    expect(() => store.restore({ ...base, world: { unknown: {} } })).toThrow(/unknown schema/);
    expect(() => store.restore({ ...base, schemaVersions: { solver: 99 } })).toThrow(/newer/);
    expect(store.resolve(solver).velocityIterations).toBe(9);
  });

  it("lists parameters for tooling", () => {
    const store = createStore();
    const found = store.registry.describe("friction").map((d) => d.id);
    expect(found).toEqual(["material.staticFriction", "material.dynamicFriction"]);
  });
});
