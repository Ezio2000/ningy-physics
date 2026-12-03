import { expect, it, vi } from "vitest";
import {
  ParameterRegistry,
  ConfigurationStore,
  numberParameter,
  rangeParameter,
  curveParameter,
  evaluateCurve,
  structuredParameter,
  bitMaskParameter,
  booleanParameter,
  UnitSystem,
  dimensions,
  PresetRegistry,
} from "@ningy/physics-config";
const schema = {
  speed: numberParameter(1, 0, 10, { description: "speed" }),
  iterations: numberParameter(
    3,
    1,
    99,
    { description: "iteration count", updatePolicy: "next-step" },
    "integer",
  ),
  margin: numberParameter(0.1, 0, 2, { description: "index margin", updatePolicy: "rebuild" }),
  capacity: numberParameter(
    12,
    1,
    128,
    { description: "initial capacity", mutability: "initialization" },
    "integer",
  ),
};
function fresh() {
  const s = new ConfigurationStore(schema);
  s.define({ id: "defaults", level: "engine", domain: "engine" });
  s.define({ id: "world", level: "world", domain: "world", parent: "defaults" });
  s.define({ id: "cars", level: "group", domain: "vehicle", parent: "world" });
  s.define({ id: "car", level: "object", domain: "vehicle", parent: "cars" });
  return s;
}
it("keeps the primary and rollback errors on an embedded host in transactions and restores", () => {
  const store = fresh(),
    saved = store.snapshot();
  const primary = new Error("commit"),
    secondary = new Error("rollback");
  store.prepare("car", () => ({
    commit() {
      throw primary;
    },
    rollback() {
      throw secondary;
    },
  }));
  store.update("world", { margin: 0.45 });
  const queued = store.snapshot();
  vi.stubGlobal("AggregateError", undefined);
  try {
    for (const attempt of [() => store.boundary("rebuild"), () => store.restore(saved)]) {
      expect(attempt).toThrowError(
        expect.objectContaining({
          name: "AggregateError",
          cause: primary,
          errors: [primary, secondary],
        }),
      );
      expect(store.snapshot()).toEqual(queued);
    }
  } finally {
    vi.unstubAllGlobals();
  }
});
it("registers qualified metadata, compound schema fields and normalized engineering units", () => {
  const r = new ParameterRegistry(),
    s = {
      mask: bitMaskParameter(1, { description: "layers", category: "filter" }),
      range: rangeParameter([1, 3], [0, 10], { description: "range" }),
      curve: curveParameter(
        [
          [0, 0],
          [2, 4],
        ],
        { description: "curve" },
      ),
      nested: structuredParameter(
        { enabled: booleanParameter(true, { description: "enabled" }) },
        { description: "nested" },
      ),
    };
  r.register("vehicle", s, ["vehicle"]);
  expect(r.get("vehicle.mask").category).toBe("filter");
  expect(r.entries("body")).toHaveLength(0);
  expect(() =>
    r.register("another", {
      x: numberParameter(1, 0, 2, { id: "vehicle.mask", description: "duplicate" }),
    }),
  ).toThrow();
  expect(r.version).toBe(1);
  expect(s.mask.parse(0xffffffff)).toBe(0xffffffff);
  expect(() => s.mask.parse(-1)).toThrow();
  expect(() => s.range.parse([4, 1])).toThrow();
  expect(evaluateCurve(s.curve.defaultValue, 1)).toBe(2);
  expect(() =>
    s.curve.parse([
      [1, 2],
      [0, 1],
    ]),
  ).toThrow();
  expect(s.nested.parse({})).toEqual({ enabled: true });
  const units = new UnitSystem(0.01, 0.001, 1);
  expect(units.toSI(1e5, dimensions.force)).toBe(1);
  expect(units.fromSI(1, dimensions.inertia)).toBeCloseTo(1e7, 7);
});
it("atomically applies transactions at their strongest boundary without blocking unrelated edits", () => {
  const s = fresh();
  s.transaction([
    { scope: "world", set: { capacity: 64, speed: 4 } },
    { scope: "cars", set: { iterations: 8 } },
  ]);
  s.update("car", { speed: 3 });
  s.update("world", { margin: 0.6 });
  expect(s.requested("car").speed).toBe(3);
  expect(s.applied("car").speed).toBe(1);
  s.beginStep();
  expect(s.applied("car").margin).toBe(0.6);
  expect(s.applied("cars").capacity).toBe(12);
  s.update("car", { iterations: 4 });
  s.endStep();
  s.boundary("restart");
  expect(s.applied("car")).toEqual({ speed: 3, iterations: 4, margin: 0.6, capacity: 64 });
  s.reset("car", "speed");
  expect(s.applied("car").speed).toBe(4);
  const before = s.snapshot();
  expect(() =>
    s.transaction([
      { scope: "world", set: { speed: 2 } },
      { scope: "car", set: { iterations: -1 } },
    ]),
  ).toThrow();
  expect(s.snapshot()).toEqual(before);
});
it("restores staged values and retries a failed two-phase resource rebuild without a partial apply", () => {
  const s = fresh();
  let actual = 0.1,
    fail = true;
  s.prepare("car", (_prev, next) => {
    const old = actual;
    return {
      commit() {
        actual = next.margin;
        if (fail) throw new Error("allocation");
      },
      rollback() {
        actual = old;
      },
    };
  });
  s.transaction([{ scope: "world", set: { margin: 0.4, speed: 6 } }]);
  const archived = s.snapshot();
  expect(() => s.boundary("rebuild")).toThrow("allocation");
  expect(actual).toBe(0.1);
  expect(s.applied("car").speed).toBe(1);
  expect(s.waiting).toBe(1);
  const b = fresh();
  b.restore(archived);
  expect(b.snapshot()).toEqual(archived);
  fail = false;
  s.boundary("rebuild");
  b.boundary("rebuild");
  expect(s.applied("car")).toEqual(b.applied("car"));
  expect(actual).toBe(0.4);
});
it("allows an observer to submit another independent change and round-trips composed presets", () => {
  const s = fresh(),
    seen: number[] = [];
  s.subscribe((c) => {
    seen.push(c.sequence);
    if (c.sequence === 1) s.update("car", { speed: 4 });
  });
  s.update("world", { speed: 2 });
  expect(seen).toEqual([1, 2]);
  expect(s.applied("car").speed).toBe(4);
  const registry = new PresetRegistry(schema);
  registry.register("base", { speed: 2 });
  registry.register("fast", { iterations: 8 }, "base");
  const restored = new PresetRegistry(schema);
  restored.restore(registry.snapshot());
  expect(restored.compose("fast")).toEqual({ speed: 2, iterations: 8 });
});
