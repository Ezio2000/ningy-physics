import { expect, it } from "vitest";
import {
  Configuration,
  PresetRegistry,
  numberParameter,
  vectorParameter,
  booleanParameter,
} from "@ningy/physics-config";
const schema = {
  iterations: numberParameter(8, 1, 64, { description: "iterations" }, "integer"),
  gravity: vectorParameter<readonly [number, number]>([0, -10], { description: "gravity" }),
  debug: booleanParameter(false, { description: "debug", scopes: ["engine", "world"] }),
};
it("resolves engine through object overrides, caches, and resumes inheritance on reset", () => {
  const engine = new Configuration(schema),
    preset = engine.child("preset"),
    world = preset.child("world"),
    system = world.child("system"),
    group = system.child("group"),
    body = group.child("object");
  engine.update({ iterations: 4 });
  group.update({ iterations: 12 });
  expect(body.get("iterations")).toBe(12);
  const prior = body.resolve();
  expect(body.resolve()).toBe(prior);
  const version = body.version;
  group.reset("iterations");
  expect(body.get("iterations")).toBe(4);
  expect(body.version).toBeGreaterThan(version);
  expect(() => body.update({ debug: true })).toThrow();
});
it("validates a whole transaction, takes ownership and round-trips its JSON overrides", () => {
  const config = new Configuration(schema, "world");
  const calls: number[] = [];
  const unsubscribe = config.subscribe(() => calls.push(config.get("iterations")));
  const gravity: [number, number] = [1, 2];
  config.update({ gravity });
  gravity[0] = 80;
  expect(config.get("gravity")).toEqual([1, 2]);
  const before = config.snapshot();
  expect(() =>
    config.transaction((d) => {
      d.gravity = [3, 4];
      d.iterations = 0;
    }),
  ).toThrow();
  expect(config.snapshot().overrides).toBe(before.overrides);
  expect(calls).toEqual([8]);
  config.transaction((d) => {
    d.iterations = 20;
    delete d.gravity;
  });
  unsubscribe();
  config.restore(JSON.parse(JSON.stringify(before)));
  expect(config.get("iterations")).toBe(8);
  expect(calls).toEqual([8, 20]);
  expect(() => config.restore({ version: 2 })).toThrow();
  expect(() => config.restore({ version: 1, scope: "world", overrides: { unknown: 1 } })).toThrow();
});
it("composes validated presets in priority order", () => {
  const presets = new PresetRegistry(schema);
  presets.register("base", { iterations: 4 });
  presets.register("precision", { iterations: 32 }, "base");
  expect(presets.compose("precision", "base")).toEqual({ iterations: 4 });
  expect(() => presets.register("invalid", { iterations: 0 })).toThrow();
});

it("rejects non-record snapshot overrides without clearing existing values", () => {
  const config = new Configuration(schema, "world");
  config.update({ iterations: 19 });
  for (const overrides of [new Map(), new Date(), [], null]) {
    expect(() => config.restore({ version: 1, scope: "world", overrides })).toThrow();
    expect(config.get("iterations")).toBe(19);
  }
});
