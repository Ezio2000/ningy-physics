import { expect, it } from "vitest";
import {
  createWorld2D,
  BackendRegistry,
  javascriptBackend,
  openWorld,
  saveWorld,
  ParticleSystem3D,
  computeCapabilities,
  createPositionBackend,
  circle,
  box2D,
  halfSpace2D,
  type BroadPhase,
} from "@ningy/physics";
import { dimensions } from "@ningy/physics-config";
function custom(counter: { calls: number }, version = 1) {
  const r = new BackendRegistry();
  r.register("custom/counted", version, () => ({
    kind: "custom/counted",
    advance(p, n, dt, m, s) {
      counter.calls++;
      javascriptBackend.advance(p, n, dt, m, s);
    },
    state: {
      capture: () => counter.calls,
      restore: (x) => {
        if (typeof x !== "number") throw Error();
        counter.calls = x;
      },
    },
  }));
  return r;
}
it("steps a registered compute backend, restores executable state and checks availability and version", () => {
  const count = { calls: 0 },
    w = createWorld2D(
      { frequency: 100, compute: { computeBackend: "custom/counted" }, gravity: [0, 0] },
      { backends: custom(count) },
    );
  const b = w.createBody({ velocity: [2, 0] });
  for (let i = 0; i < 7; i++) w.step();
  expect(count.calls).toBe(7);
  expect(w.getBody(b).position[0]).toBeCloseTo(0.14, 12);
  const archive = saveWorld(w),
    nextCount = { calls: 0 };
  expect(() => openWorld(archive)).toThrow(/backend/);
  expect(() => openWorld(archive, { algorithms2D: { backends: custom(nextCount, 2) } })).toThrow(
    /version/,
  );
  const next = openWorld(archive, { algorithms2D: { backends: custom(nextCount) } });
  expect(nextCount.calls).toBe(7);
  w.step();
  next.step();
  expect(saveWorld(next)).toEqual(saveWorld(w));
  if (computeCapabilities().wasm)
    expect(createPositionBackend("auto", undefined, "scalar").kind).toBe("wasm");
  const t = { calls: 0 },
    p = new ParticleSystem3D({ computeBackend: "custom/counted" }, {}, custom(t));
  p.create({ position: [0, 0, 0] });
  p.step(0.1);
  const t2 = { calls: 0 },
    q = ParticleSystem3D.fromSnapshot(p.snapshot(), undefined, custom(t2));
  q.step(0.1);
  expect(t2.calls).toBe(2);
});
it("uses manual clocks, physical unit scales and runtime bounds with transition events", () => {
  const w = createWorld2D({
    frequency: 100,
    timeUnitScale: 0.001,
    lengthScale: 0.01,
    massScale: 0.001,
    gravity: [0, 0],
    worldBounds: { min: [-1, -1], max: [1, 1] },
  });
  expect(w.units.toSI(250, dimensions.length)).toBe(2.5);
  expect(w.frequency).toBe(100);
  expect(w.advanceHostTime(20).steps).toBe(2);
  const b = w.createBody({ velocity: [100, 0] });
  const events = w.events;
  w.advance(0.02);
  expect(w.getOutsideBounds()).toEqual([b]);
  expect(events.drain().map((e) => e.kind)).toContain("bounds-exit");
  w.configure({ boundsPolicy: "clamp", simulationMode: "manual" });
  expect(w.advance(1).steps).toBe(0);
  w.step();
  expect(w.getBody(b).position[0]).toBe(1);
  expect(w.getBody(b).velocity[0]).toBe(0);
  expect(events.drain().map((e) => e.kind)).toContain("bounds-enter");
  expect(() => w.configure({ frequency: 120, timeStep: 0.1 })).toThrow();
  expect(() => w.configure({ worldBounds: { min: [1, 1], max: [0, 2] } })).toThrow();
  w.configureSystem("compute", { batchSize: 64 });
  expect(w.configuration.resolve().batchSize).toBe(64);
  const cfg = w.configuration.snapshot();
  w.configureSystem("compute", { batchSize: 2 });
  w.configuration.restore(cfg);
  expect(w.configuration.resolve().batchSize).toBe(64);
});
it("canonicalizes unordered broad-phase output for deterministic contact physics", () => {
  const phase = (reverse: boolean): BroadPhase => ({
    pairs(_f, rows, visit) {
      const pairs = [];
      for (let i = 0; i < rows.length; i++)
        for (let j = i + 1; j < rows.length; j++) pairs.push([rows[i]!, rows[j]!] as const);
      if (reverse) pairs.reverse();
      for (const [a, b] of pairs) visit(a, b);
    },
  });
  function run(reverse: boolean) {
    const w = createWorld2D(
      { determinismMode: "ordered", gravity: [0, -8], timeStep: 0.01 },
      { broadPhase: phase(reverse) },
    );
    w.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
    for (let i = 0; i < 4; i++)
      w.createBody({
        position: [0.02 * (i % 2), i * 0.43 + 0.22],
        shape: i % 2 ? circle(0.24) : box2D([0.28, 0.24]),
      });
    for (let i = 0; i < 100; i++) w.step();
    return w.getBodyIds().map((id) => w.getBody(id));
  }
  expect(run(true)).toEqual(run(false));
});
