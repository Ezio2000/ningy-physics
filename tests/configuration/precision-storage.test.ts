import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld3D,
  ParticleSystem3D,
  openWorld,
  saveWorld,
  box3D,
  sphere,
  halfSpace3D,
} from "@ningy/physics";
import { RealColumns, BufferBudget } from "@ningy/physics-memory";
it("stores mixed widths in a single aligned buffer, including after an odd-capacity growth", () => {
  const budget = new BufferBudget(140),
    p = new RealColumns(
      ["v", "x"] as const,
      { precision: "mixed", capacity: 3, budget, growthFactor: 1.5 },
      ["x"],
    );
  expect(p.fields.x).toBeInstanceOf(Float64Array);
  expect(p.fields.v).toBeInstanceOf(Float32Array);
  expect(p.fields.x.buffer).toBe(p.fields.v.buffer);
  p.append();
  p.fields.x[0] = 1e9 + 0.1;
  p.fields.v[0] = 1 / 3;
  for (let i = 1; i < 5; i++) p.append();
  expect(p.capacity).toBe(5);
  expect(budget.reservedBytes).toBe(60);
  expect(p.fields.v[0]).toBe(Math.fround(1 / 3));
  expect(p.fields.x[0]).toBe(1e9 + 0.1);
  expect(() => p.reserve(12)).toThrow(/budget/);
  expect(p.capacity).toBe(5);
});
it("applies restart settings in a fresh world, retaining physical time and the old world's storage", () => {
  const w = createWorld3D({
    gravity: [0, 0, 0],
    memory: { initialBodyCapacity: 3, initialColliderCapacity: 4 },
  });
  const b = w.createBody({ shape: sphere(0.25), velocity: [1 / 3, 0, 0] });
  w.step();
  w.configure({ memory: { storagePrecision: "float32", initialBodyCapacity: 20 } });
  w.step();
  expect(w.configuration.current().storagePrecision).toBe("float64");
  expect(w.configuration.resolve().storagePrecision).toBe("float32");
  const again = w.restart();
  expect(again.configuration.current().storagePrecision).toBe("float32");
  expect(again.time).toBe(w.time);
  expect(again.bufferStatistics.bodies.capacity).toBe(20);
  expect(again.bufferStatistics.bodies.usedBytes * 2).toBe(w.bufferStatistics.bodies.usedBytes);
  expect(again.getBody(again.bodyAt(b.index)).velocity[0]).toBe(
    Math.fround(w.getBody(b).velocity[0]),
  );
  expect(w.getBody(b).velocity[0]).toBe(1 / 3);
  expect(w.bufferStatistics.bodies.capacity).toBe(3);
});
it("rolls back rigid creation when the proxy cannot fit in the shared buffer budget", () => {
  const options = {
    initialBodyCapacity: 1,
    initialColliderCapacity: 1,
    initialContactCapacity: 1,
    initialConstraintCapacity: 1,
    chunkSize: 1,
  };
  const probe = createWorld3D({ memory: options }),
    bytes = probe.managedBufferBytes,
    bodyBytes = probe.bufferStatistics.bodies.reservedBytes;
  const w = createWorld3D({ memory: { ...options, memoryBudget: bytes + bodyBytes } });
  const a = w.createBody({ shape: sphere(1) });
  expect(() => w.createBody({ shape: sphere(1) })).toThrow(/budget/);
  expect(w.bodyCount).toBe(1);
  expect(w.colliderCount).toBe(1);
  expect(w.getBody(a).position).toEqual([0, 0, 0]);
  w.createBody({});
  expect(w.bodyCount).toBe(2);
});
it("restores spinning anisotropic bodies, their material frames and retained manifolds in all three precisions", () => {
  for (const storagePrecision of ["float64", "mixed", "float32"] as const) {
    const w = createWorld3D({
      timeStep: 1 / 120,
      memory: { storagePrecision },
      sleepingEnabled: false,
    });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    const b = w.createBody({
      position: [0, 0.55, 0],
      shape: box3D([1, 0.5, 0.3]),
      velocity: [0.3, 0, 0],
      angularVelocity: [1, 0.3, 0.4],
      mass: 2,
      collider: { material: w.createMaterial({ anisotropicFriction: [0.8, 1, 0.9] }) },
    });
    for (let i = 0; i < 30; i++) w.step();
    const next = openWorld(saveWorld(w));
    if (!(next instanceof PhysicsWorld3D)) throw Error("dimension");
    for (let i = 0; i < 60; i++) {
      w.step();
      next.step();
    }
    expect(saveWorld(next)).toEqual(saveWorld(w));
    if (storagePrecision === "float32") {
      w.configure({ memory: { storagePrecision: "float64" } });
      const d = w.restart();
      d.step();
      expect(d.getBody(d.bodyAt(b.index)).position.every(Number.isFinite)).toBe(true);
    }
  }
});
it("keeps JS and SIMD position updates identical with float32 inputs and restores particle precision", () => {
  const run = (computeBackend: "javascript" | "wasm-simd") => {
    const w = createWorld2D({
        gravity: [0, -10],
        timeStep: 0.01,
        computeBackend,
        memory: { storagePrecision: "float32" },
      }),
      id = w.createBody({ velocity: [1 / 3, 1 / 7] });
    for (let i = 0; i < 100; i++) w.step();
    return w.getBody(id);
  };
  expect(run("javascript")).toEqual(run("wasm-simd"));
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }, { precision: "float32", capacity: 1 });
  const id = p.create({ position: [0, 0, 0], velocity: [1 / 3, 0, 0], mass: 3 });
  const q = ParticleSystem3D.fromSnapshot(p.snapshot());
  expect(q.data.fields.x).toBeInstanceOf(Float32Array);
  q.step(0.1);
  p.step(0.1);
  expect(q.state(q.at(id.index)!)).toEqual(p.state(id));
});

it("rejects values outside a narrow physical field before allocating a body or particle", () => {
  const w = createWorld2D({ memory: { storagePrecision: "float32" } });
  expect(() => w.createBody({ position: [1e150, 0] })).toThrow(/precision/);
  expect(w.bodyCount).toBe(0);
  const p = new ParticleSystem3D({}, { precision: "float32" });
  expect(() => p.create({ position: [0, 0, 0], mass: 1e45 })).toThrow(/precision/);
  expect(p.size).toBe(0);
});
