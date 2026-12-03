import { expect, it } from "vitest";
import { createWorld2D, createWorld3D } from "@ningy/physics-world";
import { halfSpace3D, sphere } from "@ningy/physics-geometry";
it("executes commands at tick boundaries and retains a fixed configuration across substeps", () => {
  const world = createWorld2D({ substeps: 2, timeStep: 0.1 });
  const seen: number[] = [];
  world.on("before-substep", (dt) => {
    seen.push(dt);
    world.configure({ substeps: 1 });
  });
  const body = world.createBody({});
  world.defer(() => world.destroyBody(body));
  world.step();
  world.step();
  expect(seen).toEqual([0.05, 0.05, 0.1]);
  expect(world.hasBody(body)).toBe(false);
  expect(world.time).toBe(0.2);
});
it("rejects foreign or stale handles and rolls back a partially constructed body", () => {
  const a = createWorld3D(),
    b = createWorld3D();
  const old = a.createBody({ shape: sphere(1) });
  a.destroyBody(old);
  expect(() =>
    a.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]), collider: { restitution: 2 } }),
  ).toThrow();
  expect(a.bodyCount).toBe(0);
  const fresh = a.createBody({ shape: sphere(1) });
  expect(() => a.getBody(old)).toThrow();
  expect(() => b.getBody(fresh)).toThrow();
});
it("limits catch-up and retains fractional simulated time", () => {
  const w = createWorld3D({ timeStep: 0.1, maxFrameDelta: 0.55, maxStepsPerFrame: 2 });
  const r = w.advance(0.8);
  expect(r.steps).toBe(2);
  expect(r.alpha).toBeCloseTo(0.5);
  expect(r.droppedTime).toBeCloseTo(0.55);
  expect(w.advance(0.05).steps).toBe(1);
  expect(() => w.advance(-0.1)).toThrow();
});
