import { expect, it } from "vitest";
import {
  createWorld3D,
  box3D,
  halfSpace3D,
  sphere,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
it("installs a rebuilt collision strategy only at a fixed boundary and restores deferred desired values", () => {
  const w = createWorld3D({
    collision: { broadPhaseStrategy: "dynamic-aabb-tree", fatAabbMargin: 0.2 },
  });
  expect(w.broadPhaseDescription).toEqual({ kind: "dynamic-aabb-tree", options: { margin: 0.2 } });
  w.configureSystem("collision", {
    broadPhaseStrategy: "spatial-hash",
    spatialHashCellSize: 0.625,
  });
  expect(w.configuration.resolve().broadPhaseStrategy).toBe("spatial-hash");
  expect(w.broadPhaseDescription?.kind).toBe("dynamic-aabb-tree");
  const other = openWorld(saveWorld(w));
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(other.broadPhaseDescription?.kind).toBe("dynamic-aabb-tree");
  w.step();
  other.step();
  expect(w.broadPhaseDescription).toEqual({
    kind: "spatial-hash",
    options: { cellSize: 0.625, maxCellsPerProxy: 512 },
  });
  expect(saveWorld(other)).toEqual(saveWorld(w));
  w.configuration.resetCollision("broadPhaseStrategy");
  w.step();
  expect(w.broadPhaseDescription?.kind).toBe("dynamic-aabb-tree");
});
it("reduces a flat support to its centroid and respects positive and negative resting offsets", () => {
  for (const restOffset of [0.1, -0.1]) {
    const w = createWorld3D({
      timeStep: 1 / 120,
      collision: { contactOffset: 0.2, restOffset, maximumManifoldPoints: 1 },
    });
    const b = w.createBody({ shape: box3D([0.5, 0.5, 0.5]), position: [0, 1, 0] });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let i = 0; i < 360; i++) w.step();
    expect(w.getBody(b).position).toEqual([
      expect.closeTo(0, 10),
      expect.closeTo(0.5 + restOffset, 2),
      expect.closeTo(0, 10),
    ]);
    expect(w.getContacts()).toHaveLength(1);
  }
  const w = createWorld3D({ gravity: [0, 0, 0], collision: { contactOffset: 0.1 } });
  w.createBody({ shape: sphere(0.5), type: "static" });
  const b = w.createBody({ shape: sphere(0.5), position: [1.05, 0, 0], velocity: [0.1, 0, 0] });
  w.step();
  expect(w.getContacts()).toHaveLength(1);
  expect(w.getContacts()[0]!.normalImpulse).toBe(0);
  expect(w.getBody(b).velocity[0]).toBe(0.1);
});
it("persists composed custom presets and updates solver and collision scopes independently", () => {
  const w = createWorld3D();
  w.configure({ solver: { velocityIterations: 13 }, collision: { gjkTolerance: 1e-9 } });
  w.configuration.savePreset("my-rig");
  w.configuration.resetWorld();
  w.applyPreset("my-rig");
  expect(w.configuration.resolve().velocityIterations).toBe(13);
  w.configureSystem("collision", { gjkTolerance: 2e-8 });
  w.configureSystem("solver", { velocityIterations: 8 });
  const cfg = w.configuration.snapshot();
  const other = createWorld3D();
  other.configuration.restore(cfg);
  expect(other.configuration.resolve()).toEqual(w.configuration.resolve());
  expect(other.configuration.presetNames()).toContain("my-rig");
  expect(() =>
    other.configure({ collision: { gjkIterations: 0 }, solver: { velocityIterations: 71 } }),
  ).toThrow();
  expect(other.configuration.resolve().velocityIterations).toBe(8);
});
