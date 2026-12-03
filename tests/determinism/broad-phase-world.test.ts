import { expect, it } from "vitest";
import {
  createWorld3D,
  box3D,
  sphere,
  halfSpace3D,
  openWorld,
  saveWorld,
  PhysicsWorld3D,
  DynamicAabbTree,
  BvhBroadPhase,
  SpatialHash,
  UniformGrid,
  StaticDynamicPartition,
} from "@ningy/physics";
it("rebuilds each collision index from its saved strategy while preserving contact order and replay", () => {
  for (const broadPhase of [
    new DynamicAabbTree(0.123),
    new BvhBroadPhase(2),
    new SpatialHash(0.75, 256),
    new UniformGrid(0.4, 256, 32),
    new StaticDynamicPartition(new DynamicAabbTree(0.2)),
  ]) {
    const w = createWorld3D({ timeStep: 1 / 120 }, { broadPhase });
    w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
    for (let i = 0; i < 18; i++)
      w.createBody({
        shape: i % 2 ? sphere(0.3) : box3D([0.3, 0.3, 0.3]),
        position: [(i % 3) * 0.59, Math.floor(i / 3) * 0.59 + 0.3, (i % 2) * 0.02],
      });
    for (let i = 0; i < 25; i++) w.step();
    const second = openWorld(saveWorld(w));
    if (!(second instanceof PhysicsWorld3D)) throw new Error("dimension");
    for (let i = 0; i < 40; i++) {
      w.step();
      second.step();
    }
    expect(saveWorld(second)).toEqual(saveWorld(w));
  }
});
