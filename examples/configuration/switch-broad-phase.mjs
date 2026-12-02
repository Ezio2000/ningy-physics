import { createWorld3D, box3D } from "@ningy/physics";
const w = createWorld3D({ collision: { broadPhaseStrategy: "bvh", bvhLeafCapacity: 2 } });
w.createBody({ shape: box3D([0.5, 0.5, 0.5]) });
w.configureSystem("collision", { broadPhaseStrategy: "spatial-hash", spatialHashCellSize: 0.75 });
console.log({
  requested: w.configuration.resolve().broadPhaseStrategy,
  applied: w.broadPhaseDescription,
});
w.step();
console.log({ applied: w.broadPhaseDescription, changes: w.configuration.parameters.history });
