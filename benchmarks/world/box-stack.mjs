import { createWorld3D, halfSpace3D, box3D } from "@ningy/physics";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkBoxStacks(columns = 40, levels = 5) {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2, sleepingEnabled: false });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const shape = box3D([0.6, 0.5, 0.45]);
  for (let j = 0; j < columns; j++)
    for (let i = 0; i < levels; i++) w.createBody({ shape, position: [2 * j, 0.5 + i, 0] });
  return measure("world.box-stacks", { columns, levels, hz: 120, substeps: 2 }, () => w.step());
}
