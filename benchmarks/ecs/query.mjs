import { World } from "@ningy/physics-ecs";
import { measure } from "../../tools/benchmark/sample.mjs";

export function benchmarkEcs(count) {
  const world = new World(),
    tag = world.component();
  for (let i = 0; i < count; i++) world.set(world.create(), tag, i);
  let visits = 0;
  const query = { all: [tag] };
  const visit = () => {
    visits++;
  };
  const result = measure("ecs.query", { entities: count }, () => world.forEach(query, visit));
  if (visits !== count * (result.warmup + result.repetitions))
    throw new Error("Incorrect number of visited entities");
  return result;
}
