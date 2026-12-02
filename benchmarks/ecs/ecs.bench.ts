import { World, defineSoaComponent, defineTag } from "@ningy/physics-ecs";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

const Position = defineSoaComponent("Position", { value: { type: "f64", components: 3 } });
const Velocity = defineSoaComponent("Velocity", { value: { type: "f64", components: 3 } });
const Frozen = defineTag("Frozen");

function populate(count: number): World {
  const world = new World({ initialEntityCapacity: count });
  for (let i = 0; i < count; i++) {
    const e = world.spawn();
    world.add(e, Position, { value: [i, 0, 0] });
    world.add(e, Velocity, { value: [1, 0, 0] });
    if (i % 10 === 0) world.add(e, Frozen);
  }
  return world;
}

/** Joined iteration over two SoA components excluding a tag, as a movement system would run. */
export function ecsCases(): BenchmarkCase[] {
  const cases: BenchmarkCase[] = [];
  for (const count of [1e3, 1e4, 1e5, 1e6]) {
    cases.push({
      name: `ecs query+update n=${count.toExponential(0)}`,
      items: count,
      warmup: count >= 1e6 ? 3 : 10,
      samples: count >= 1e6 ? 10 : 50,
      setup: () => {
        const world = populate(count);
        return { world, query: world.query({ all: [Position, Velocity], none: [Frozen] }) };
      },
      run: (state) => {
        const { world, query } = state as { world: World; query: ReturnType<World["query"]> };
        const positions = world.storage(Position);
        const velocities = world.storage(Velocity);
        const p = positions.columns.value;
        const v = velocities.columns.value;
        query.forEach((entity) => {
          const pi = positions.rowOf(entity) * 3;
          const vi = velocities.rowOf(entity) * 3;
          p[pi] = p[pi]! + v[vi]! * 0.016;
        });
      },
    });
  }
  cases.push({
    name: "ecs spawn+despawn n=1e4",
    items: 1e4,
    samples: 30,
    setup: () => new World({ initialEntityCapacity: 1e4 }),
    run: (state) => {
      const world = state as World;
      const entities = [];
      for (let i = 0; i < 1e4; i++) {
        const e = world.spawn();
        world.add(e, Position);
        entities.push(e);
      }
      for (const e of entities) world.despawn(e);
    },
  });
  return cases;
}
