import { PhysicsWorld3D } from "@ningy/physics-world";
import { BoxShape, SphereShape } from "@ningy/physics-collision";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

/**
 * Columns of boxes and spheres dropped onto a ground box. Columns are spaced
 * so they do not topple into each other; sleeping is disabled so every step
 * simulates every body (worst case).
 */
function columnsScene(bodies: number, hz: number): PhysicsWorld3D {
  const world = new PhysicsWorld3D({
    gravity: [0, -9.81, 0],
    timeStep: 1 / hz,
    sleep: { enabled: false },
  });
  const columnHeight = 5;
  const columns = Math.ceil(bodies / columnHeight);
  const side = Math.ceil(Math.sqrt(columns));
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, {
    shape: new BoxShape({ x: side * 1.5 + 2, y: 0.5, z: side * 1.5 + 2 }),
  });
  const box = new BoxShape({ x: 0.4, y: 0.4, z: 0.4 });
  const sphere = new SphereShape(0.4);
  let created = 0;
  for (let c = 0; c < columns && created < bodies; c++) {
    const x = (c % side) * 3 - side * 1.5;
    const z = Math.floor(c / side) * 3 - side * 1.5;
    for (let h = 0; h < columnHeight && created < bodies; h++, created++) {
      const body = world.createBody({ position: [x, 0.4 + h * 0.85, z] });
      world.createCollider(body, { shape: created % 4 === 3 ? sphere : box });
    }
  }
  for (let i = 0; i < hz; i++) world.simulate();
  return world;
}

export function worldCases(): BenchmarkCase[] {
  const cases: BenchmarkCase[] = [];
  for (const [bodies, hz] of [
    [100, 60],
    [1000, 60],
    [1000, 120],
    [1000, 240],
    [10000, 60],
  ] as const) {
    cases.push({
      name: `world step bodies=${bodies} ${hz}Hz`,
      items: bodies,
      warmup: 10,
      samples: bodies >= 10000 ? 30 : 120,
      setup: () => columnsScene(bodies, hz),
      run: (state) => (state as PhysicsWorld3D).simulate(),
    });
  }
  return cases;
}
