import { PhysicsWorld2D } from "@ningy/physics-world";
import { CircleShape2, PolygonShape2 } from "@ningy/physics-collision";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

/**
 * Columns of boxes and circles on a ground box, spaced so they do not
 * topple into each other; sleeping is disabled so every step simulates
 * every body (worst case). Same layout as the 3D scene, flattened.
 */
function columnsScene(bodies: number, hz: number): PhysicsWorld2D {
  const world = new PhysicsWorld2D({
    gravity: [0, -9.81],
    timeStep: 1 / hz,
    sleep: { enabled: false },
  });
  const columnHeight = 5;
  const columns = Math.ceil(bodies / columnHeight);
  const ground = world.createBody({ type: "static", position: [0, -0.5] });
  world.createCollider(ground, { shape: PolygonShape2.box(columns * 1.5 + 2, 0.5) });
  const box = PolygonShape2.box(0.4, 0.4);
  const circle = new CircleShape2(0.4);
  let created = 0;
  for (let c = 0; c < columns && created < bodies; c++) {
    const x = c * 3 - columns * 1.5;
    for (let h = 0; h < columnHeight && created < bodies; h++, created++) {
      const body = world.createBody({ position: [x, 0.4 + h * 0.85] });
      world.createCollider(body, { shape: created % 4 === 3 ? circle : box });
    }
  }
  for (let i = 0; i < hz; i++) world.simulate();
  return world;
}

/** Box pyramid with `rows` rows (rows·(rows+1)/2 bodies), settled for one second, sleeping off. */
function pyramidScene(rows: number): PhysicsWorld2D {
  const world = new PhysicsWorld2D({ gravity: [0, -10], sleep: { enabled: false } });
  const ground = world.createBody({ type: "static", position: [0, -0.5] });
  world.createCollider(ground, { shape: PolygonShape2.box(rows + 10, 0.5) });
  const box = PolygonShape2.box(0.5, 0.5);
  for (let row = 0; row < rows; row++) {
    for (let i = 0; i < rows - row; i++) {
      const body = world.createBody({ position: [i * 1.05 - (rows - 1 - row) * 0.525, 0.5 + row] });
      world.createCollider(body, { shape: box });
    }
  }
  for (let i = 0; i < 60; i++) world.simulate();
  return world;
}

/**
 * `chains` chains of 20 revolute-jointed links hanging from static anchors,
 * released horizontally and spaced so they never touch: a joint-only load
 * (one joint per body), sleeping off, measured mid-swing.
 */
function chainsScene(chains: number): PhysicsWorld2D {
  const world = new PhysicsWorld2D({ gravity: [0, -10], sleep: { enabled: false } });
  const link = PolygonShape2.box(0.25, 0.05);
  for (let c = 0; c < chains; c++) {
    const x0 = c * 12;
    let previous = world.createBody({ type: "static", position: [x0, 0] });
    for (let i = 0; i < 20; i++) {
      const body = world.createBody({ position: [x0 + 0.25 + i * 0.5, 0] });
      world.createCollider(body, { shape: link, density: 20 });
      world.createJoint({
        type: "revolute",
        bodyA: previous,
        bodyB: body,
        anchor: [x0 + i * 0.5, 0],
      });
      previous = body;
    }
  }
  for (let i = 0; i < 30; i++) world.simulate();
  return world;
}

export function world2Cases(): BenchmarkCase[] {
  const cases: BenchmarkCase[] = [];
  for (const [bodies, hz] of [
    [1000, 60],
    [10000, 60],
  ] as const) {
    cases.push({
      name: `2D world step bodies=${bodies} ${hz}Hz`,
      items: bodies,
      warmup: 10,
      samples: bodies >= 10000 ? 30 : 120,
      setup: () => columnsScene(bodies, hz),
      run: (state) => (state as PhysicsWorld2D).simulate(),
    });
  }
  for (const rows of [20, 40]) {
    const bodies = (rows * (rows + 1)) / 2;
    cases.push({
      name: `2D pyramid step rows=${rows} bodies=${bodies}`,
      items: bodies,
      warmup: 10,
      samples: 60,
      setup: () => pyramidScene(rows),
      run: (state) => (state as PhysicsWorld2D).simulate(),
    });
  }
  for (const chains of [50, 200]) {
    cases.push({
      name: `2D chains joints=${chains * 20}`,
      items: chains * 20,
      warmup: 10,
      samples: 60,
      setup: () => chainsScene(chains),
      run: (state) => (state as PhysicsWorld2D).simulate(),
    });
  }
  return cases;
}
