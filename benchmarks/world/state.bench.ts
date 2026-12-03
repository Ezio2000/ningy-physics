import {
  PhysicsWorld3D,
  type PhysicsWorldState,
  decodeWorldState,
  encodeWorldState,
} from "@ningy/physics-world";
import { BoxShape } from "@ningy/physics-collision";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

/** Settled columns of boxes (sleeping off) with their contacts: the state rollback saves each step. */
function stackedWorld(bodies: number): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -9.81, 0], sleep: { enabled: false } });
  const side = Math.ceil(Math.sqrt(bodies / 5));
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, {
    shape: new BoxShape({ x: side * 1.5 + 2, y: 0.5, z: side * 1.5 + 2 }),
  });
  const box = new BoxShape({ x: 0.4, y: 0.4, z: 0.4 });
  for (let i = 0; i < bodies; i++) {
    const column = Math.floor(i / 5);
    const body = world.createBody({
      position: [
        (column % side) * 3 - side * 1.5,
        0.4 + (i % 5) * 0.85,
        Math.floor(column / side) * 3 - side * 1.5,
      ],
    });
    world.createCollider(body, { shape: box });
  }
  for (let i = 0; i < 60; i++) world.simulate();
  return world;
}

export function stateCases(): BenchmarkCase[] {
  const cases: BenchmarkCase[] = [];
  for (const bodies of [1000, 10000]) {
    const samples = bodies >= 10000 ? 30 : 120;
    cases.push({
      name: `saveState bodies=${bodies}`,
      items: bodies,
      warmup: 5,
      samples,
      setup: () => stackedWorld(bodies),
      run: (state) => void (state as PhysicsWorld3D).saveState(),
    });
    cases.push({
      name: `loadState bodies=${bodies}`,
      items: bodies,
      warmup: 5,
      samples,
      setup: () => {
        const world = stackedWorld(bodies);
        return { world, saved: world.saveState() };
      },
      run: (state) => {
        const s = state as { world: PhysicsWorld3D; saved: PhysicsWorldState };
        s.world.loadState(s.saved);
      },
    });
    cases.push({
      name: `encodeWorldState bodies=${bodies}`,
      items: bodies,
      warmup: 3,
      samples: samples / 2,
      setup: () => stackedWorld(bodies).saveState(),
      run: (state) => void encodeWorldState(state as PhysicsWorldState),
    });
    cases.push({
      name: `decode + checked load bodies=${bodies}`,
      items: bodies,
      warmup: 3,
      samples: samples / 2,
      setup: () => {
        const world = stackedWorld(bodies);
        return { world, bytes: encodeWorldState(world.saveState()) };
      },
      run: (state) => {
        const s = state as { world: PhysicsWorld3D; bytes: Uint8Array };
        s.world.loadState(decodeWorldState(s.bytes, 3));
      },
    });
  }
  return cases;
}
