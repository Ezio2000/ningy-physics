import { BoxShape, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld3D } from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import { createCloth } from "@ningy/physics-softbody";
import { PositionBasedFluid } from "@ningy/physics-fluid";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

function ground(): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -9.81, 0] });
  const body = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(body, { shape: new BoxShape({ x: 50, y: 0.5, z: 50 }) });
  return world;
}

/** An n × n cloth (10 sub-steps) falling onto a sphere, measured while draping. */
function clothScene(n: number): PhysicsWorld3D {
  const world = ground();
  const ball = world.createBody({ type: "static", position: [0, 1, 0] });
  world.createCollider(ball, { shape: new SphereShape(0.8) });
  const system = new ParticleSystem3({ substeps: 10 }).attach(world);
  createCloth(system, {
    origin: [-1.5, 2.2, -1.5],
    edgeU: [3, 0, 0],
    edgeV: [0, 0, 3],
    resolutionU: n,
    resolutionV: n,
    mass: 1,
    radius: 0.02,
    bendCompliance: 1e-4,
  });
  for (let i = 0; i < 30; i++) world.simulate();
  return world;
}

/** `count` free granular particles poured into a pile (10 sub-steps). */
function granularScene(count: number): PhysicsWorld3D {
  const world = ground();
  const system = new ParticleSystem3({ substeps: 10 }).attach(world);
  const side = Math.ceil(Math.cbrt(count));
  for (let i = 0; i < count; i++) {
    const x = i % side;
    const y = Math.floor(i / (side * side));
    const z = Math.floor(i / side) % side;
    system.particles.add({
      position: [x * 0.11, 0.1 + y * 0.11, z * 0.11],
      mass: 0.01,
      radius: 0.05,
    });
  }
  for (let i = 0; i < 30; i++) world.simulate();
  return world;
}

/** A dam break of about `count` fluid particles (spacing 0.1, 8 sub-steps) in a 2 m wide tank. */
function damBreakScene(count: number): PhysicsWorld3D {
  const world = ground();
  const wall = (x: number, z: number, hx: number, hz: number) => {
    const body = world.createBody({ type: "static", position: [x, 1, z] });
    world.createCollider(body, { shape: new BoxShape({ x: hx, y: 1, z: hz }) });
  };
  wall(1.5, 0, 0.5, 2);
  wall(-1.5, 0, 0.5, 2);
  wall(0, 1.5, 2, 0.5);
  wall(0, -1.5, 2, 0.5);
  const system = new ParticleSystem3({ substeps: 8 }).attach(world);
  const fluid = new PositionBasedFluid(system, { spacing: 0.1 });
  // A 1 × H × 2 column against the −x wall, H chosen for `count` particles.
  const height = Math.round(count / 200) * 0.1;
  fluid.addBlock([-1, 0, -1], [0, height, 1]);
  for (let i = 0; i < 30; i++) world.simulate();
  return world;
}

export function particleCases(): BenchmarkCase[] {
  const cases: BenchmarkCase[] = [];
  for (const n of [32, 64]) {
    cases.push({
      name: `cloth ${n}x${n} particles=${n * n}`,
      items: n * n,
      warmup: 5,
      samples: 30,
      setup: () => clothScene(n),
      run: (state) => (state as PhysicsWorld3D).simulate(),
    });
  }
  for (const count of [1000, 4000]) {
    cases.push({
      name: `fluid dam break particles=${count}`,
      items: count,
      warmup: 5,
      samples: 20,
      setup: () => damBreakScene(count),
      run: (state) => (state as PhysicsWorld3D).simulate(),
    });
  }
  for (const count of [1000, 4000]) {
    cases.push({
      name: `granular particles=${count}`,
      items: count,
      warmup: 5,
      samples: 30,
      setup: () => granularScene(count),
      run: (state) => (state as PhysicsWorld3D).simulate(),
    });
  }
  return cases;
}
