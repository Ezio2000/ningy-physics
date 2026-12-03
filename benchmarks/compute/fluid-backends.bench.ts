import { Worker } from "node:worker_threads";
import { BoxShape } from "@ningy/physics-collision";
import type { WorkerSpawner } from "@ningy/physics-compute";
import { PhysicsWorld3D } from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import {
  type FluidKernels,
  PositionBasedFluid,
  ScalarFluidKernels,
  createWasmFluidKernels,
} from "@ningy/physics-fluid";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

const spawn: WorkerSpawner = (entry) => {
  const worker = new Worker(
    `const { parentPort } = require("node:worker_threads");
     (${entry})((m) => parentPort.postMessage(m), (h) => parentPort.on("message", h));`,
    { eval: true },
  );
  return {
    post: (message) => worker.postMessage(message),
    listen: (handler) => worker.on("message", handler),
    terminate: () => void worker.terminate(),
  };
};

/** Walls of a 2 × 2 m tank on a ground box. */
function tank(world: PhysicsWorld3D): void {
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 50, y: 0.5, z: 50 }) });
  const wall = (x: number, z: number, hx: number, hz: number) => {
    const body = world.createBody({ type: "static", position: [x, 1, z] });
    world.createCollider(body, { shape: new BoxShape({ x: hx, y: 1, z: hz }) });
  };
  wall(1.5, 0, 0.5, 2);
  wall(-1.5, 0, 0.5, 2);
  wall(0, 1.5, 2, 0.5);
  wall(0, -1.5, 2, 0.5);
}

/** A collapsing column (`dam`) or a settled pool of about `count` particles. */
function scene(kernels: FluidKernels, count: number, dam: boolean): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -9.81, 0] });
  tank(world);
  const system = new ParticleSystem3({ substeps: 8 }).attach(world);
  const fluid = new PositionBasedFluid(system, { spacing: 0.1, kernels });
  const height = Math.round(count / (dam ? 200 : 400)) * 0.1;
  fluid.addBlock(dam ? [-1, 0, -1] : [-1, 0, -1], dam ? [0, height, 1] : [1, height, 1]);
  for (let i = 0; i < (dam ? 30 : 120); i++) world.simulate();
  return world;
}

const BACKENDS: readonly { name: string; create(): Promise<FluidKernels> }[] = [
  { name: "scalar", create: () => Promise.resolve(new ScalarFluidKernels()) },
  { name: "wasm", create: () => createWasmFluidKernels() },
  { name: "wasm-simd", create: () => createWasmFluidKernels({ simd: true }) },
  { name: "wasm-workers3", create: () => createWasmFluidKernels({ workers: { count: 3, spawn } }) },
  {
    name: "wasm-simd-workers3",
    create: () => createWasmFluidKernels({ simd: true, workers: { count: 3, spawn } }),
  },
];

/**
 * Fluid steps with each backend: a dam break (neighbour rebuilds every
 * few sub-steps) and a settled pool (kernels dominate). Kernels are created
 * up front because WebAssembly compilation is asynchronous.
 */
export async function computeCases(): Promise<BenchmarkCase[]> {
  const cases: BenchmarkCase[] = [];
  for (const [label, count, dam] of [
    ["dam break", 4000, true],
    ["settled pool", 8000, false],
  ] as const) {
    for (const backend of BACKENDS) {
      const kernels = await backend.create();
      cases.push({
        name: `fluid ${label} particles=${count} ${backend.name}`,
        items: count,
        warmup: 3,
        samples: 15,
        setup: () => scene(kernels, count, dam),
        run: (state) => (state as PhysicsWorld3D).simulate(),
        teardown: () => kernels.dispose(),
      });
    }
  }
  return cases;
}
