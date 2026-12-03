import { Worker } from "node:worker_threads";
import { describe, expect, it } from "vitest";
import { SeededRandom, ValidationError } from "@ningy/physics-core";
import { BoxShape } from "@ningy/physics-collision";
import type { WorkerSpawner } from "@ningy/physics-compute";
import { PhysicsWorld3D, encodeWorldState } from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import {
  type FluidKernelParams,
  type FluidKernels,
  PositionBasedFluid,
  ScalarFluidKernels,
  createWasmFluidKernels,
} from "@ningy/physics-fluid";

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

const PARAMS: FluidKernelParams = {
  radius: 0.2,
  radius2: 0.04,
  massPoly6: 1 * (315 / (64 * Math.PI * 0.2 ** 9)),
  gradient: (1 / 1100) * (-45 / (Math.PI * 0.2 ** 6)),
  inverseRestDensity: 1 / 1100,
  restDensity: 1100,
  relaxation: 30,
  viscosityWeight: 2 * (315 / (64 * Math.PI * 0.2 ** 9)) * 0.05,
};

/** Runs all three passes on the same random particles (odd neighbour counts included). */
function runKernels(kernels: FluidKernels, n: number): Float64Array[] {
  const rng = new SeededRandom(7);
  const positions: number[] = [];
  for (let k = 0; k < n * 3; k++) positions.push(rng.range(0, 0.6));
  const start: number[] = [0];
  const neighbors: number[] = [];
  for (let k = 0; k < n; k++) {
    for (let m = 0; m < n; m++) {
      if (m === k) continue;
      const d = Math.hypot(
        positions[k * 3]! - positions[m * 3]!,
        positions[k * 3 + 1]! - positions[m * 3 + 1]!,
        positions[k * 3 + 2]! - positions[m * 3 + 2]!,
      );
      if (d < 0.25) neighbors.push(m);
    }
    start.push(neighbors.length);
  }
  const b = kernels.reserve(n, neighbors.length);
  b.positions.set(positions);
  b.start.set(start);
  b.neighbors.set(neighbors);
  for (let k = 0; k < n; k++) {
    b.boundary[k] = (k % 5) * 0.05;
    for (let a = 0; a < 3; a++) b.velocities[k * 3 + a] = rng.range(-1, 1);
  }
  kernels.lambdas(n, PARAMS);
  const density = b.density.slice(0, n);
  const lambda = b.lambda.slice(0, n);
  kernels.deltas(n, PARAMS);
  const deltas = b.delta.slice(0, n * 3);
  kernels.viscosity(n, PARAMS);
  const viscosity = kernels.reserve(n, 0).delta.slice(0, n * 3);
  kernels.dispose();
  return [density, lambda, deltas, viscosity];
}

describe("fluid compute backends", () => {
  it("match the scalar kernels: exactly for WebAssembly, to rounding for SIMD", async () => {
    const n = 301;
    const reference = runKernels(new ScalarFluidKernels(), n);
    expect(reference[1]!.some((l) => l < 0)).toBe(true);
    const exact = [
      await createWasmFluidKernels(),
      await createWasmFluidKernels({ workers: { count: 2, spawn } }),
    ];
    for (const kernels of exact) {
      const name = kernels.name;
      const out = runKernels(kernels, n);
      out.forEach((values, i) => expect([name, ...values]).toEqual([name, ...reference[i]!]));
    }
    for (const kernels of [
      await createWasmFluidKernels({ simd: true }),
      await createWasmFluidKernels({ simd: true, workers: { count: 2, spawn } }),
    ]) {
      const out = runKernels(kernels, n);
      out.forEach((values, i) => {
        const ref = reference[i]!;
        const scale = Math.max(...ref.map(Math.abs));
        for (let k = 0; k < ref.length; k++) {
          expect(Math.abs(values[k]! - ref[k]!)).toBeLessThanOrEqual(1e-12 * scale);
        }
      });
    }
  });

  it("simulate a fluid world bit for bit like the scalar kernels", async () => {
    const run = (kernels?: FluidKernels) => {
      const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock: () => 0 });
      const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
      world.createCollider(ground, { shape: new BoxShape({ x: 2, y: 0.5, z: 2 }) });
      const system = new ParticleSystem3({ substeps: 4 }).attach(world);
      const fluid = new PositionBasedFluid(system, {
        spacing: 0.1,
        ...(kernels ? { kernels } : {}),
      });
      fluid.addBlock([-0.3, 0, -0.3], [0.3, 0.4, 0.3]);
      for (let k = 0; k < 40; k++) world.simulate();
      kernels?.dispose();
      return encodeWorldState(world.saveState());
    };
    const reference = run();
    expect(run(await createWasmFluidKernels())).toEqual(reference);
    expect(run(await createWasmFluidKernels({ workers: { count: 3, spawn } }))).toEqual(reference);
    expect(run(await createWasmFluidKernels({ simd: true }))).not.toEqual(reference);
    await expect(createWasmFluidKernels({ workers: { count: 0, spawn } })).rejects.toThrow(
      ValidationError,
    );
  });
});
