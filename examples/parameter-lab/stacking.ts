/**
 * Parameter Lab: runs a 10-box stack under several configurations and
 * prints the deepest penetration, the top box's drift, the residual kinetic
 * energy and the step time of each, plus the per-stage profile of the
 * default run. Metric values are reproducible; times depend on the machine.
 *
 * Run: pnpm lab
 */
import { BoxShape } from "@ningy/physics-collision";
import { PhysicsWorld3D } from "@ningy/physics-world";
import {
  StageProfiler,
  formatLabResults,
  kineticEnergy3,
  maxPenetration,
  runParameterLab,
} from "@ningy/physics-diagnostics";

function stack(): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -9.81, 0], sleep: { enabled: false } });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 5, y: 0.5, z: 5 }) });
  for (let i = 0; i < 10; i++) {
    const box = world.createBody({ position: [0.01 * Math.sin(i), 0.5 + i, 0] });
    world.createCollider(box, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }) });
  }
  return world;
}

const top = (world: PhysicsWorld3D) => world.bodies.size - 1;
const results = runParameterLab({
  scene: stack,
  steps: 300,
  variants: [
    { name: "default" },
    { name: "performance", preset: "performance" },
    { name: "stable-stacking", preset: "stable-stacking" },
    { name: "high-precision", preset: "high-precision" },
  ],
  metrics: {
    penetration: maxPenetration,
    drift: (world) => Math.abs(world.bodies.columns.position[top(world) * 3]!),
    energy: kineticEnergy3,
  },
});
console.log(formatLabResults(results, "max"));

const world = stack();
const profiler = new StageProfiler().attach(world.pipeline);
for (let i = 0; i < 300; i++) world.simulate();
console.log("\nStage profile (default, 300 steps):");
for (const stage of profiler.report()) {
  console.log(
    `${stage.name.padEnd(30)} mean ${stage.meanMs.toFixed(4)} ms  p95 ${stage.p95Ms.toFixed(4)} ms`,
  );
}
