// Scenarios shared by Node and the browser smoke test. They use only the
// published entry points (bare specifiers resolved by node_modules or an
// import map) and Web-standard APIs (crypto.subtle), and return SHA-256
// hashes of encoded world states so hosts can be compared bit for bit.
import { BoxShape, SphereShape, PolygonShape2, CircleShape2 } from "@ningy/physics-collision";
import {
  PhysicsWorld2D,
  PhysicsWorld3D,
  decodeWorldState,
  encodeWorldState,
} from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import {
  PositionBasedFluid,
  ScalarFluidKernels,
  createWasmFluidKernels,
} from "@ningy/physics-fluid";
import { detectCompute } from "@ningy/physics-compute";
import { createWorld3D, Shapes3D } from "@ningy/physics";

const clock = () => 0;

async function sha256(bytes) {
  const digest = await crypto.subtle.digest("SHA-256", bytes);
  return [...new Uint8Array(digest)].map((b) => b.toString(16).padStart(2, "0")).join("");
}

function pyramid3() {
  const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 20, y: 0.5, z: 20 }) });
  const box = new BoxShape({ x: 0.5, y: 0.5, z: 0.5 });
  for (let level = 0; level < 6; level++) {
    for (let i = 0; i <= 5 - level; i++) {
      const body = world.createBody({ position: [i - (5 - level) / 2, 0.5 + level, 0] });
      world.createCollider(body, { shape: box });
    }
  }
  const ball = world.createBody({ position: [-6, 4, 0], linearVelocity: [8, 0, 0] });
  world.createCollider(ball, { shape: new SphereShape(0.5), density: 4000 });
  const rock = world.createBody({ position: [3, 6, 0] });
  world.createCollider(rock, {
    shape: Shapes3D.convexHull([
      [1, 0, 0],
      [-1, 0, 0],
      [0, 1, 0],
      [0, -1, 0],
      [0, 0, 1],
      [0, 0, -1],
      [0.3, 0.4, 0.5],
    ]),
  });
  return world;
}

function pyramid2() {
  const world = new PhysicsWorld2D({ gravity: [0, -10], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5] });
  world.createCollider(ground, { shape: PolygonShape2.box(20, 0.5) });
  for (let level = 0; level < 8; level++) {
    for (let i = 0; i <= 7 - level; i++) {
      const body = world.createBody({ position: [i - (7 - level) / 2, 0.5 + level] });
      world.createCollider(body, { shape: PolygonShape2.box(0.5, 0.5) });
    }
  }
  const ball = world.createBody({ position: [-8, 3], linearVelocity: [10, 0] });
  world.createCollider(ball, { shape: new CircleShape2(0.4), density: 3000 });
  return world;
}

function fluidWorld(kernels) {
  const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 2, y: 0.5, z: 2 }) });
  const system = new ParticleSystem3({ substeps: 4 }).attach(world);
  const fluid = new PositionBasedFluid(system, { spacing: 0.1, kernels });
  fluid.addBlock([-0.4, 0, -0.4], [0.4, 0.5, 0.4]);
  const ball = world.createBody({ position: [0, 0.9, 0] });
  world.createCollider(ball, { shape: new SphereShape(0.15), density: 500 });
  return world;
}

/** Runs every scenario; `spawn` creates workers on this host. */
export async function runScenarios(spawn) {
  const results = {};
  results.features = detectCompute();

  const w3 = pyramid3();
  for (let k = 0; k < 120; k++) w3.simulate();
  results.world3 = await sha256(encodeWorldState(w3.saveState()));

  const w2 = pyramid2();
  for (let k = 0; k < 120; k++) w2.simulate();
  results.world2 = await sha256(encodeWorldState(w2.saveState()));

  // Snapshot: save, continue, load the bytes into a fresh world, continue.
  const a = pyramid3();
  for (let k = 0; k < 30; k++) a.simulate();
  const bytes = encodeWorldState(a.saveState());
  for (let k = 0; k < 30; k++) a.simulate();
  const b = createWorld3D({ clock });
  b.loadState(decodeWorldState(bytes, 3));
  for (let k = 0; k < 30; k++) b.simulate();
  const [ha, hb] = [
    await sha256(encodeWorldState(a.saveState())),
    await sha256(encodeWorldState(b.saveState())),
  ];
  results.snapshotContinuesExactly = ha === hb;

  const fluids = {};
  const backends = [
    ["scalar", async () => new ScalarFluidKernels()],
    ["wasm", () => createWasmFluidKernels()],
    ["wasm-simd", () => createWasmFluidKernels({ simd: true })],
    ["wasm-workers", () => createWasmFluidKernels({ workers: { count: 2, spawn } })],
  ];
  for (const [name, create] of backends) {
    const kernels = await create();
    const world = fluidWorld(kernels);
    for (let k = 0; k < 30; k++) world.simulate();
    fluids[name] = await sha256(encodeWorldState(world.saveState()));
    kernels.dispose();
  }
  results.fluid = fluids;
  results.fluidWasmMatchesScalar = fluids.wasm === fluids.scalar;
  results.fluidWorkersMatchScalar = fluids["wasm-workers"] === fluids.scalar;
  return results;
}
