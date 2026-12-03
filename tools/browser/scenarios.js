// Scenarios shared by Node and the browser smoke test. They use only the
// published entry points (bare specifiers resolved by node_modules or an
// import map or a bundle) and only ECMAScript, and return 64-bit
// fingerprints of encoded world states so hosts can be compared bit for bit.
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
import { StrictMath, fnv1a32 } from "@ningy/physics-core";
import { createWorld3D, Shapes3D } from "@ningy/physics";

const clock = () => 0;

/**
 * 64-bit fingerprint (two FNV-1a passes with different seeds). Portable to
 * hosts without crypto.subtle (mini-games); collisions are irrelevant here.
 */
async function fingerprint(bytes) {
  const data =
    bytes instanceof Uint8Array
      ? bytes
      : new Uint8Array(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const hex = (n) => (n >>> 0).toString(16).padStart(8, "0");
  return hex(fnv1a32(data)) + hex(fnv1a32(data, 0x9e3779b9));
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

/**
 * Fingerprints of the Math functions the engine calls that ECMAScript does
 * not require to be correctly rounded (unlike + − × ÷ and sqrt): hosts whose
 * fingerprints differ cannot reproduce each other's simulations bit for bit
 * unless the engine avoids those functions.
 */
async function mathFingerprints() {
  const inputs = new Float64Array(4000);
  let seed = 12345;
  for (let i = 0; i < inputs.length; i++) {
    seed = (Math.imul(seed, 1103515245) + 12345) | 0;
    inputs[i] = ((seed >>> 8) / (1 << 24)) * 8 - 4;
  }
  const functions = {
    hypot2: (x) => Math.hypot(x, x * 0.37 + 0.1),
    hypot3: (x) => Math.hypot(x, x * 0.37 + 0.1, 1 - x),
    sin: Math.sin,
    cos: Math.cos,
    atan2: (x) => Math.atan2(x, 1.3 - x),
    acos: (x) => Math.acos(x / 4),
    log: (x) => Math.log(Math.abs(x) + 1e-3),
    pow: (x) => Math.abs(x) ** 9,
    sqrt: (x) => Math.sqrt(Math.abs(x)),
  };
  // The engine's own replacements, which must agree everywhere.
  Object.assign(functions, {
    "strict.hypot3": (x) => StrictMath.hypot(x, x * 0.37 + 0.1, 1 - x),
    "strict.sin": StrictMath.sin,
    "strict.cos": StrictMath.cos,
    "strict.atan2": (x) => StrictMath.atan2(x, 1.3 - x),
    "strict.acos": (x) => StrictMath.acos(x / 4),
    "strict.log": (x) => StrictMath.log(Math.abs(x) + 1e-3),
    "strict.powInt": (x) => StrictMath.powInt(Math.abs(x), 9),
  });
  const out = {};
  for (const [name, f] of Object.entries(functions)) {
    const values = new Float64Array(inputs.length);
    for (let i = 0; i < inputs.length; i++) values[i] = f(inputs[i]);
    out[name] = (await fingerprint(values)).slice(0, 16);
  }
  return out;
}

/** Runs every scenario; `spawn` creates workers on this host. */
export async function runScenarios(spawn) {
  const results = {};
  results.features = detectCompute();
  results.math = await mathFingerprints();

  const w3 = pyramid3();
  for (let k = 0; k < 120; k++) w3.simulate();
  results.world3 = await fingerprint(encodeWorldState(w3.saveState()));

  const w2 = pyramid2();
  for (let k = 0; k < 120; k++) w2.simulate();
  results.world2 = await fingerprint(encodeWorldState(w2.saveState()));

  // Snapshot: save, continue, load the bytes into a fresh world, continue.
  const a = pyramid3();
  for (let k = 0; k < 30; k++) a.simulate();
  const bytes = encodeWorldState(a.saveState());
  for (let k = 0; k < 30; k++) a.simulate();
  const b = createWorld3D({ clock });
  b.loadState(decodeWorldState(bytes, 3));
  for (let k = 0; k < 30; k++) b.simulate();
  const [ha, hb] = [
    await fingerprint(encodeWorldState(a.saveState())),
    await fingerprint(encodeWorldState(b.saveState())),
  ];
  results.snapshotContinuesExactly = ha === hb;

  // Backends the host lacks are reported as "unsupported" rather than failing.
  const features = results.features;
  const fluids = {};
  const backends = [
    ["scalar", true, async () => new ScalarFluidKernels()],
    ["wasm", features.wasm, () => createWasmFluidKernels()],
    ["wasm-simd", features.simd, () => createWasmFluidKernels({ simd: true })],
    [
      "wasm-workers",
      features.sharedMemory,
      () => createWasmFluidKernels({ workers: { count: 2, spawn } }),
    ],
  ];
  for (const [name, isSupported, create] of backends) {
    if (!isSupported) {
      fluids[name] = "unsupported";
      continue;
    }
    const kernels = await create();
    const world = fluidWorld(kernels);
    for (let k = 0; k < 30; k++) world.simulate();
    fluids[name] = await fingerprint(encodeWorldState(world.saveState()));
    kernels.dispose();
  }
  results.fluid = fluids;
  results.fluidWasmMatchesScalar = fluids.wasm === "unsupported" || fluids.wasm === fluids.scalar;
  results.fluidWorkersMatchScalar =
    fluids["wasm-workers"] === "unsupported" || fluids["wasm-workers"] === fluids.scalar;
  return results;
}
