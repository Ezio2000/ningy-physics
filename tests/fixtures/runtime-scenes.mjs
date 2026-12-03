import {
  Articulation,
  MassProperties3D,
  connectArticulation,
  createWorld2D,
  createWorld3D,
  halfSpace3D,
  halfSpace2D,
  box3D,
  circle,
  sphere,
  ParticleSystem2D,
  SoftMesh2D,
  Fluid2D,
  connectParticles2D,
  connectPlanarBoundary,
  stateHash,
  saveWorld,
  openWorld,
} from "@ningy/physics";
import { runtimeCriteria } from "../../configs/testing/runtime-scenes.mjs";
function run(w, n, extract) {
  for (let i = 0; i < n / 2; i++) w.step();
  const restored = openWorld(saveWorld(w));
  for (let i = n / 2; i < n; i++) {
    w.step();
    restored.step();
  }
  const hash = stateHash(w.snapshot()),
    resumedHash = stateHash(restored.snapshot());
  return { hash, resumedHash, values: extract(w) };
}
function perBodySweep() {
  const world = createWorld2D({
    frequency: 64,
    gravity: [0, 0],
    sleepingEnabled: false,
    determinismMode: "ordered",
  });
  const shape = circle(0.25),
    collider = { friction: 0, restitution: 1 };
  const a = world.createBody({
    shape,
    collider,
    position: [-5.5, 0],
    velocity: [64, 0],
    motionQuality: { ccdMode: "sweep" },
  });
  const b = world.createBody({ shape, collider, position: [5.5, 0], velocity: [-64, 0] });
  for (let i = 0; i < 6; i++) {
    const x = 20 + 3 * i;
    world.createBody({ type: "static", shape, position: [x, 10], collider: { sensor: true } });
    world.createBody({ shape, position: [x, 10], velocity: [i === 0 ? -6 : 0, 0] });
  }
  // The midpoint save precedes impact. A lost per-body sweep lets the disks trade sides.
  return run(world, runtimeCriteria.perBodySweep.steps, () => {
    const left = world.getBody(a),
      right = world.getBody(b);
    if (left.velocity[0] !== -64 || right.velocity[0] !== 64)
      throw new Error("The two equal-mass disks failed to exchange velocities");
    if (world.contactCount !== 5) throw new Error("Expected five persistent sensor pairs");
    return [
      left.position[0],
      right.position[0],
      left.velocity[0],
      right.velocity[0],
      world.contactCount,
    ];
  });
}
export function runtimeScenes() {
  const basic = createWorld2D({
    gravity: [0, -4],
    frequency: 64,
    ccdMode: "sweep",
    determinismMode: "ordered",
    sleepingEnabled: false,
  });
  basic.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  const id = basic.createBody({
    shape: circle(0.25),
    position: [0, 2],
    velocity: [0.5, 0],
    collider: { friction: 0, restitution: 0.5 },
  });
  const rigid = createWorld3D({
    gravity: [0, -9.8125, 0],
    frequency: 128,
    determinismMode: "ordered",
    sleepingEnabled: false,
  });
  rigid.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const solids = [
    rigid.createBody({
      shape: box3D([0.6, 0.3, 0.35]),
      position: [0, 0.75, 0],
      orientation: [0, 0, Math.sin(0.07), Math.cos(0.07)],
      angularVelocity: [0.3, 0, 0.15],
    }),
    rigid.createBody({ shape: sphere(0.3), position: [0.1, 1.85, 0] }),
  ];
  const liquid = createWorld2D({ frequency: 128, determinismMode: "ordered" }),
    net = new ParticleSystem2D({ gravity: [0, 0] }),
    water = new ParticleSystem2D({ gravity: [0, -3], mass: 0.02, radius: 0.04 });
  SoftMesh2D.rope(net, { start: [-1, 0], end: [1, 0], segments: 6, fixedEnd: true });
  for (let i = 0; i < 12; i++)
    water.create({ position: [-0.18 + 0.09 * (i % 4), 0.32 + 0.09 * Math.floor(i / 4)] });
  const fluid = new Fluid2D(water, { restDensity: 1.8, smoothingRadius: 0.22, method: "pbf" });
  connectParticles2D(liquid, net, { name: "net" });
  connectParticles2D(liquid, water, { name: "water" });
  connectPlanarBoundary(liquid, "surface", "net", "water", { thickness: 0.03 });
  const linkWorld = createWorld3D({
    frequency: 128,
    gravity: [0, -4, 0],
    sleepingEnabled: false,
    determinismMode: "ordered",
  });
  linkWorld.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const target = linkWorld.createBody({ shape: sphere(0.2), mass: 3, position: [0.1, 0.28, 0] }),
    rig = new Articulation([
      {
        name: "base",
        parent: -1,
        joint: { kind: "free" },
        properties: MassProperties3D.sphere(0.19, 2),
        collider: { shape: sphere(0.19) },
      },
      {
        name: "tip",
        parent: 0,
        joint: { kind: "revolute", axis: [0, 0, 1] },
        frame: { position: [0.26, -0.08, 0], orientation: [0, 0, 0, 1] },
        properties: { ...MassProperties3D.sphere(0.14, 0.5), center: [0.09, 0, 0] },
        collider: {
          shape: sphere(0.14),
          frame: { position: [0.09, 0, 0], orientation: [0, 0, 0, 1] },
        },
      },
    ]);
  rig.positions[0] = -0.76;
  rig.positions[1] = 0.4;
  rig.velocities[3] = 1.4;
  connectArticulation(linkWorld, "tree", rig);
  const surfaceWorld = createWorld2D({ frequency: 128 }),
    group = new ParticleSystem2D({ gravity: [0, -2], mass: 0.015, radius: 0.035 });
  for (let i = 0; i < 9; i++)
    group.create({
      position: [-0.12 + 0.09 * (i % 3), 0.06 + 0.09 * Math.floor(i / 3)],
      velocity: [0.06 * Math.floor(i / 3), -0.02 * (i % 3)],
    });
  const surface = new Fluid2D(group, {
    method: "pbf",
    kernel: "wendland-c2",
    smoothingRadius: 0.21,
    neighborSearchRadius: 0.2,
    maximumNeighbors: 5,
    restDensity: 1.6,
    densityIterations: 3,
    surfaceTension: 0.003,
    vorticityStrength: 0.2,
    viscosity: 0.005,
  });
  surface.boundaries.replace([
    { normal: [0, 1], offset: 0, velocity: [0, 0.04] },
    { normal: [1, 0], offset: -0.25 },
  ]);
  connectParticles2D(surfaceWorld, group, { name: "surface" });
  return {
    perBodySweep: perBodySweep(),
    articulatedContact: run(linkWorld, runtimeCriteria.articulatedContact.steps, () => [
      ...rig.positions,
      ...rig.velocities,
      ...linkWorld.getBody(target).position,
      ...linkWorld.getBody(target).velocity,
    ]),
    movingFluidWall: run(surfaceWorld, runtimeCriteria.movingFluidWall.steps, () => [
      ...group.data.fields.x.slice(0, group.size),
      ...group.data.fields.y.slice(0, group.size),
      ...surface.densities(),
      ...surface.vorticity(),
    ]),
    axisAligned: run(basic, runtimeCriteria.axisAligned.steps, () => {
      const s = basic.getBody(id);
      return [...s.position, ...s.velocity];
    }),
    rotatingSolids: run(rigid, runtimeCriteria.rotatingSolids.steps, () =>
      solids.flatMap((id) => {
        const s = rigid.getBody(id);
        return [...s.position, ...s.velocity, ...s.orientation, ...s.angularVelocity];
      }),
    ),
    coupledPlanar: run(liquid, runtimeCriteria.coupledPlanar.steps, () => [
      ...water.data.fields.x.slice(0, water.size),
      ...water.data.fields.y.slice(0, water.size),
      ...fluid.densities(),
    ]),
  };
}
