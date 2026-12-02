import {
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
  restorePlanarExtensions,
} from "@ningy/physics";
function run(w, n, extract, options) {
  for (let i = 0; i < n / 2; i++) w.step();
  const restored = openWorld(saveWorld(w), options);
  for (let i = n / 2; i < n; i++) {
    w.step();
    restored.step();
  }
  const hash = stateHash(w.snapshot()),
    resumedHash = stateHash(restored.snapshot());
  return { hash, resumedHash, values: extract(w) };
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
  return {
    axisAligned: run(basic, 128, () => {
      const s = basic.getBody(id);
      return [...s.position, ...s.velocity];
    }),
    rotatingSolids: run(rigid, 64, () =>
      solids.flatMap((id) => {
        const s = rigid.getBody(id);
        return [...s.position, ...s.velocity, ...s.orientation, ...s.angularVelocity];
      }),
    ),
    coupledPlanar: run(
      liquid,
      64,
      () => [
        ...water.data.fields.x.slice(0, water.size),
        ...water.data.fields.y.slice(0, water.size),
        ...fluid.densities(),
      ],
      { extensions2D: restorePlanarExtensions },
    ),
  };
}
