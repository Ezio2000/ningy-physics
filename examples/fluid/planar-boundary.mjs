import {
  createWorld2D,
  ParticleSystem2D,
  SoftMesh2D,
  Fluid2D,
  connectParticles2D,
  connectPlanarBoundary,
} from "@ningy/physics";
const world = createWorld2D({ frequency: 120 }),
  soft = new ParticleSystem2D(),
  liquid = new ParticleSystem2D({ mass: 0.01, radius: 0.035 });
SoftMesh2D.rope(soft, {
  start: [-1, 0],
  end: [1, 0],
  segments: 16,
  fixedEnd: true,
  iterations: 24,
});
for (let i = 0; i < 25; i++)
  liquid.create({ position: [-0.2 + 0.08 * (i % 5), 0.25 + 0.08 * Math.floor(i / 5)] });
const fluid = new Fluid2D(liquid, { method: "pbf", smoothingRadius: 0.16, restDensity: 1.4 });
connectParticles2D(world, soft, { name: "net" });
connectParticles2D(world, liquid, { name: "water" });
connectPlanarBoundary(world, "net-surface", "net", "water", { thickness: 0.025, friction: 0.15 });
for (let i = 0; i < 120; i++) world.step();
console.log({
  seconds: world.time,
  particles: liquid.size,
  maxAreaDensity: Math.max(...fluid.densities()),
  netMiddleY: soft.data.fields.y[8],
});
