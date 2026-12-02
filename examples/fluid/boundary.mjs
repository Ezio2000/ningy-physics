import {
  createWorld3D,
  halfSpace3D,
  ParticleSystem3D,
  Fluid3D,
  connectParticles,
} from "@ningy/physics";
const world = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
const particles = new ParticleSystem3D({ mass: 0.5, radius: 0.04 });
for (let i = 0; i < 27; i++)
  particles.create({
    position: [(i % 3) * 0.08, 0.35 + Math.floor(i / 9) * 0.08, (Math.floor(i / 3) % 3) * 0.08],
  });
const fluid = new Fluid3D(particles, { method: "pbf", smoothingRadius: 0.16, restDensity: 900 });
connectParticles(world, particles);
for (let i = 0; i < 120; i++) world.step();
console.log({
  particles: particles.size,
  minimumHeight: Math.min(...particles.data.fields.y.subarray(0, particles.size)),
  maximumDensity: Math.max(...fluid.densities()),
});
