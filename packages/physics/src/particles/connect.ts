import type { ParticleSystem3D } from "@ningy/physics-particles";
import type { PhysicsWorld3D } from "@ningy/physics-world";
import { ParticleSurface, type ParticleSurfaceOptions } from "@ningy/physics-solver";

/** Advance one particle group per rigid substep, then exchange contact impulses. Dispose the returned registration to detach. */
export function connectParticles(
  world: PhysicsWorld3D,
  particles: ParticleSystem3D,
  options: ParticleSurfaceOptions = {},
): () => void {
  const surface = new ParticleSurface(options);
  return world.on("after-substep", (h) => {
    particles.step(h);
    world.resolveParticleContacts(particles.data, surface);
  });
}
