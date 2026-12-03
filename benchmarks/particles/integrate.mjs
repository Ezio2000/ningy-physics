import { ParticleSystem3D } from "@ningy/physics-particles";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkParticles(count, hz = 60) {
  const p = new ParticleSystem3D();
  for (let i = 0; i < count; i++) p.create({ position: [i, 0, 0] });
  return measure("particles.integrate", { particles: count, hz }, () => p.step(1 / hz));
}
