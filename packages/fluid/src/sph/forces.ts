import { fluidCurl } from "../vorticity/confinement.js";
import type { ParticleSystem3D } from "@ningy/physics-particles";
import type { Values } from "@ningy/physics-config";
import type { fluidParameters } from "../fluid/parameters.js";
import type { FluidNeighborhood } from "../fluid/neighborhood.js";

/** Symmetric pressure and viscosity forces conserve pair momentum for unequal masses. */
export function accumulateFluidForces(
  particles: ParticleSystem3D,
  neighbors: FluidNeighborhood,
  s: Values<typeof fluidParameters>,
): void {
  if (s.method === "pbf" && s.viscosity === 0 && !s.surfaceTension && !s.vorticityStrength) return;
  const h = s.smoothingRadius,
    p = particles.data.fields;
  neighbors.evaluate(particles, s, false);
  const density = neighbors.scratch.fields.density;
  const kernel = 45 / (Math.PI * h ** 6);
  neighbors.forEachPair((a, b, dx, dy, dz, r2) => {
    const r = Math.sqrt(r2),
      gap = h - r,
      ra = density[a]!,
      rb = density[b]!,
      masses = p.mass[a]! * p.mass[b]!;
    const viscosity = (s.viscosity * masses * kernel * gap) / (ra * rb);
    let pressure = 0;
    if (s.method === "sph" && r > 0) {
      const pa = s.pressureStiffness * Math.max(0, ra - s.restDensity),
        pb = s.pressureStiffness * Math.max(0, rb - s.restDensity);
      pressure =
        -masses *
        (pa / (ra * ra) + pb / (rb * rb)) *
        (s.kernel === "poly6" ? (kernel * gap * gap) / r : neighbors.kernel.gradientFactor(r2));
    }
    pressure +=
      (2 * s.surfaceTension * masses * neighbors.kernel.gradientFactor(r2)) /
      (h * s.restDensity * s.restDensity);
    const fx = pressure * dx + viscosity * (p.vx[b]! - p.vx[a]!),
      fy = pressure * dy + viscosity * (p.vy[b]! - p.vy[a]!),
      fz = pressure * dz + viscosity * (p.vz[b]! - p.vz[a]!);
    p.fx[a] = p.fx[a]! + fx;
    p.fx[b] = p.fx[b]! - fx;
    p.fy[a] = p.fy[a]! + fy;
    p.fy[b] = p.fy[b]! - fy;
    p.fz[a] = p.fz[a]! + fz;
    p.fz[b] = p.fz[b]! - fz;
  });
  if (neighbors.walls.size && s.method === "sph") {
    const f = neighbors.scratch.fields;
    for (let i = 0; i < particles.size; i++) {
      const rho = f.density[i]!,
        pressure = s.pressureStiffness * Math.max(0, rho - s.restDensity),
        k = (-p.mass[i]! * pressure * s.restDensity) / (rho * rho);
      p.fx[i] = p.fx[i]! + k * f.bgx[i]!;
      p.fy[i] = p.fy[i]! + k * f.bgy[i]!;
      p.fz[i] = p.fz[i]! + k * f.bgz[i]!;
    }
  }
  if (s.vorticityStrength) fluidCurl(particles, neighbors, s.vorticityStrength);
}
