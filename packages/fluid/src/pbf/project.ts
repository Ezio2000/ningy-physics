import type { ParticleSystem3D } from "@ningy/physics-particles";
import type { Values } from "@ningy/physics-config";
import type { fluidParameters } from "../fluid/parameters.js";
import type { FluidNeighborhood } from "../fluid/neighborhood.js";

/** Jacobi projection of unilateral density constraints. Rebuild neighbors as predicted positions move. */
export function projectDensity(
  particles: ParticleSystem3D,
  neighbors: FluidNeighborhood,
  s: Values<typeof fluidParameters>,
  h: number,
): void {
  const n = particles.size,
    p = particles.data.fields,
    alpha = s.densityCompliance / (h * h);
  for (let pass = 0; pass < s.densityIterations; pass++) {
    neighbors.evaluate(particles, s, true);
    const f = neighbors.scratch.fields;
    let active = false;
    for (let i = 0; i < n; i++) {
      const norm = f.gx[i]! ** 2 + f.gy[i]! ** 2 + f.gz[i]! ** 2,
        den = f.denominator[i]! + p.invMass[i]! * norm + alpha;
      const old = pass === 0 ? 0 : f.lambda[i]!,
        error = f.density[i]! / s.restDensity - 1;
      const next = den > 0 ? Math.min(0, old - (error + alpha * old) / den) : 0;
      f.delta[i] = s.relaxation * (next - old);
      f.lambda[i] = old + f.delta[i]!;
      const correction = p.invMass[i]! * f.delta[i]!;
      f.dx[i] = correction * f.bgx[i]!;
      f.dy[i] = correction * f.bgy[i]!;
      f.dz[i] = correction * f.bgz[i]!;
      if (f.delta[i] !== 0) active = true;
    }
    if (!active) break;
    neighbors.forEachPair((a, b, dx, dy, dz, r2) => {
      const k =
        (neighbors.kernel.gradientFactor(r2) *
          (f.delta[a]! * p.mass[b]! + f.delta[b]! * p.mass[a]!)) /
        s.restDensity;
      const wa = k * p.invMass[a]!,
        wb = k * p.invMass[b]!;
      f.dx[a] = f.dx[a]! + wa * dx;
      f.dy[a] = f.dy[a]! + wa * dy;
      f.dz[a] = f.dz[a]! + wa * dz;
      f.dx[b] = f.dx[b]! - wb * dx;
      f.dy[b] = f.dy[b]! - wb * dy;
      f.dz[b] = f.dz[b]! - wb * dz;
    });
    for (let i = 0; i < n; i++) {
      p.x[i] = p.x[i]! + f.dx[i]!;
      p.y[i] = p.y[i]! + f.dy[i]!;
      p.z[i] = p.z[i]! + f.dz[i]!;
      p.vx[i] = p.vx[i]! + f.dx[i]! / h;
      p.vy[i] = p.vy[i]! + f.dy[i]! / h;
      p.vz[i] = p.vz[i]! + f.dz[i]! / h;
    }
  }
}
