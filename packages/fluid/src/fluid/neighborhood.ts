import { Float64Columns } from "@ningy/physics-memory";
import { SpatialHash3D, type ParticleSystem3D } from "@ningy/physics-particles";

const fields = [
  "density",
  "gx",
  "gy",
  "gz",
  "denominator",
  "lambda",
  "delta",
  "dx",
  "dy",
  "dz",
] as const;
export class FluidNeighborhood {
  readonly scratch = new Float64Columns(fields);
  readonly grid = new SpatialHash3D();
  poly6 = 0;
  h2 = 0;
  /** Evaluate mass-weighted density and, for PBF, the squared constraint-gradient norms. */
  evaluate(particles: ParticleSystem3D, h: number, rest: number, gradients: boolean): void {
    const n = particles.size;
    while (this.scratch.size < n) this.scratch.append();
    const s = this.scratch.fields,
      p = particles.data.fields;
    this.h2 = h * h;
    this.poly6 = 315 / (64 * Math.PI * h ** 9);
    const self = 315 / (64 * Math.PI * h ** 3);
    this.grid.rebuild(p, n, h);
    for (let i = 0; i < n; i++) {
      s.density[i] = p.mass[i]! * self;
      if (gradients) {
        s.gx[i] = 0;
        s.gy[i] = 0;
        s.gz[i] = 0;
        s.denominator[i] = 0;
      }
    }
    this.grid.forEachPair((a, b, dx, dy, dz, r2) => {
      const t = this.h2 - r2,
        w = this.poly6 * t * t * t,
        ma = p.mass[a]!,
        mb = p.mass[b]!;
      s.density[a] = s.density[a]! + mb * w;
      s.density[b] = s.density[b]! + ma * w;
      if (!gradients) return;
      // Gradient of poly6 with respect to A, using the B - A displacement.
      const gradient = (6 * this.poly6 * t * t) / rest,
        ga = mb * gradient,
        gb = ma * gradient;
      s.gx[a] = s.gx[a]! + ga * dx;
      s.gy[a] = s.gy[a]! + ga * dy;
      s.gz[a] = s.gz[a]! + ga * dz;
      s.gx[b] = s.gx[b]! - gb * dx;
      s.gy[b] = s.gy[b]! - gb * dy;
      s.gz[b] = s.gz[b]! - gb * dz;
      s.denominator[a] = s.denominator[a]! + p.invMass[b]! * ga * ga * r2;
      s.denominator[b] = s.denominator[b]! + p.invMass[a]! * gb * gb * r2;
    });
  }
}
