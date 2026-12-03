import { Float64Columns } from "@ningy/physics-memory";
import type { ParticleSystem2D } from "@ningy/physics-particles";
import type { SmoothingKernel2D } from "../kernel/planar.js";
export type PlanarPair = (a: number, b: number, x: number, y: number, d2: number) => void;
const fields = ["curl", "gx", "gy", "mass", "sumX", "sumY", "parent"] as const;
/** Scalar curl and confinement. Removing each connected component's mean acceleration conserves its momentum. */
export class PlanarVorticity {
  private readonly scratch = new Float64Columns(fields);
  evaluate(
    particles: ParticleSystem2D,
    density: Float64Array,
    kernel: SmoothingKernel2D,
    pairs: (f: PlanarPair) => void,
    strength: number,
  ): Float64Array {
    const n = particles.size,
      p = particles.data.fields;
    while (this.scratch.size < n) this.scratch.append();
    const s = this.scratch.fields;
    for (let i = 0; i < n; i++) {
      s.curl[i] = s.gx[i] = s.gy[i] = s.mass[i] = s.sumX[i] = s.sumY[i] = 0;
      s.parent[i] = i;
    }
    const root = (i: number) => {
      while (s.parent[i] !== i) {
        s.parent[i] = s.parent[s.parent[i]!]!;
        i = s.parent[i]!;
      }
      return i;
    };
    pairs((a, b, x, y, d2) => {
      const curl =
        kernel.gradientFactor(d2) * (x * (p.vy[b]! - p.vy[a]!) - y * (p.vx[b]! - p.vx[a]!));
      s.curl[a] = s.curl[a]! + (p.mass[b]! / density[b]!) * curl;
      s.curl[b] = s.curl[b]! + (p.mass[a]! / density[a]!) * curl;
      if (strength) {
        const l = root(a),
          r = root(b);
        if (l !== r) s.parent[Math.max(l, r)] = Math.min(l, r);
      }
    });
    if (!strength) return s.curl;
    pairs((a, b, x, y, d2) => {
      const g = kernel.gradientFactor(d2) * (Math.abs(s.curl[b]!) - Math.abs(s.curl[a]!)),
        u = (g * p.mass[b]!) / density[b]!,
        v = (g * p.mass[a]!) / density[a]!;
      s.gx[a] = s.gx[a]! + u * x;
      s.gy[a] = s.gy[a]! + u * y;
      s.gx[b] = s.gx[b]! + v * x;
      s.gy[b] = s.gy[b]! + v * y;
    });
    for (let i = 0; i < n; i++) {
      const x = s.gx[i]!,
        y = s.gy[i]!,
        norm = Math.hypot(x, y),
        scale = norm ? (strength * kernel.h * p.mass[i]! * s.curl[i]!) / norm : 0,
        fx = scale * y,
        fy = -scale * x,
        r = root(i);
      s.parent[i] = r;
      s.gx[i] = fx;
      s.gy[i] = fy;
      s.mass[r] = s.mass[r]! + p.mass[i]!;
      s.sumX[r] = s.sumX[r]! + fx;
      s.sumY[r] = s.sumY[r]! + fy;
    }
    for (let i = 0; i < n; i++) {
      const r = s.parent[i]!,
        share = p.mass[i]! / s.mass[r]!;
      p.fx[i] = p.fx[i]! + s.gx[i]! - share * s.sumX[r]!;
      p.fy[i] = p.fy[i]! + s.gy[i]! - share * s.sumY[r]!;
    }
    return s.curl;
  }
}
