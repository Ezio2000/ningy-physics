import { positive } from "@ningy/physics-core";
export type KernelKind = "poly6" | "wendland-c2" | "cubic-spline";
/** Radial kernels normalized over a 3D ball of support radius h. */
export class SmoothingKernel3D {
  readonly h2: number;
  private readonly normalization: number;
  constructor(
    readonly kind: KernelKind,
    readonly h: number,
  ) {
    positive(h, "kernel support");
    if (!["poly6", "wendland-c2", "cubic-spline"].includes(kind))
      throw new RangeError("Unknown smoothing kernel");
    this.h2 = h * h;
    this.normalization =
      (kind === "poly6" ? 315 / 64 : kind === "wendland-c2" ? 21 / 2 : 8) / (Math.PI * h ** 3);
  }
  value(r2: number): number {
    if (r2 >= this.h2) return 0;
    const x = r2 / this.h2;
    if (this.kind === "poly6") return this.normalization * (1 - x) ** 3;
    const q = Math.sqrt(x);
    if (this.kind === "wendland-c2") return this.normalization * (1 - q) ** 4 * (1 + 4 * q);
    return this.normalization * (q <= 0.5 ? 1 - 6 * x + 6 * x * q : 2 * (1 - q) ** 3);
  }
  /** ∇ₐ W = gradientFactor(|b−a|²) (b−a). */
  gradientFactor(r2: number): number {
    if (r2 >= this.h2) return 0;
    const x = r2 / this.h2,
      c = this.normalization / this.h2;
    if (this.kind === "poly6") return 6 * c * (1 - x) ** 2;
    const q = Math.sqrt(x);
    if (this.kind === "wendland-c2") return 20 * c * (1 - q) ** 3;
    return q <= 0.5 ? c * (12 - 18 * q) : (6 * c * (1 - q) ** 2) / q;
  }
  /** Fraction of kernel volume hidden by a planar wall and its derivative along the outward wall normal. */
  wall(distance: number): { fraction: number; derivative: number } {
    if (distance >= this.h) return { fraction: 0, derivative: 0 };
    if (distance <= -this.h) return { fraction: 1, derivative: 0 };
    const d = Math.abs(distance),
      cuts = this.kind === "cubic-spline" && d < this.h / 2 ? [d, this.h / 2, this.h] : [d, this.h];
    let frac = 0,
      deriv = 0;
    // Five-point Gauss-Legendre is exact on each polynomial kernel segment (degree at most eight).
    for (let i = 0; i < cuts.length - 1; i++) {
      const lo = cuts[i]!,
        hi = cuts[i + 1]!,
        mid = (lo + hi) / 2,
        half = (hi - lo) / 2;
      for (let j = 0; j < 5; j++) {
        const r = mid + half * nodes[j]!,
          p = 2 * Math.PI * half * weights[j]! * r * this.value(r * r);
        deriv -= p;
        frac += p * (r - d);
      }
    }
    return { fraction: distance >= 0 ? frac : 1 - frac, derivative: deriv };
  }
}
const nodes = [0, -0.5384693101056831, 0.5384693101056831, -0.906179845938664, 0.906179845938664],
  weights = [
    0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891,
    0.2369268850561891,
  ];
