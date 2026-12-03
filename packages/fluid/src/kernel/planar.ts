import { nonnegative, positive } from "@ningy/physics-core";
import type { KernelKind } from "./radial.js";
/** Radial density kernels with unit integral on a disk of support h. */
export class SmoothingKernel2D {
  private readonly scale: number;
  private wallSamples: Float64Array | undefined;
  constructor(
    readonly kind: KernelKind,
    readonly h: number,
  ) {
    positive(h, "kernel support");
    switch (kind) {
      case "cubic-spline":
        this.scale = 40 / (7 * Math.PI * h * h);
        break;
      case "poly6":
        this.scale = 4 / (Math.PI * h * h);
        break;
      case "wendland-c2":
        this.scale = 7 / (Math.PI * h * h);
        break;
      default:
        throw new RangeError("Unknown planar kernel");
    }
  }
  value(r2: number): number {
    const q = Math.sqrt(r2) / this.h,
      k = this.scale;
    if (q >= 1) return 0;
    if (this.kind === "poly6") return k * (1 - q * q) ** 3;
    if (this.kind === "wendland-c2") return k * (1 - q) ** 4 * (1 + 4 * q);
    return q < 0.5 ? k * (1 - 6 * q * q + 6 * q * q * q) : 2 * k * (1 - q) ** 3;
  }
  radialDerivative(r: number): number {
    const q = r / this.h,
      k = this.scale;
    if (q >= 1) return 0;
    if (this.kind === "poly6") return (-6 * k * q * (1 - q * q) ** 2) / this.h;
    if (this.kind === "wendland-c2") return (-20 * k * q * (1 - q) ** 3) / this.h;
    return q < 0.5 ? (k * (-12 * q + 18 * q * q)) / this.h : (-6 * k * (1 - q) ** 2) / this.h;
  }
  /** Missing kernel area and its signed derivative at a straight boundary. */
  writeWallCap(distance: number, out: Float64Array): void {
    if (distance >= this.h || distance <= -this.h) {
      out[0] = distance < 0 ? 1 : 0;
      out[1] = 0;
      return;
    }
    // Tabulate the normalized chord integral once. Linear interpolation of its
    // slope integrates to a quadratic cap, keeping the pressure gradient consistent.
    const bins = 256,
      values = (this.wallSamples ??= this.buildWallTable(bins)),
      u = (Math.abs(distance) / this.h) * bins,
      i = Math.min(bins - 1, Math.floor(u)),
      t = u - i,
      derivative = values[2 * i + 1]!,
      diff = values[2 * i + 3]! - derivative,
      frac = values[2 * i]! + (derivative * t + 0.5 * diff * t * t) / bins;
    out[0] = distance >= 0 ? frac : 1 - frac;
    out[1] = (derivative + diff * t) / this.h;
  }
  private buildWallTable(bins: number): Float64Array {
    const table = new Float64Array(2 * (bins + 1)),
      intervals = 48;
    for (let i = 0; i < bins; i++) {
      const d = (i * this.h) / bins,
        end = Math.sqrt(this.h * this.h - d * d),
        dy = end / intervals;
      let integral = 0;
      for (let j = 0; j <= intervals; j++) {
        const y = j * dy,
          weight = j === 0 || j === intervals ? 1 : j % 2 ? 4 : 2;
        integral += weight * this.value(d * d + y * y);
      }
      table[2 * i + 1] = (-2 * this.h * dy * integral) / 3;
    }
    for (let i = bins - 1; i >= 0; i--)
      table[2 * i] = table[2 * i + 2]! - (table[2 * i + 1]! + table[2 * i + 3]!) / (2 * bins);
    const scale = 0.5 / table[0]!;
    for (let i = 0; i < table.length; i++) table[i] = table[i]! * scale;
    return table;
  }
  /** Gradient with respect to particle a is this factor times (b−a). */
  gradientFactor(r2: number): number {
    if (r2 === 0)
      return (
        (this.scale * (this.kind === "poly6" ? 6 : this.kind === "wendland-c2" ? 20 : 12)) /
        (this.h * this.h)
      );
    const r = Math.sqrt(r2);
    return -this.radialDerivative(r) / r;
  }
}
export function planarKernel(
  r: number,
  h: number,
  kind: KernelKind = "cubic-spline",
): readonly [number, number] {
  nonnegative(r, "kernel radius");
  const k = new SmoothingKernel2D(kind, h);
  return [k.value(r * r), k.radialDerivative(r)];
}
