import {
  positive,
  nonnegative,
  stateRecord,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration, numberParameter, type Patch } from "@ningy/physics-config";
import { ParticleSystem2D, SpatialHash2D, type PlanarStage } from "@ningy/physics-particles";
import { fluidParameters } from "../fluid/parameters.js";
export const planarFluidParameters = {
  method: fluidParameters.method,
  smoothingRadius: fluidParameters.smoothingRadius,
  restDensity: numberParameter(1, 1e-10, 1e12, { description: "Rest area density", unit: "kg/m²" }),
  pressureStiffness: fluidParameters.pressureStiffness,
  viscosity: fluidParameters.viscosity,
  densityIterations: fluidParameters.densityIterations,
  densityCompliance: fluidParameters.densityCompliance,
  relaxation: fluidParameters.relaxation,
};
/** Unit-integral 2D cubic spline with support h. The second component is dW/dr. */
export function planarKernel(r: number, h: number): readonly [number, number] {
  positive(h, "kernel support");
  nonnegative(r, "kernel radius");
  const scale = normalization(h),
    q = r / h;
  return [weight(q, scale), gradient(q, h, scale)];
}
function normalization(h: number): number {
  return 40 / (7 * Math.PI * h * h);
}
function weight(q: number, scale: number): number {
  if (q >= 1) return 0;
  return q < 0.5 ? scale * (1 - 6 * q * q + 6 * q * q * q) : 2 * scale * (1 - q) ** 3;
}
function gradient(q: number, h: number, scale: number): number {
  if (q >= 1) return 0;
  return q < 0.5 ? (scale * (-12 * q + 18 * q * q)) / h : (-6 * scale * (1 - q) ** 2) / h;
}
export class Fluid2D implements PlanarStage {
  readonly kind = "planar-fluid";
  readonly configuration = new Configuration(planarFluidParameters, "system");
  private readonly grid = new SpatialHash2D();
  private density = new Float64Array(0);
  private lambda = new Float64Array(0);
  private dx = new Float64Array(0);
  private dy = new Float64Array(0);
  private denom = new Float64Array(0);
  constructor(
    readonly particles: ParticleSystem2D,
    settings: Patch<typeof planarFluidParameters> = {},
  ) {
    this.configuration.update(settings);
    particles.addStage(this);
  }
  private prepare(h: number): void {
    const f = this.particles.data.fields,
      n = this.particles.size;
    if (n > this.density.length) {
      const cap = Math.max(n, 2 * this.density.length, 8);
      this.density = new Float64Array(cap);
      this.lambda = new Float64Array(cap);
      this.dx = new Float64Array(cap);
      this.dy = new Float64Array(cap);
      this.denom = new Float64Array(cap);
    }
    this.grid.rebuild(f, n, h);
    const w = normalization(h);
    for (let i = 0; i < n; i++) this.density[i] = w * f.mass[i]!;
    this.grid.forEachPair((a, b, _x, _y, d2) => {
      const k = weight(Math.sqrt(d2) / h, w);
      this.density[a] = this.density[a]! + f.mass[b]! * k;
      this.density[b] = this.density[b]! + f.mass[a]! * k;
    });
  }
  densities(): Float64Array {
    this.prepare(this.configuration.get("smoothingRadius"));
    return this.density.slice(0, this.particles.size);
  }
  forces(): void {
    const s = this.configuration.resolve(),
      h = s.smoothingRadius,
      scale = normalization(h),
      f = this.particles.data.fields;
    this.prepare(h);
    this.grid.forEachPair((a, b, x, y, d2) => {
      const r = Math.sqrt(d2);
      if (!r) return;
      const derivative = gradient(r / h, h, scale),
        rhoA = this.density[a]!,
        rhoB = this.density[b]!,
        mass = f.mass[a]! * f.mass[b]!,
        pressure =
          s.method === "sph"
            ? s.pressureStiffness *
              (Math.max(0, rhoA - s.restDensity) / rhoA ** 2 +
                Math.max(0, rhoB - s.restDensity) / rhoB ** 2)
            : 0;
      const k = (mass * derivative * pressure) / r,
        visc = (-2 * s.viscosity * mass * r * derivative) / (rhoA * rhoB * (d2 + 0.01 * h * h)),
        fx = k * x + visc * (f.vx[b]! - f.vx[a]!),
        fy = k * y + visc * (f.vy[b]! - f.vy[a]!);
      f.fx[a] = f.fx[a]! + fx;
      f.fy[a] = f.fy[a]! + fy;
      f.fx[b] = f.fx[b]! - fx;
      f.fy[b] = f.fy[b]! - fy;
    });
  }
  project(dt: number): void {
    const s = this.configuration.resolve();
    if (s.method !== "pbf") return;
    const f = this.particles.data.fields,
      n = this.particles.size,
      h = s.smoothingRadius,
      scale = normalization(h),
      rho = s.restDensity,
      alpha = s.densityCompliance / (dt * dt);
    this.prepare(h);
    this.lambda.fill(0, 0, n);
    for (let k = 0; k < s.densityIterations; k++) {
      if (k) this.prepare(h);
      this.dx.fill(0, 0, n);
      this.dy.fill(0, 0, n);
      this.denom.fill(0, 0, n);
      this.grid.forEachPair((a, b, x, y, d2) => {
        const r = Math.sqrt(d2);
        if (!r) return;
        const g = -gradient(r / h, h, scale) / (rho * r),
          gx = x * g,
          gy = y * g,
          ma = f.mass[a]!,
          mb = f.mass[b]!,
          norm = gx * gx + gy * gy;
        this.dx[a] = this.dx[a]! + mb * gx;
        this.dy[a] = this.dy[a]! + mb * gy;
        this.dx[b] = this.dx[b]! - ma * gx;
        this.dy[b] = this.dy[b]! - ma * gy;
        this.denom[a] = this.denom[a]! + f.invMass[b]! * mb * mb * norm;
        this.denom[b] = this.denom[b]! + f.invMass[a]! * ma * ma * norm;
      });
      for (let i = 0; i < n; i++) {
        const den = this.denom[i]! + f.invMass[i]! * (this.dx[i]! ** 2 + this.dy[i]! ** 2) + alpha,
          old = this.lambda[i]!,
          c = this.density[i]! / rho - 1;
        const next = den ? Math.min(0, old + (s.relaxation * (-c - alpha * old)) / den) : 0;
        this.lambda[i] = next;
        this.denom[i] = next - old;
        this.dx[i] = this.dy[i] = 0;
      }
      this.grid.forEachPair((a, b, x, y, d2) => {
        const r = Math.sqrt(d2);
        if (!r) return;
        const g =
            (-gradient(r / h, h, scale) / (rho * r)) *
            (this.denom[a]! * f.mass[b]! + this.denom[b]! * f.mass[a]!),
          gx = x * g,
          gy = y * g;
        this.dx[a] = this.dx[a]! + f.invMass[a]! * gx;
        this.dy[a] = this.dy[a]! + f.invMass[a]! * gy;
        this.dx[b] = this.dx[b]! - f.invMass[b]! * gx;
        this.dy[b] = this.dy[b]! - f.invMass[b]! * gy;
      });
      for (let i = 0; i < n; i++) {
        const x = this.dx[i]!,
          y = this.dy[i]!;
        f.x[i] = f.x[i]! + x;
        f.y[i] = f.y[i]! + y;
        f.vx[i] = f.vx[i]! + x / dt;
        f.vy[i] = f.vy[i]! + y / dt;
      }
    }
  }
  capture(): StateValue {
    return copyStateValue(this.configuration.snapshot());
  }
  static fromSnapshot(p: ParticleSystem2D, state: StateValue): Fluid2D {
    const s = stateRecord(state),
      config = new Configuration(planarFluidParameters, "system");
    config.restore(s);
    positive(config.get("smoothingRadius"), "kernel support");
    return new Fluid2D(p, config.snapshot().overrides);
  }
}
