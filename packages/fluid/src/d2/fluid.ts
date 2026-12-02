import { withNumericGuides } from "@ningy/physics-config";
import { positive, stateRecord, copyStateValue, type StateValue } from "@ningy/physics-core";
import { Configuration, enumParameter, numberParameter, type Patch } from "@ningy/physics-config";
import { ParticleSystem2D, SpatialHash2D, type PlanarStage } from "@ningy/physics-particles";
import { fluidParameters } from "../fluid/parameters.js";
import { FluidBoundaries2D } from "./boundaries.js";
import { SmoothingKernel2D } from "../kernel/planar.js";
import { CappedPairs } from "../fluid/capped-pairs.js";
import { PlanarVorticity, type PlanarPair } from "./vorticity.js";
export const planarFluidParameters = withNumericGuides(
  {
    kernel: enumParameter(fluidParameters.kernel.choices, "cubic-spline", {
      description: "Normalized planar density kernel",
    }),
    maximumNeighbors: fluidParameters.maximumNeighbors,
    boundaryFriction: fluidParameters.boundaryFriction,
    neighborSearchRadius: fluidParameters.neighborSearchRadius,
    surfaceTension: numberParameter(0, 0, 1e7, {
      description: "Planar free-surface line tension",
      unit: "N",
    }),
    vorticityStrength: fluidParameters.vorticityStrength,
    method: fluidParameters.method,
    smoothingRadius: fluidParameters.smoothingRadius,
    restDensity: numberParameter(1, 1e-10, 1e12, {
      description: "Rest area density",
      unit: "kg/m²",
    }),
    pressureStiffness: fluidParameters.pressureStiffness,
    viscosity: numberParameter(0.01, 0, 1e9, {
      description: "Planar dynamic viscosity",
      unit: "kg/s",
    }),
    densityIterations: fluidParameters.densityIterations,
    densityCompliance: fluidParameters.densityCompliance,
    relaxation: fluidParameters.relaxation,
  },
  {
    restDensity: [[0.7, 3], [0.1, 10], 0.01],
    surfaceTension: [[0, 0.05], [0, 0.5], 0.0001],
    viscosity: [[0, 0.1], [0, 1], 0.001],
  },
);
export class Fluid2D implements PlanarStage {
  readonly kind = "planar-fluid";
  readonly configuration = new Configuration(planarFluidParameters, "system");
  readonly boundaries = new FluidBoundaries2D();
  private readonly detach: () => void;
  private bgx = new Float64Array(0);
  private bgy = new Float64Array(0);
  private readonly wall = new Float64Array(3);
  private readonly grid = new SpatialHash2D();
  private kernel = new SmoothingKernel2D("cubic-spline", 0.2);
  private readonly neighbors = new CappedPairs();
  private capped = false;
  private readonly curl = new PlanarVorticity();
  private readonly forEachPair = (visit: PlanarPair): void => {
    if (!this.capped) {
      this.grid.forEachPair(visit);
      return;
    }
    const f = this.particles.data.fields;
    this.neighbors.visit((a, b) => {
      const x = f.x[b]! - f.x[a]!,
        y = f.y[b]! - f.y[a]!;
      visit(a, b, x, y, x * x + y * y);
    });
  };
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
    this.detach = particles.addStage(this);
  }
  private prepare(): void {
    const s = this.configuration.resolve(),
      h = s.smoothingRadius;
    if (this.kernel.h !== h || this.kernel.kind !== s.kernel)
      this.kernel = new SmoothingKernel2D(s.kernel, h);
    const f = this.particles.data.fields,
      n = this.particles.size;
    if (n > this.density.length) {
      const cap = Math.max(n, 2 * this.density.length, 8);
      this.density = new Float64Array(cap);
      this.bgx = new Float64Array(cap);
      this.bgy = new Float64Array(cap);
      this.lambda = new Float64Array(cap);
      this.dx = new Float64Array(cap);
      this.dy = new Float64Array(cap);
      this.denom = new Float64Array(cap);
    }
    this.grid.rebuild(f, n, s.neighborSearchRadius ? Math.min(h, s.neighborSearchRadius) : h);
    this.capped = s.maximumNeighbors > 0;
    if (this.capped) {
      this.neighbors.begin(n);
      this.grid.forEachPair((a, b, _x, _y, r2) => this.neighbors.add(a, b, r2));
      this.neighbors.select(s.maximumNeighbors);
    }
    const w = this.kernel.value(0);
    for (let i = 0; i < n; i++) {
      this.density[i] = w * f.mass[i]!;
      if (this.boundaries.size) {
        this.boundaries.missing(this.kernel, f.x[i]!, f.y[i]!, this.wall);
        this.density[i] = this.density[i]! + s.restDensity * this.wall[0]!;
        this.bgx[i] = this.wall[1]!;
        this.bgy[i] = this.wall[2]!;
      }
    }
    this.forEachPair((a, b, _x, _y, d2) => {
      const k = this.kernel.value(d2);
      this.density[a] = this.density[a]! + f.mass[b]! * k;
      this.density[b] = this.density[b]! + f.mass[a]! * k;
    });
  }
  densities(): Float64Array {
    this.prepare();
    return this.density.slice(0, this.particles.size);
  }
  forces(): void {
    const s = this.configuration.resolve(),
      h = s.smoothingRadius,
      f = this.particles.data.fields;
    this.prepare();
    this.forEachPair((a, b, x, y, d2) => {
      const r = Math.sqrt(d2);
      if (!r) return;
      const derivative = this.kernel.radialDerivative(r),
        rhoA = this.density[a]!,
        rhoB = this.density[b]!,
        mass = f.mass[a]! * f.mass[b]!,
        pressure =
          s.method === "sph"
            ? s.pressureStiffness *
              (Math.max(0, rhoA - s.restDensity) / rhoA ** 2 +
                Math.max(0, rhoB - s.restDensity) / rhoB ** 2)
            : 0;
      const k =
          (mass * derivative * pressure) / r +
          (2 * s.surfaceTension * mass * (-derivative / r)) / (h * s.restDensity * s.restDensity),
        visc = (-2 * s.viscosity * mass * r * derivative) / (rhoA * rhoB * (d2 + 0.01 * h * h)),
        fx = k * x + visc * (f.vx[b]! - f.vx[a]!),
        fy = k * y + visc * (f.vy[b]! - f.vy[a]!);
      f.fx[a] = f.fx[a]! + fx;
      f.fy[a] = f.fy[a]! + fy;
      f.fx[b] = f.fx[b]! - fx;
      f.fy[b] = f.fy[b]! - fy;
    });
    if (this.boundaries.size && s.method === "sph")
      for (let i = 0; i < this.particles.size; i++) {
        const rho = this.density[i]!,
          k =
            (-f.mass[i]! * s.pressureStiffness * Math.max(0, rho - s.restDensity) * s.restDensity) /
            (rho * rho);
        f.fx[i] = f.fx[i]! + k * this.bgx[i]!;
        f.fy[i] = f.fy[i]! + k * this.bgy[i]!;
      }
    if (s.vorticityStrength)
      this.curl.evaluate(
        this.particles,
        this.density,
        this.kernel,
        this.forEachPair,
        s.vorticityStrength,
      );
  }
  vorticity(): Float64Array {
    this.prepare();
    return this.curl
      .evaluate(this.particles, this.density, this.kernel, this.forEachPair, 0)
      .slice(0, this.particles.size);
  }
  project(dt: number): void {
    const s = this.configuration.resolve();
    if (this.boundaries.size) this.boundaries.advance(dt);
    if (s.method === "pbf") this.projectDensity(dt, s);
    if (this.boundaries.size) this.boundaries.project(this.particles, s.boundaryFriction);
  }
  private projectDensity(dt: number, s: ReturnType<Fluid2D["configuration"]["resolve"]>): void {
    const f = this.particles.data.fields,
      n = this.particles.size,
      rho = s.restDensity,
      alpha = s.densityCompliance / (dt * dt);
    this.prepare();
    this.lambda.fill(0, 0, n);
    for (let k = 0; k < s.densityIterations; k++) {
      if (k) this.prepare();
      this.dx.fill(0, 0, n);
      this.dy.fill(0, 0, n);
      this.denom.fill(0, 0, n);
      if (this.boundaries.size) {
        this.dx.set(this.bgx.subarray(0, n));
        this.dy.set(this.bgy.subarray(0, n));
      }
      this.forEachPair((a, b, x, y, d2) => {
        const r = Math.sqrt(d2);
        if (!r) return;
        const g = -this.kernel.radialDerivative(r) / (rho * r),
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
        if (this.boundaries.size) {
          const k = f.invMass[i]! * this.denom[i]!;
          this.dx[i] = k * this.bgx[i]!;
          this.dy[i] = k * this.bgy[i]!;
        } else this.dx[i] = this.dy[i] = 0;
      }
      this.forEachPair((a, b, x, y, d2) => {
        const r = Math.sqrt(d2);
        if (!r) return;
        const g =
            (-this.kernel.radialDerivative(r) / (rho * r)) *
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
  dispose(): void {
    this.detach();
  }
  capture(): StateValue {
    return {
      version: 2,
      configuration: copyStateValue(this.configuration.snapshot()),
      boundaries: this.boundaries.capture(),
    };
  }
  static fromSnapshot(p: ParticleSystem2D, state: StateValue): Fluid2D {
    const s = stateRecord(state),
      config = new Configuration(planarFluidParameters, "system");
    const legacy = s.version === 1 && s.scope === "system";
    if (!legacy && s.version !== 2) throw new RangeError("Unknown planar fluid archive");
    config.restore(legacy ? s : s.configuration);
    positive(config.get("smoothingRadius"), "kernel support");
    const fluid = new Fluid2D(p, config.snapshot().overrides);
    try {
      if (!legacy) fluid.boundaries.restore(s.boundaries);
      return fluid;
    } catch (error) {
      fluid.dispose();
      throw error;
    }
  }
}
