import { Float64Columns } from "@ningy/physics-memory";
import { SpatialHash3D, type ParticleSystem3D, type PairVisitor } from "@ningy/physics-particles";
import type { Values } from "@ningy/physics-config";
import type { fluidParameters } from "./parameters.js";
import { SmoothingKernel3D } from "../kernel/radial.js";
import { FluidBoundaries } from "../boundary/planes.js";
const fields = [
  "density",
  "gx",
  "gy",
  "gz",
  "bgx",
  "bgy",
  "bgz",
  "denominator",
  "lambda",
  "delta",
  "dx",
  "dy",
  "dz",
  "wx",
  "wy",
  "wz",
  "curl",
  "ex",
  "ey",
  "ez",
  "parent",
  "mass",
  "sumX",
  "sumY",
  "sumZ",
] as const;
export type FluidSettings = Values<typeof fluidParameters>;
export class FluidNeighborhood {
  readonly scratch = new Float64Columns(fields);
  readonly grid = new SpatialHash3D();
  readonly walls = new FluidBoundaries();
  kernel = new SmoothingKernel3D("poly6", 0.2);
  private pairs: number[] | undefined;
  private points: ParticleSystem3D | undefined;
  private readonly cap = new Float64Array(4);
  prepare(particles: ParticleSystem3D, s: FluidSettings): void {
    if (this.kernel.kind !== s.kernel || this.kernel.h !== s.smoothingRadius)
      this.kernel = new SmoothingKernel3D(s.kernel, s.smoothingRadius);
    const n = particles.size;
    this.points = particles;
    while (this.scratch.size < n) this.scratch.append();
    this.grid.rebuild(
      particles.data.fields,
      n,
      s.neighborSearchRadius
        ? Math.min(s.neighborSearchRadius, s.smoothingRadius)
        : s.smoothingRadius,
    );
    if (s.maximumNeighbors) {
      const candidates: { a: number; b: number; r: number }[] = [],
        degree = new Uint32Array(n),
        chosen: number[] = [];
      this.grid.forEachPair((a, b, _x, _y, _z, r) => candidates.push({ a, b, r }));
      candidates.sort((a, b) => a.r - b.r || a.a - b.a || a.b - b.b);
      for (const { a, b } of candidates) {
        if (degree[a]! >= s.maximumNeighbors || degree[b]! >= s.maximumNeighbors) continue;
        degree[a] = degree[a]! + 1;
        degree[b] = degree[b]! + 1;
        chosen.push(a, b);
      }
      this.pairs = chosen;
    } else this.pairs = undefined;
  }
  forEachPair(visit: PairVisitor): void {
    if (!this.pairs) {
      this.grid.forEachPair(visit);
      return;
    }
    const p = this.points!.data.fields;
    for (let i = 0; i < this.pairs.length; i += 2) {
      const a = this.pairs[i]!,
        b = this.pairs[i + 1]!,
        x = p.x[b]! - p.x[a]!,
        y = p.y[b]! - p.y[a]!,
        z = p.z[b]! - p.z[a]!;
      visit(a, b, x, y, z, x * x + y * y + z * z);
    }
  }
  evaluate(particles: ParticleSystem3D, settings: FluidSettings, gradients: boolean): void {
    this.prepare(particles, settings);
    const n = particles.size,
      s = this.scratch.fields,
      p = particles.data.fields,
      k = this.kernel,
      rest = settings.restDensity,
      self = k.value(0),
      wall = this.cap;
    for (let i = 0; i < n; i++) {
      s.density[i] = p.mass[i]! * self;
      if (this.walls.size) {
        this.walls.missing(k, p.x[i]!, p.y[i]!, p.z[i]!, wall);
        s.density[i] = s.density[i]! + rest * wall[0]!;
        s.bgx[i] = wall[1]!;
        s.bgy[i] = wall[2]!;
        s.bgz[i] = wall[3]!;
      } else s.bgx[i] = s.bgy[i] = s.bgz[i] = 0;
      if (gradients) {
        s.gx[i] = s.bgx[i]!;
        s.gy[i] = s.bgy[i]!;
        s.gz[i] = s.bgz[i]!;
        s.denominator[i] = 0;
      }
    }
    this.forEachPair((a, b, dx, dy, dz, r2) => {
      const w = k.value(r2),
        ma = p.mass[a]!,
        mb = p.mass[b]!;
      s.density[a] = s.density[a]! + mb * w;
      s.density[b] = s.density[b]! + ma * w;
      if (!gradients) return;
      const gradient = k.gradientFactor(r2) / rest,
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
