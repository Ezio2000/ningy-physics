import { ValidationError } from "@ningy/physics-core";
import {
  type ParticleColumns,
  type ParticleConstraintSet,
  type ParticleSystem3,
  SpatialHash3,
  type SurfaceVisitor,
} from "@ningy/physics-particles";

/** Plain copy of a {@link PositionBasedFluid}'s simulation state. */
export interface FluidState {
  /** Particle index of each fluid particle. */
  readonly indices: Int32Array;
  /**
   * The Verlet neighbour lists and the positions they were built at. They
   * are state, not a cache: a rebuild lists neighbours in another order,
   * which changes floating-point sums.
   */
  readonly built: Float64Array;
  readonly neighborStart: Int32Array;
  readonly neighbors: Int32Array;
  readonly isStale: boolean;
  /** Densities of the last sub-step (for `densityError` and viscosity). */
  readonly density: Float64Array;
}

export interface FluidOptions {
  /** Rest density ρ₀ (kg/m³). Default 1000. */
  readonly restDensity?: number;
  /** Particle spacing at rest (m); particle radius is half of it. */
  readonly spacing: number;
  /** SPH smoothing length h as a multiple of the spacing. Default 2. */
  readonly smoothing?: number;
  /** XSPH viscosity coefficient (0–1). Default 0.05. */
  readonly viscosity?: number;
  /**
   * Friction of the fluid particles against colliders. Default 0
   * (free-slip walls): a fluid at rest carries no shear stress, which static
   * friction on wall contacts would add; viscosity provides the drag.
   */
  readonly friction?: number;
  /**
   * Constraint relaxation ε (CFM) relative to Σ|∇C|² of a particle on the
   * rest lattice. Default 1: the Jacobi update over ~30 neighbours
   * overshoots without it.
   */
  readonly relaxation?: number;
}

/**
 * Position Based Fluids (Macklin & Müller 2013) as a particle constraint
 * set. For each fluid particle the density ρᵢ = Σⱼ m·W(xᵢ − xⱼ, h)
 * (poly6) defines the constraint Cᵢ = ρᵢ/ρ₀ − 1 (ρ₀ calibrated to the
 * kernel's estimate on the rest lattice), enforced unilaterally
 * (only compression is corrected, so free surfaces do not clump without
 * an artificial-pressure term). Per sub-step:
 *
 *   λᵢ = −Cᵢ / (Σₖ |∇ₖCᵢ|² + ε),  Δxᵢ = (m/ρ₀)·Σⱼ (λᵢ + λⱼ)·∇W(xᵢ − xⱼ, h)  (spiky)
 *
 * applied Jacobi-style; XSPH viscosity smooths velocities afterwards.
 * Neighbours come from Verlet lists over a spatial hash (radius h + skin,
 * rebuilt when a particle has moved half the skin). Fluid particles share
 * one collision phase, so the particle system's hard contacts leave them to
 * the density constraint but keep them apart from other particles; contacts
 * with colliders (and two-way coupling with dynamic bodies) come from the
 * particle system.
 *
 * Solid boundaries contribute density as if the half-space behind each
 * nearby collider surface were filled with fluid at rest (a planar volume
 * map): for distance d to the surface, ρ_b = ρ₀·Φ(d/h) with the poly6
 * half-space fraction Φ(q) = (P(1) − P(q))/(2P(1)), P(t) = ∫₀ᵗ(1 − s²)⁴ds.
 * Without it particles within h of a wall see too few neighbours and the
 * unilateral constraint lets them pack closer, losing volume (≈ 30 % in a
 * shallow tank). The boundary term only raises the density: the push off
 * the surface comes from the particle system's contacts, which pass the
 * pressure to dynamic bodies Gauss–Seidel style with exact momentum
 * exchange. (A boundary-gradient push would act on a light body from many
 * particles at once, Jacobi style, and measurably over-supported floating
 * bodies.) Corners count overlapping half-spaces twice.
 */
/** P(t) = ∫₀ᵗ (1 − s²)⁴ ds; P(1) = 128/315. */
function halfSpaceIntegral(t: number): number {
  const t2 = t * t;
  return t * (1 + t2 * (-4 / 3 + t2 * (6 / 5 + t2 * (-4 / 7 + t2 / 9))));
}

const P1 = 128 / 315;

export class PositionBasedFluid implements ParticleConstraintSet {
  readonly restDensity: number;
  readonly spacing: number;
  readonly h: number;
  readonly viscosity: number;
  readonly friction: number;
  /** Absolute relaxation ε: the relative option times the rest-lattice Σ|∇C|². */
  readonly relaxation: number;
  /** Mass of each fluid particle: ρ₀·spacing³. */
  readonly particleMass: number;
  /**
   * Density the kernel estimates for particles on the rest lattice; the
   * constraint uses it as ρ₀, so a fluid at rest spacing is exactly at rest
   * (the poly6 lattice sum differs from the physical density by a few %).
   */
  readonly kernelRestDensity: number;
  readonly phase: number;
  private readonly system: ParticleSystem3;
  private indices = new Int32Array(64);
  private count = 0;
  private readonly hash = new SpatialHash3();
  /** Verlet list skin: neighbours are listed within h + skin. */
  private readonly skin: number;
  /** Fluid particle positions at the last neighbour build (packed by fluid index). */
  private built = new Float64Array(0);
  /** Set when particles are added: the lists must be rebuilt. */
  private isStale = true;
  private neighborStart = new Int32Array(1);
  private neighbors: Int32Array = new Int32Array(1024);
  private density = new Float64Array(0);
  private lambda = new Float64Array(0);
  private delta = new Float64Array(0);
  private readonly poly6: number;
  private readonly spikyGradient: number;
  /** Boundary density (fraction of ρ₀) accumulated by `accumulateBoundary`. */
  private boundaryDensity = 0;
  private readonly accumulateBoundary: SurfaceVisitor;

  constructor(system: ParticleSystem3, options: FluidOptions) {
    if (!(options.spacing > 0) || !Number.isFinite(options.spacing)) {
      throw new ValidationError("spacing", "expected a positive finite number");
    }
    this.system = system;
    this.restDensity = options.restDensity ?? 1000;
    if (!(this.restDensity > 0))
      throw new ValidationError("restDensity", "expected a positive number");
    this.spacing = options.spacing;
    this.h = (options.smoothing ?? 2) * options.spacing;
    this.skin = 0.25 * this.h;
    this.viscosity = options.viscosity ?? 0.05;
    this.friction = options.friction ?? 0;
    const relaxation = options.relaxation ?? 1;
    if (!(relaxation >= 0))
      throw new ValidationError("relaxation", "expected a non-negative number");
    this.particleMass = this.restDensity * this.spacing ** 3;
    // Fluid phase: unique per fluid, derived from the first particle index.
    this.phase = -(0x40000000 + system.particles.size);
    this.poly6 = 315 / (64 * Math.PI * this.h ** 9);
    this.spikyGradient = -45 / (Math.PI * this.h ** 6);
    const reach = Math.ceil(this.h / this.spacing);
    let sum = 0;
    // Σ(h − r)⁴ over lattice neighbours: Σ|∇ⱼC|² = (m·spiky/ρ₀)²·Σ(h − r)⁴.
    let gradient = 0;
    for (let a = -reach; a <= reach; a++) {
      for (let b = -reach; b <= reach; b++) {
        for (let c = -reach; c <= reach; c++) {
          const r2 = (a * a + b * b + c * c) * this.spacing ** 2;
          const w = this.h * this.h - r2;
          if (w <= 0) continue;
          sum += this.poly6 * w * w * w;
          if (r2 > 0) gradient += (this.h - Math.sqrt(r2)) ** 4;
        }
      }
    }
    this.kernelRestDensity = this.particleMass * sum;
    const g = (this.particleMass * this.spikyGradient) / this.kernelRestDensity;
    this.relaxation = relaxation * g * g * gradient;
    this.accumulateBoundary = (distance) => {
      const q = Math.max(distance, 0) / this.h;
      if (q < 1) this.boundaryDensity += (P1 - halfSpaceIntegral(q)) / (2 * P1);
    };
    system.addConstraintSet(this);
  }

  /** Number of fluid particles. */
  get size(): number {
    return this.count;
  }

  /** Particle index of fluid particle k. */
  particleAt(k: number): number {
    return this.indices[k]!;
  }

  /** Adds one fluid particle at rest spacing; returns its particle index. */
  addParticle(
    position: readonly [number, number, number],
    velocity?: readonly [number, number, number],
  ): number {
    const index = this.system.particles.add({
      position,
      ...(velocity ? { velocity } : {}),
      mass: this.particleMass,
      radius: this.spacing / 2,
      phase: this.phase,
      friction: this.friction,
    });
    if (this.count === this.indices.length) {
      const grown = new Int32Array(this.indices.length * 2);
      grown.set(this.indices);
      this.indices = grown;
    }
    this.indices[this.count++] = index;
    this.isStale = true;
    return index;
  }

  /** Fills the box [min, max] with particles on a cubic lattice at rest spacing. */
  addBlock(min: readonly [number, number, number], max: readonly [number, number, number]): number {
    const d = this.spacing;
    let added = 0;
    for (let z = min[2] + d / 2; z <= max[2] - d / 2 + 1e-9; z += d) {
      for (let y = min[1] + d / 2; y <= max[1] - d / 2 + 1e-9; y += d) {
        for (let x = min[0] + d / 2; x <= max[0] - d / 2 + 1e-9; x += d) {
          this.addParticle([x, y, z]);
          added++;
        }
      }
    }
    return added;
  }

  /**
   * Verlet neighbour lists: pairs within h + skin of the positions at the
   * last build. A pair's distance changes by at most twice the largest
   * displacement since then, so while every particle has moved less than
   * skin/2 the lists still hold every pair within h. Rebuilds only when
   * that fails, so calm fluid rarely pays for the search.
   */
  private updateNeighbors(x: Float64Array): void {
    const n = this.count;
    const built = this.built;
    const limit = (this.skin / 2) ** 2;
    let isStale = this.isStale || built.length < n * 3;
    for (let k = 0; k < n && !isStale; k++) {
      const i = this.indices[k]!;
      const dx = x[i * 3]! - built[k * 3]!;
      const dy = x[i * 3 + 1]! - built[k * 3 + 1]!;
      const dz = x[i * 3 + 2]! - built[k * 3 + 2]!;
      isStale = dx * dx + dy * dy + dz * dz > limit;
    }
    if (!isStale) return;
    this.isStale = false;
    if (built.length < n * 3) this.built = new Float64Array(n * 6);
    for (let k = 0; k < n; k++) {
      const i = this.indices[k]!;
      this.built[k * 3] = x[i * 3]!;
      this.built[k * 3 + 1] = x[i * 3 + 1]!;
      this.built[k * 3 + 2] = x[i * 3 + 2]!;
    }
    const reach = this.h + this.skin;
    this.hash.build(this.built, n, reach);
    if (this.neighborStart.length < n + 1) this.neighborStart = new Int32Array(n + 1);
    this.neighbors = this.hash.neighborLists(
      this.built,
      n,
      reach,
      this.neighborStart,
      this.neighbors,
    );
    if (this.density.length < n) {
      this.density = new Float64Array(n);
      this.lambda = new Float64Array(n);
      this.delta = new Float64Array(n * 3);
    }
  }

  solve(particles: ParticleColumns): void {
    const n = this.count;
    const x = particles.position;
    this.updateNeighbors(x);
    // Hot loops read locals only (V8 keeps them in registers).
    const indices = this.indices;
    const starts = this.neighborStart;
    const neighbors = this.neighbors;
    const density = this.density;
    const lambda = this.lambda;
    const delta = this.delta;
    const radius = this.h;
    const r2 = radius * radius;
    const relaxation = this.relaxation;
    const massPoly6 = this.particleMass * this.poly6;
    const restDensity = this.kernelRestDensity;
    const inverseRho = 1 / restDensity;
    const g = this.particleMass * inverseRho * this.spikyGradient;
    // Densities and multipliers.
    for (let k = 0; k < n; k++) {
      const i = indices[k]!;
      const xi = x[i * 3]!;
      const yi = x[i * 3 + 1]!;
      const zi = x[i * 3 + 2]!;
      let rho = massPoly6 * r2 * r2 * r2;
      let gx = 0;
      let gy = 0;
      let gz = 0;
      let sum = 0;
      const end = starts[k + 1]!;
      for (let s = starts[k]!; s < end; s++) {
        const j = indices[neighbors[s]!]!;
        const dx = xi - x[j * 3]!;
        const dy = yi - x[j * 3 + 1]!;
        const dz = zi - x[j * 3 + 2]!;
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r2) continue;
        const w = r2 - d2;
        rho += massPoly6 * w * w * w;
        if (d2 < 1e-24) continue;
        const d = Math.sqrt(d2);
        // ∇W(xᵢ − xⱼ) scaled by m/ρ₀: g·(h − r)²·r̂.
        const scale = (g * (radius - d) * (radius - d)) / d;
        const ax = scale * dx;
        const ay = scale * dy;
        const az = scale * dz;
        gx += ax;
        gy += ay;
        gz += az;
        sum += ax * ax + ay * ay + az * az;
      }
      // Boundary density from nearby collider surfaces.
      this.boundaryDensity = 0;
      this.system.forEachSurface(xi, yi, zi, radius, this.accumulateBoundary);
      rho += this.boundaryDensity * restDensity;
      density[k] = rho;
      const C = rho * inverseRho - 1;
      lambda[k] = C > 0 ? -C / (gx * gx + gy * gy + gz * gz + sum + relaxation) : 0;
    }
    // Position corrections (Jacobi), then applied together.
    for (let k = 0; k < n; k++) {
      const i = indices[k]!;
      const xi = x[i * 3]!;
      const yi = x[i * 3 + 1]!;
      const zi = x[i * 3 + 2]!;
      const li = lambda[k]!;
      let ux = 0;
      let uy = 0;
      let uz = 0;
      const end = starts[k + 1]!;
      for (let s = starts[k]!; s < end; s++) {
        const m = neighbors[s]!;
        const lambdas = li + lambda[m]!;
        if (lambdas === 0) continue;
        const j = indices[m]!;
        const dx = xi - x[j * 3]!;
        const dy = yi - x[j * 3 + 1]!;
        const dz = zi - x[j * 3 + 2]!;
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r2 || d2 < 1e-24) continue;
        const d = Math.sqrt(d2);
        const scale = (lambdas * g * (radius - d) * (radius - d)) / d;
        ux += scale * dx;
        uy += scale * dy;
        uz += scale * dz;
      }
      delta[k * 3] = ux;
      delta[k * 3 + 1] = uy;
      delta[k * 3 + 2] = uz;
    }
    const inverseMass = particles.inverseMass;
    for (let k = 0; k < n; k++) {
      const i = indices[k]!;
      if (inverseMass[i] === 0) continue;
      x[i * 3] = x[i * 3]! + delta[k * 3]!;
      x[i * 3 + 1] = x[i * 3 + 1]! + delta[k * 3 + 1]!;
      x[i * 3 + 2] = x[i * 3 + 2]! + delta[k * 3 + 2]!;
    }
  }

  /**
   * XSPH viscosity: vᵢ += c·Σⱼ (vⱼ − vᵢ)·(2m/(ρᵢ + ρⱼ))·W(xᵢ − xⱼ). The
   * symmetric weight makes the pairwise exchanges cancel, so viscosity
   * conserves momentum exactly.
   */
  updateVelocities(particles: ParticleColumns): void {
    if (this.viscosity === 0) return;
    const n = this.count;
    const x = particles.position;
    const v = particles.velocity;
    const indices = this.indices;
    const starts = this.neighborStart;
    const neighbors = this.neighbors;
    const density = this.density;
    const delta = this.delta;
    const r2 = this.h * this.h;
    const weight = 2 * this.particleMass * this.poly6 * this.viscosity;
    for (let k = 0; k < n; k++) {
      const i = indices[k]!;
      const xi = x[i * 3]!;
      const yi = x[i * 3 + 1]!;
      const zi = x[i * 3 + 2]!;
      const vx = v[i * 3]!;
      const vy = v[i * 3 + 1]!;
      const vz = v[i * 3 + 2]!;
      const rho = density[k]!;
      let ax = 0;
      let ay = 0;
      let az = 0;
      const end = starts[k + 1]!;
      for (let s = starts[k]!; s < end; s++) {
        const m = neighbors[s]!;
        const j = indices[m]!;
        const dx = xi - x[j * 3]!;
        const dy = yi - x[j * 3 + 1]!;
        const dz = zi - x[j * 3 + 2]!;
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r2) continue;
        const w = r2 - d2;
        const scale = (weight * w * w * w) / (rho + density[m]!);
        ax += (v[j * 3]! - vx) * scale;
        ay += (v[j * 3 + 1]! - vy) * scale;
        az += (v[j * 3 + 2]! - vz) * scale;
      }
      delta[k * 3] = ax;
      delta[k * 3 + 1] = ay;
      delta[k * 3 + 2] = az;
    }
    for (let k = 0; k < n; k++) {
      const i = indices[k]!;
      v[i * 3] = v[i * 3]! + delta[k * 3]!;
      v[i * 3 + 1] = v[i * 3 + 1]! + delta[k * 3 + 1]!;
      v[i * 3 + 2] = v[i * 3 + 2]! + delta[k * 3 + 2]!;
    }
  }

  /** Copies the fluid's particles, neighbour lists and densities (memento). */
  saveState(): FluidState {
    const n = this.count;
    const hasLists = !this.isStale && this.built.length >= n * 3;
    return {
      indices: this.indices.slice(0, n),
      built: hasLists ? this.built.slice(0, n * 3) : new Float64Array(0),
      neighborStart: hasLists ? this.neighborStart.slice(0, n + 1) : new Int32Array(0),
      neighbors: hasLists ? this.neighbors.slice(0, this.neighborStart[n]!) : new Int32Array(0),
      isStale: !hasLists,
      density: this.density.slice(0, Math.min(n, this.density.length)),
    };
  }

  /** Replaces the fluid's state; indices must refer to existing particles. */
  loadState(state: unknown, _particles: ParticleColumns, particleCount: number): void {
    const s = state as FluidState;
    const invalid = (reason: string) => new ValidationError("fluid", reason);
    if (typeof state !== "object" || state === null) throw invalid("expected an object");
    if (
      !(s.indices instanceof Int32Array) ||
      !(s.built instanceof Float64Array) ||
      !(s.neighborStart instanceof Int32Array) ||
      !(s.neighbors instanceof Int32Array) ||
      !(s.density instanceof Float64Array) ||
      typeof s.isStale !== "boolean"
    ) {
      throw invalid("malformed fluid state");
    }
    const n = s.indices.length;
    for (const i of s.indices)
      if (!(i >= 0 && i < particleCount)) throw invalid("unknown particle");
    if (!s.isStale) {
      if (
        s.built.length !== n * 3 ||
        s.neighborStart.length !== n + 1 ||
        s.neighborStart[0] !== 0
      ) {
        throw invalid("neighbour lists do not match the particles");
      }
      for (let k = 0; k < n; k++) {
        if (!(s.neighborStart[k + 1]! >= s.neighborStart[k]!)) throw invalid("bad neighbour list");
      }
      if (s.neighborStart[n] !== s.neighbors.length) throw invalid("bad neighbour list");
      for (const m of s.neighbors) if (!(m >= 0 && m < n)) throw invalid("unknown neighbour");
    }
    if (s.density.length > n) throw invalid("too many densities");
    // Keep spare capacity: growth doubles the length, which must not be zero.
    this.indices = new Int32Array(Math.max(64, n));
    this.indices.set(s.indices);
    this.count = n;
    this.isStale = s.isStale;
    if (!s.isStale) {
      this.built = s.built.slice();
      this.neighborStart = s.neighborStart.slice();
      this.neighbors = s.neighbors.length > 0 ? s.neighbors.slice() : new Int32Array(1024);
    }
    this.density = new Float64Array(Math.max(n, 1));
    this.density.set(s.density);
    this.lambda = new Float64Array(Math.max(n, 1));
    this.delta = new Float64Array(Math.max(n, 1) * 3);
  }

  /**
   * Density error of the last sub-step: the largest and the mean relative
   * compression max(ρ/ρ₀ − 1, 0) over the fluid particles.
   */
  densityError(): { max: number; mean: number } {
    let max = 0;
    let sum = 0;
    for (let k = 0; k < this.count; k++) {
      const error = Math.max(0, this.density[k]! / this.kernelRestDensity - 1);
      max = Math.max(max, error);
      sum += error;
    }
    return { max, mean: this.count > 0 ? sum / this.count : 0 };
  }
}
