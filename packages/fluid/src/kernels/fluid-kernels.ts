/**
 * Per-step data of the fluid kernels, packed by fluid index k (not by
 * particle index). The fluid writes the inputs, a kernel the outputs.
 */
export interface FluidBuffers {
  /** xyz per particle. */
  readonly positions: Float64Array;
  /** xyz per particle (viscosity input). */
  readonly velocities: Float64Array;
  /** Boundary density per particle as a fraction of the rest density. */
  readonly boundary: Float64Array;
  /** Outputs of `lambdas`: density and multiplier per particle. */
  readonly density: Float64Array;
  readonly lambda: Float64Array;
  /** Output of `deltas` (position correction) and `viscosity` (velocity change), xyz. */
  readonly delta: Float64Array;
  /** CSR neighbour lists: the neighbours of k are `neighbors[start[k] .. start[k + 1]]`. */
  readonly start: Int32Array;
  readonly neighbors: Int32Array;
}

/** Constants of the kernels; see `PositionBasedFluid` for the formulas. */
export interface FluidKernelParams {
  /** Smoothing radius h and h². */
  readonly radius: number;
  readonly radius2: number;
  /** m·poly6 coefficient. */
  readonly massPoly6: number;
  /** m/ρ₀ · spiky gradient coefficient. */
  readonly gradient: number;
  readonly inverseRestDensity: number;
  readonly restDensity: number;
  readonly relaxation: number;
  /** 2·m·poly6·c (XSPH). */
  readonly viscosityWeight: number;
}

/**
 * Compute backend of the fluid (Strategy). Each pass is a Jacobi loop over
 * particles that writes only the outputs of its own particle, so backends
 * may vectorize or split it across threads.
 */
export interface FluidKernels {
  /** Backend name for diagnostics, e.g. "scalar", "wasm", "wasm-simd", "wasm-workers". */
  readonly name: string;
  /**
   * Buffers for `particles` particles and `pairs` neighbour entries. Arrays
   * may be replaced, so callers re-read them after every call.
   */
  reserve(particles: number, pairs: number): FluidBuffers;
  /** density and lambda of particles [0, n). */
  lambdas(n: number, params: FluidKernelParams): void;
  /** Position corrections Σⱼ (λᵢ + λⱼ)·g·(h − r)²·r̂ into `delta`. */
  deltas(n: number, params: FluidKernelParams): void;
  /** XSPH velocity changes into `delta`. */
  viscosity(n: number, params: FluidKernelParams): void;
  /** Releases backend resources (workers); the kernels must not be used afterwards. */
  dispose(): void;
}

/** Plain typed arrays with doubling growth. */
class ScalarBuffers implements FluidBuffers {
  positions = new Float64Array(0);
  velocities = new Float64Array(0);
  boundary = new Float64Array(0);
  density = new Float64Array(0);
  lambda = new Float64Array(0);
  delta = new Float64Array(0);
  start = new Int32Array(1);
  neighbors = new Int32Array(0);

  reserve(particles: number, pairs: number): void {
    if (this.density.length < particles) {
      const n = Math.max(particles, 2 * this.density.length, 64);
      const grow = (old: Float64Array, stride: number) => {
        const next = new Float64Array(n * stride);
        next.set(old);
        return next;
      };
      this.positions = grow(this.positions, 3);
      this.velocities = grow(this.velocities, 3);
      this.boundary = grow(this.boundary, 1);
      this.density = grow(this.density, 1);
      this.lambda = grow(this.lambda, 1);
      this.delta = grow(this.delta, 3);
      const start = new Int32Array(n + 1);
      start.set(this.start);
      this.start = start;
    }
    if (this.neighbors.length < pairs) {
      const next = new Int32Array(Math.max(pairs, 2 * this.neighbors.length, 1024));
      next.set(this.neighbors);
      this.neighbors = next;
    }
  }
}

/**
 * Reference backend in JavaScript: the baseline the others are measured
 * against. The WebAssembly scalar backend performs the same operations in
 * the same order and gives bit-identical results.
 */
export class ScalarFluidKernels implements FluidKernels {
  readonly name = "scalar";
  private readonly buffers = new ScalarBuffers();

  reserve(particles: number, pairs: number): FluidBuffers {
    this.buffers.reserve(particles, pairs);
    return this.buffers;
  }

  lambdas(n: number, p: FluidKernelParams): void {
    const { positions: x, boundary, density, lambda, start, neighbors } = this.buffers;
    const radius = p.radius;
    const r2 = p.radius2;
    const massPoly6 = p.massPoly6;
    const g = p.gradient;
    const inverseRho = p.inverseRestDensity;
    const restDensity = p.restDensity;
    const relaxation = p.relaxation;
    for (let k = 0; k < n; k++) {
      const xi = x[k * 3]!;
      const yi = x[k * 3 + 1]!;
      const zi = x[k * 3 + 2]!;
      let rho = massPoly6 * r2 * r2 * r2;
      let gx = 0;
      let gy = 0;
      let gz = 0;
      let sum = 0;
      const end = start[k + 1]!;
      for (let s = start[k]!; s < end; s++) {
        const j = neighbors[s]!;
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
      rho += boundary[k]! * restDensity;
      density[k] = rho;
      const C = rho * inverseRho - 1;
      lambda[k] = C > 0 ? -C / (gx * gx + gy * gy + gz * gz + sum + relaxation) : 0;
    }
  }

  deltas(n: number, p: FluidKernelParams): void {
    const { positions: x, lambda, delta, start, neighbors } = this.buffers;
    const radius = p.radius;
    const r2 = p.radius2;
    const g = p.gradient;
    for (let k = 0; k < n; k++) {
      const xi = x[k * 3]!;
      const yi = x[k * 3 + 1]!;
      const zi = x[k * 3 + 2]!;
      const li = lambda[k]!;
      let ux = 0;
      let uy = 0;
      let uz = 0;
      const end = start[k + 1]!;
      for (let s = start[k]!; s < end; s++) {
        const j = neighbors[s]!;
        const lambdas = li + lambda[j]!;
        if (lambdas === 0) continue;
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
  }

  viscosity(n: number, p: FluidKernelParams): void {
    const { positions: x, velocities: v, density, delta, start, neighbors } = this.buffers;
    const r2 = p.radius2;
    const weight = p.viscosityWeight;
    for (let k = 0; k < n; k++) {
      const xi = x[k * 3]!;
      const yi = x[k * 3 + 1]!;
      const zi = x[k * 3 + 2]!;
      const vx = v[k * 3]!;
      const vy = v[k * 3 + 1]!;
      const vz = v[k * 3 + 2]!;
      const rho = density[k]!;
      let ax = 0;
      let ay = 0;
      let az = 0;
      const end = start[k + 1]!;
      for (let s = start[k]!; s < end; s++) {
        const j = neighbors[s]!;
        const dx = xi - x[j * 3]!;
        const dy = yi - x[j * 3 + 1]!;
        const dz = zi - x[j * 3 + 2]!;
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r2) continue;
        const w = r2 - d2;
        const scale = (weight * w * w * w) / (rho + density[j]!);
        ax += (v[j * 3]! - vx) * scale;
        ay += (v[j * 3 + 1]! - vy) * scale;
        az += (v[j * 3 + 2]! - vz) * scale;
      }
      delta[k * 3] = ax;
      delta[k * 3 + 1] = ay;
      delta[k * 3 + 2] = az;
    }
  }

  dispose(): void {
    // Nothing to release: plain arrays.
  }
}
