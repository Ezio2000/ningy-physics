import { ValidationError } from "@ningy/physics-core";
import { SoaStore, type SoaStoreState } from "@ningy/physics-memory";
import type { ParticleColumns } from "../particle-store.js";

const SCHEMA = {
  a: "i32",
  b: "i32",
  c: "i32",
  d: "i32",
  restVolume: "f64",
  /** Compliance (m³/N-like units, 1/stiffness); 0 is incompressible. */
  compliance: "f64",
} as const;

const GRADIENT = new Float64Array(12);

/** Signed volume of tetrahedron (a, b, c, d): (1/6)·(b − a)·((c − a) × (d − a)). */
export function tetraVolume(x: Float64Array, a: number, b: number, c: number, d: number): number {
  const ax = x[a * 3]!;
  const ay = x[a * 3 + 1]!;
  const az = x[a * 3 + 2]!;
  const bx = x[b * 3]! - ax;
  const by = x[b * 3 + 1]! - ay;
  const bz = x[b * 3 + 2]! - az;
  const cx = x[c * 3]! - ax;
  const cy = x[c * 3 + 1]! - ay;
  const cz = x[c * 3 + 2]! - az;
  const dx = x[d * 3]! - ax;
  const dy = x[d * 3 + 1]! - ay;
  const dz = x[d * 3 + 2]! - az;
  return (bx * (cy * dz - cz * dy) + by * (cz * dx - cx * dz) + bz * (cx * dy - cy * dx)) / 6;
}

/** GRADIENT[o..o+2] = (p − a) × (q − a) / 6. */
function crossInto(x: Float64Array, a: number, p: number, q: number, o: number): void {
  const ux = x[p * 3]! - x[a * 3]!;
  const uy = x[p * 3 + 1]! - x[a * 3 + 1]!;
  const uz = x[p * 3 + 2]! - x[a * 3 + 2]!;
  const vx = x[q * 3]! - x[a * 3]!;
  const vy = x[q * 3 + 1]! - x[a * 3 + 1]!;
  const vz = x[q * 3 + 2]! - x[a * 3 + 2]!;
  GRADIENT[o] = (uy * vz - uz * vy) / 6;
  GRADIENT[o + 1] = (uz * vx - ux * vz) / 6;
  GRADIENT[o + 2] = (ux * vy - uy * vx) / 6;
}

function squaredNorm(o: number): number {
  return (
    GRADIENT[o]! * GRADIENT[o]! +
    GRADIENT[o + 1]! * GRADIENT[o + 1]! +
    GRADIENT[o + 2]! * GRADIENT[o + 2]!
  );
}

function move(x: Float64Array, particle: number, scale: number, o: number): void {
  x[particle * 3] = x[particle * 3]! + scale * GRADIENT[o]!;
  x[particle * 3 + 1] = x[particle * 3 + 1]! + scale * GRADIENT[o + 1]!;
  x[particle * 3 + 2] = x[particle * 3 + 2]! + scale * GRADIENT[o + 2]!;
}

/**
 * Tetrahedral volume constraints C = V − V₀ (XPBD; Müller et al.). With the
 * edge distance constraints of the same mesh they give a soft body whose
 * volume stiffness and shear stiffness are set separately. Gradients:
 * ∇_b V = (c − a) × (d − a) / 6 and cyclic, ∇_a V = −(∇_b + ∇_c + ∇_d).
 */
function isIndex(value: number | undefined, count: number): boolean {
  return value !== undefined && Number.isInteger(value) && value >= 0 && value < count;
}

export class VolumeConstraints {
  private readonly store = new SoaStore(SCHEMA, { initialCapacity: 128 });

  get size(): number {
    return this.store.size;
  }

  /** Adds a tetrahedron; the rest volume is the current (signed) volume. */
  add(
    particles: ParticleColumns,
    a: number,
    b: number,
    c: number,
    d: number,
    compliance = 0,
  ): number {
    if (!(compliance >= 0))
      throw new ValidationError("compliance", "expected a non-negative number");
    const volume = tetraVolume(particles.position, a, b, c, d);
    if (Math.abs(volume) < 1e-15)
      throw new ValidationError("tetrahedron", "degenerate tetrahedron");
    const i = this.store.push();
    const s = this.store.columns;
    s.a[i] = a;
    s.b[i] = b;
    s.c[i] = c;
    s.d[i] = d;
    s.restVolume[i] = volume;
    s.compliance[i] = compliance;
    return i;
  }

  /** Copies the constraints (memento). */
  saveState(): SoaStoreState {
    return this.store.saveState();
  }

  /** Replaces the constraints; every particle index must be below `particleCount`. */
  loadState(state: SoaStoreState, particleCount: number): void {
    const rows = state.rows as Record<string, Int32Array | undefined>;
    for (let i = 0; i < state.size; i++) {
      if (
        !isIndex(rows.a![i]!, particleCount) ||
        !isIndex(rows.b![i]!, particleCount) ||
        !isIndex(rows.c![i]!, particleCount) ||
        !isIndex(rows.d![i]!, particleCount)
      ) {
        throw new ValidationError("volumes", "particle index out of range");
      }
    }
    this.store.loadState(state);
  }

  solve(particles: ParticleColumns, h: number): void {
    const s = this.store.columns;
    const x = particles.position;
    const w = particles.inverseMass;
    const inverseH2 = 1 / (h * h);
    for (let i = 0; i < this.store.size; i++) {
      const a = s.a[i]!;
      const b = s.b[i]!;
      const c = s.c[i]!;
      const d = s.d[i]!;
      // ∇_b = (c − a) × (d − a) / 6, ∇_c = (d − a) × (b − a) / 6, ∇_d = (b − a) × (c − a) / 6.
      crossInto(x, a, c, d, 3);
      crossInto(x, a, d, b, 6);
      crossInto(x, a, b, c, 9);
      for (let axis = 0; axis < 3; axis++) {
        GRADIENT[axis] = -(GRADIENT[3 + axis]! + GRADIENT[6 + axis]! + GRADIENT[9 + axis]!);
      }
      const denominator =
        s.compliance[i]! * inverseH2 +
        w[a]! * squaredNorm(0) +
        w[b]! * squaredNorm(3) +
        w[c]! * squaredNorm(6) +
        w[d]! * squaredNorm(9);
      if (denominator === 0) continue;
      const lambda = -(tetraVolume(x, a, b, c, d) - s.restVolume[i]!) / denominator;
      move(x, a, lambda * w[a]!, 0);
      move(x, b, lambda * w[b]!, 3);
      move(x, c, lambda * w[c]!, 6);
      move(x, d, lambda * w[d]!, 9);
    }
  }

  /** Total current volume and total rest volume of the tetrahedra. */
  volumes(particles: ParticleColumns): { current: number; rest: number } {
    const s = this.store.columns;
    let current = 0;
    let rest = 0;
    for (let i = 0; i < this.store.size; i++) {
      current += tetraVolume(particles.position, s.a[i]!, s.b[i]!, s.c[i]!, s.d[i]!);
      rest += s.restVolume[i]!;
    }
    return { current, rest };
  }

  dispose(): void {
    this.store.dispose();
  }
}
