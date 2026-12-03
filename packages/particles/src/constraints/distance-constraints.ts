import { ValidationError, StrictMath } from "@ningy/physics-core";
import { SoaStore, type SoaStoreState } from "@ningy/physics-memory";
import type { ParticleColumns } from "../particle-store.js";

const SCHEMA = {
  a: "i32",
  b: "i32",
  rest: "f64",
  /** Compliance α = 1/k (m/N); 0 is rigid. */
  compliance: "f64",
  /** Unilateral: only resists stretching (rope / tether). */
  isTether: "u8",
} as const;

/**
 * Distance constraints C = |xa − xb| − rest (XPBD). Rows are solved in
 * order (Gauss–Seidel); the solver uses one iteration per sub-step, so the
 * Lagrange multiplier needs no accumulation across iterations.
 */
function isIndex(value: number | undefined, count: number): boolean {
  return value !== undefined && Number.isInteger(value) && value >= 0 && value < count;
}

export class DistanceConstraints {
  private readonly store = new SoaStore(SCHEMA, { initialCapacity: 256 });

  get size(): number {
    return this.store.size;
  }

  /** Adds a constraint; `rest` defaults to the current particle distance. */
  add(
    particles: ParticleColumns,
    a: number,
    b: number,
    compliance = 0,
    rest?: number,
    isTether = false,
  ): number {
    if (a === b) throw new ValidationError("b", "a distance constraint needs two particles");
    if (!(compliance >= 0))
      throw new ValidationError("compliance", "expected a non-negative number");
    const p = particles.position;
    const length =
      rest ??
      StrictMath.hypot(
        p[a * 3]! - p[b * 3]!,
        p[a * 3 + 1]! - p[b * 3 + 1]!,
        p[a * 3 + 2]! - p[b * 3 + 2]!,
      );
    if (!(length >= 0) || !Number.isFinite(length))
      throw new ValidationError("rest", "expected a finite length");
    const i = this.store.push();
    const c = this.store.columns;
    c.a[i] = a;
    c.b[i] = b;
    c.rest[i] = length;
    c.compliance[i] = compliance;
    c.isTether[i] = isTether ? 1 : 0;
    return i;
  }

  /** One XPBD sweep with sub-step `h`. */
  /** Copies the constraints (memento). */
  saveState(): SoaStoreState {
    return this.store.saveState();
  }

  /** Replaces the constraints; every particle index must be below `particleCount`. */
  loadState(state: SoaStoreState, particleCount: number): void {
    const rows = state.rows as Record<string, Int32Array | undefined>;
    for (let i = 0; i < state.size; i++) {
      if (!isIndex(rows.a![i]!, particleCount) || !isIndex(rows.b![i]!, particleCount)) {
        throw new ValidationError("distances", "particle index out of range");
      }
    }
    this.store.loadState(state);
  }

  solve(particles: ParticleColumns, h: number): void {
    const c = this.store.columns;
    const x = particles.position;
    const w = particles.inverseMass;
    const inverseH2 = 1 / (h * h);
    for (let i = 0; i < this.store.size; i++) {
      const a = c.a[i]!;
      const b = c.b[i]!;
      const wa = w[a]!;
      const wb = w[b]!;
      const wSum = wa + wb;
      if (wSum === 0) continue;
      const dx = x[a * 3]! - x[b * 3]!;
      const dy = x[a * 3 + 1]! - x[b * 3 + 1]!;
      const dz = x[a * 3 + 2]! - x[b * 3 + 2]!;
      const length = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (length < 1e-12) continue;
      const C = length - c.rest[i]!;
      if (C < 0 && c.isTether[i] === 1) continue;
      // Δλ = −C / (w_a + w_b + α/h²) (single iteration, λ starts at 0).
      const lambda = -C / (wSum + c.compliance[i]! * inverseH2);
      const s = lambda / length;
      x[a * 3] = x[a * 3]! + wa * s * dx;
      x[a * 3 + 1] = x[a * 3 + 1]! + wa * s * dy;
      x[a * 3 + 2] = x[a * 3 + 2]! + wa * s * dz;
      x[b * 3] = x[b * 3]! - wb * s * dx;
      x[b * 3 + 1] = x[b * 3 + 1]! - wb * s * dy;
      x[b * 3 + 2] = x[b * 3 + 2]! - wb * s * dz;
    }
  }

  /** Largest relative stretch |l − rest| / rest over the constraints (rest > 0). */
  maxStrain(particles: ParticleColumns): number {
    const c = this.store.columns;
    const x = particles.position;
    let max = 0;
    for (let i = 0; i < this.store.size; i++) {
      const a = c.a[i]!;
      const b = c.b[i]!;
      const rest = c.rest[i]!;
      if (rest === 0) continue;
      const length = StrictMath.hypot(
        x[a * 3]! - x[b * 3]!,
        x[a * 3 + 1]! - x[b * 3 + 1]!,
        x[a * 3 + 2]! - x[b * 3 + 2]!,
      );
      max = Math.max(max, Math.abs(length - rest) / rest);
    }
    return max;
  }

  dispose(): void {
    this.store.dispose();
  }
}
