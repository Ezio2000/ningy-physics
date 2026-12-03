import { materialSchema } from "@ningy/physics-collision";
import { ValidationError } from "@ningy/physics-core";
import { type SoaColumns, SoaStore, type SoaStoreState } from "@ningy/physics-memory";

/**
 * Particle columns. `previous` holds the position at the start of the
 * current sub-step (XPBD derives velocities from it). Particles with
 * inverse mass 0 are fixed (pinned or kinematically driven).
 */
export const PARTICLE_SCHEMA = {
  position: { type: "f64", components: 3 },
  previous: { type: "f64", components: 3 },
  velocity: { type: "f64", components: 3 },
  inverseMass: "f64",
  radius: "f64",
  /**
   * Collision phase: particles sharing a non-zero phase do not collide with
   * each other (the inside of a rope or cloth); phase 0 collides with all.
   * `ParticleSystem3.allocatePhase` hands out negative phases; hand-chosen
   * ones should be positive.
   */
  phase: "i32",
  /**
   * Coulomb friction of the particle's surface, combined with a collider's
   * by the world's `material.frictionCombine` rule.
   */
  friction: "f64",
} as const;

export type ParticleColumns = SoaColumns<typeof PARTICLE_SCHEMA>;

export interface ParticleInit {
  readonly position: readonly [number, number, number];
  readonly velocity?: readonly [number, number, number];
  /** Mass in kg; `Infinity` pins the particle. */
  readonly mass: number;
  readonly radius: number;
  readonly phase?: number;
  /** Surface friction coefficient. Default: the material default (0.6). */
  readonly friction?: number;
}

/**
 * Dense particle table indexed by particle number. Particles are not
 * removed (constraints refer to their indices); pin or park unused ones.
 * Column arrays are replaced when the table grows, so kernels read
 * `columns` after any `add`.
 */
export class ParticleStore {
  private readonly store = new SoaStore(PARTICLE_SCHEMA, { initialCapacity: 256 });

  get size(): number {
    return this.store.size;
  }

  get columns(): ParticleColumns {
    return this.store.columns;
  }

  /** Adds a particle and returns its index. */
  add(init: ParticleInit): number {
    const mass = init.mass;
    if (!(mass > 0)) throw new ValidationError("mass", "expected a positive mass (Infinity pins)");
    if (!(init.radius > 0) || !Number.isFinite(init.radius)) {
      throw new ValidationError("radius", "expected a positive finite radius");
    }
    const friction = init.friction ?? materialSchema.defaults.friction;
    if (!(friction >= 0) || !Number.isFinite(friction)) {
      throw new ValidationError("friction", "expected a non-negative finite number");
    }
    for (const value of [...init.position, ...(init.velocity ?? [0, 0, 0])]) {
      if (!Number.isFinite(value)) throw new ValidationError("position", "expected finite values");
    }
    const i = this.store.push();
    const c = this.store.columns;
    c.position.set(init.position, i * 3);
    c.previous.set(init.position, i * 3);
    if (init.velocity) c.velocity.set(init.velocity, i * 3);
    c.inverseMass[i] = Number.isFinite(mass) ? 1 / mass : 0;
    c.radius[i] = init.radius;
    c.phase[i] = init.phase ?? 0;
    c.friction[i] = friction;
    return i;
  }

  /** Pins (`inverseMass = 0`) or releases a particle with the given mass. */
  setMass(index: number, mass: number): void {
    if (!(mass > 0)) throw new ValidationError("mass", "expected a positive mass (Infinity pins)");
    this.store.columns.inverseMass[this.require(index)] = Number.isFinite(mass) ? 1 / mass : 0;
  }

  /** Moves a particle (and its sub-step start) without velocity. */
  setPosition(index: number, x: number, y: number, z: number): void {
    const c = this.store.columns;
    const i = this.require(index) * 3;
    c.position[i] = c.previous[i] = x;
    c.position[i + 1] = c.previous[i + 1] = y;
    c.position[i + 2] = c.previous[i + 2] = z;
  }

  /** Copies all particles (memento). */
  saveState(): SoaStoreState {
    return this.store.saveState();
  }

  /** Replaces all particles with `state` from {@link saveState}. */
  loadState(state: SoaStoreState): void {
    this.store.loadState(state);
  }

  dispose(): void {
    this.store.dispose();
  }

  private require(index: number): number {
    if (!Number.isInteger(index) || index < 0 || index >= this.store.size) {
      throw new RangeError(`Unknown particle ${index}`);
    }
    return index;
  }
}
