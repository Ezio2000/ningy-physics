import { HandleTable, SparseIndex, positive, type Handle } from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import { checkVector, type Vector3 } from "@ningy/physics-math";
import { Configuration, numberParameter, vectorParameter, type Patch } from "@ningy/physics-config";

export const particleParameters = {
  gravity: vectorParameter<Vector3>([0, -9.81, 0], {
    description: "Particle gravity",
    unit: "m/s²",
  }),
  damping: numberParameter(0, 0, Number.MAX_VALUE, { description: "Particle drag", unit: "1/s" }),
  mass: numberParameter(1, Number.MIN_VALUE, Number.MAX_VALUE, {
    description: "New particle mass",
    unit: "kg",
  }),
  radius: numberParameter(0.05, Number.MIN_VALUE, Number.MAX_VALUE, {
    description: "New particle radius",
    unit: "m",
  }),
};
export type ParticleId = Handle<"particle">;
export interface ParticleOptions {
  readonly position: Vector3;
  readonly velocity?: Vector3;
  readonly mass?: number;
  readonly radius?: number;
  readonly lifetime?: number;
  readonly fixed?: boolean;
}
const columns = [
  "x",
  "y",
  "z",
  "vx",
  "vy",
  "vz",
  "fx",
  "fy",
  "fz",
  "mass",
  "invMass",
  "radius",
  "age",
  "lifetime",
] as const;
export interface ParticleStage {
  /** Accumulate forces before integrating the substep. */
  forces?(particles: ParticleSystem3D, dt: number): void;
  /** Apply constraints to predicted positions and velocities. */
  project?(particles: ParticleSystem3D, dt: number): void;
  removed?(id: ParticleId): void;
}

/** Original handles survive swap removal. Numeric batch views are borrowed until a structural edit. */
export class ParticleSystem3D {
  readonly data = new Float64Columns(columns);
  readonly index = new SparseIndex();
  readonly configuration = new Configuration(particleParameters, "system");
  private readonly ids = new HandleTable<"particle">();
  private stages: readonly ParticleStage[] = [];
  private phase: "idle" | "stepping" | "faulted" = "idle";
  constructor(options: Patch<typeof particleParameters> = {}) {
    this.configuration.update(options);
  }
  get size(): number {
    return this.data.size;
  }
  create(o: ParticleOptions): ParticleId {
    this.requireIdle();
    checkVector(o.position, 3, "position");
    const v = o.velocity ?? [0, 0, 0];
    checkVector(v, 3, "velocity");
    const defaults = this.configuration.resolve(),
      mass = positive(o.mass ?? defaults.mass, "particle mass"),
      radius = positive(o.radius ?? defaults.radius, "particle radius");
    const lifetime =
      o.lifetime === undefined ? Infinity : positive(o.lifetime, "particle lifetime");
    if (o.fixed !== undefined && typeof o.fixed !== "boolean")
      throw new TypeError("Expected a boolean fixed flag");
    if (o.fixed && v.some((n) => n !== 0)) throw new RangeError("Pinned particles must be at rest");
    const im = o.fixed ? 0 : positive(1 / mass, "inverse particle mass");
    const id = this.ids.allocate(),
      i = this.index.add(id.index);
    this.data.append();
    const f = this.data.fields;
    [f.x[i], f.y[i], f.z[i]] = o.position;
    [f.vx[i], f.vy[i], f.vz[i]] = v;
    f.mass[i] = mass;
    f.invMass[i] = im;
    f.radius[i] = radius;
    f.lifetime[i] = lifetime;
    return id;
  }
  has(id: ParticleId): boolean {
    return this.ids.has(id);
  }
  row(id: ParticleId): number {
    return this.index.rowOf(this.ids.require(id));
  }
  state(id: ParticleId): { position: Vector3; velocity: Vector3; age: number } {
    const i = this.row(id),
      f = this.data.fields;
    return {
      position: [f.x[i]!, f.y[i]!, f.z[i]!],
      velocity: [f.vx[i]!, f.vy[i]!, f.vz[i]!],
      age: f.age[i]!,
    };
  }
  destroy(id: ParticleId): void {
    this.requireIdle();
    this.erase(id);
  }
  applyForce(id: ParticleId, force: Vector3): void {
    checkVector(force, 3, "force");
    const i = this.row(id),
      f = this.data.fields;
    f.fx[i] = f.fx[i]! + force[0];
    f.fy[i] = f.fy[i]! + force[1];
    f.fz[i] = f.fz[i]! + force[2];
  }
  addStage(stage: ParticleStage): () => void {
    this.requireIdle();
    if (this.stages.includes(stage)) throw new Error("Particle stage already attached");
    this.stages = [...this.stages, stage];
    return () => {
      this.requireIdle();
      this.stages = this.stages.filter((s) => s !== stage);
    };
  }
  step(dt: number): void {
    this.requireIdle();
    positive(dt, "particle step");
    this.phase = "stepping";
    try {
      const config = this.configuration.resolve(),
        f = this.data.fields;
      for (const stage of this.stages) stage.forces?.(this, dt);
      const drag = Math.exp(-config.damping * dt),
        [gx, gy, gz] = config.gravity;
      for (let i = 0; i < this.size; i++) {
        const im = f.invMass[i]!;
        if (im !== 0) {
          f.vx[i] = (f.vx[i]! + dt * (gx + im * f.fx[i]!)) * drag;
          f.vy[i] = (f.vy[i]! + dt * (gy + im * f.fy[i]!)) * drag;
          f.vz[i] = (f.vz[i]! + dt * (gz + im * f.fz[i]!)) * drag;
          f.x[i] = f.x[i]! + dt * f.vx[i]!;
          f.y[i] = f.y[i]! + dt * f.vy[i]!;
          f.z[i] = f.z[i]! + dt * f.vz[i]!;
        }
        f.fx[i] = 0;
        f.fy[i] = 0;
        f.fz[i] = 0;
        f.age[i] = f.age[i]! + dt;
      }
      for (const stage of this.stages) stage.project?.(this, dt);
      for (let i = this.size - 1; i >= 0; i--)
        if (f.age[i]! >= f.lifetime[i]!) this.erase(this.ids.at(this.index.keyAt(i))!);
      this.phase = "idle";
    } catch (error) {
      this.phase = "faulted";
      throw error;
    }
  }
  private erase(id: ParticleId): void {
    const key = this.ids.require(id);
    this.data.remove(this.index.remove(key));
    this.ids.release(id);
    for (const stage of this.stages) stage.removed?.(id);
  }
  private requireIdle(): void {
    if (this.phase !== "idle") throw new Error("Particle system is " + this.phase);
  }
}
