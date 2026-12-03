import { withNumericGuides } from "@ningy/physics-config";
import { BackendRegistry, ComputeDispatch, computeParameters } from "@ningy/physics-compute";
import {
  HandleTable,
  SparseIndex,
  positive,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
  type Handle,
} from "@ningy/physics-core";
import { RealColumns, BufferBudget, type RealColumnOptions } from "@ningy/physics-memory";
import { checkVector, type Vector3 } from "@ningy/physics-math";
import { Configuration, numberParameter, vectorParameter, type Patch } from "@ningy/physics-config";

import { particleLifetime, lifetimeSeconds, type ParticleLifetime } from "./lifetime.js";
export const particleParameters = withNumericGuides(
  {
    lifetime: particleLifetime,
    computeBackend: computeParameters.computeBackend,
    simdMode: computeParameters.simdMode,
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
  },
  { damping: [[0, 2], [0, 12], 0.01] },
);
export type ParticleId = Handle<"particle">;
export interface ParticleOptions {
  readonly position: Vector3;
  readonly velocity?: Vector3;
  readonly mass?: number;
  readonly radius?: number;
  readonly lifetime?: ParticleLifetime;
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
export type ParticleStageLoader = (
  group: ParticleSystem3D,
  kind: string,
  state: StateValue,
) => void;
export interface ParticleStage {
  readonly resource?: { readonly name: string; readonly value: unknown };
  readonly archive?: { readonly kind: string; capture(): StateValue };
  emit?(particles: ParticleSystem3D, dt: number): void;
  /** Accumulate forces before integrating the substep. */
  forces?(particles: ParticleSystem3D, dt: number): void;
  /** Apply constraints to predicted positions and velocities. */
  project?(particles: ParticleSystem3D, dt: number): void;
  removed?(id: ParticleId): void;
}

/** Original handles survive swap removal. Numeric batch views are borrowed until a structural edit. */
export class ParticleSystem3D {
  readonly data: RealColumns<(typeof columns)[number]>;
  private readonly layout: {
    capacity: number;
    growthFactor: number;
    chunkSize: number;
    precision: import("@ningy/physics-memory").StoragePrecision;
    budgetBytes: number;
  };
  readonly index = new SparseIndex();
  readonly configuration = new Configuration(particleParameters, "system");
  private readonly compute: ComputeDispatch;
  get backends(): BackendRegistry {
    return this.compute.registry;
  }
  private readonly ids = new HandleTable<"particle">();
  private readonly removalListeners = new Set<(value: ParticleId | string) => void>();
  onRemoved(fn: (value: ParticleId | string) => void): () => void {
    this.removalListeners.add(fn);
    return () => {
      this.removalListeners.delete(fn);
    };
  }
  private stages: readonly ParticleStage[] = [];
  private phase: "idle" | "emitting" | "stepping" | "faulted" = "idle";
  constructor(
    options: Patch<typeof particleParameters> = {},
    storage: RealColumnOptions = {},
    backends?: BackendRegistry,
  ) {
    this.compute = new ComputeDispatch(backends);
    this.data = new RealColumns(columns, storage, [
      "x",
      "y",
      "z",
      "mass",
      "invMass",
      "age",
      "lifetime",
    ]);
    this.layout = {
      capacity: this.data.capacity,
      precision: this.data.precision,
      growthFactor: storage.growthFactor ?? 2,
      chunkSize: storage.chunkSize ?? 1,
      budgetBytes: storage.budget?.limit ?? Number.MAX_SAFE_INTEGER,
    };
    this.configuration.update(options);
  }
  get size(): number {
    return this.data.size;
  }
  create(o: ParticleOptions): ParticleId {
    if (this.phase !== "idle" && this.phase !== "emitting")
      throw new Error("Cannot create a particle in this stage");
    checkVector(o.position, 3, "position");
    const v = o.velocity ?? [0, 0, 0];
    checkVector(v, 3, "velocity");
    const defaults = this.configuration.resolve(),
      mass = positive(o.mass ?? defaults.mass, "particle mass"),
      radius = positive(o.radius ?? defaults.radius, "particle radius");
    const lifetime = lifetimeSeconds(o.lifetime, defaults.lifetime);
    if (o.fixed !== undefined && typeof o.fixed !== "boolean")
      throw new TypeError("Expected a boolean fixed flag");
    if (o.fixed && v.some((n) => n !== 0)) throw new RangeError("Pinned particles must be at rest");
    const im = o.fixed ? 0 : positive(1 / mass, "inverse particle mass");
    if (this.data.precision !== "float64") {
      const pos = ["x", "y", "z"] as const,
        vel = ["vx", "vy", "vz"] as const;
      for (let k = 0; k < 3; k++) {
        this.data.assertRepresentable(pos[k]!, o.position[k]!);
        this.data.assertRepresentable(vel[k]!, v[k]!);
      }
      this.data.assertRepresentable("mass", mass, true);
      if (im) this.data.assertRepresentable("invMass", im, true);
      this.data.assertRepresentable("radius", radius, true);
      if (Number.isFinite(lifetime)) this.data.assertRepresentable("lifetime", lifetime, true);
    }
    this.data.ensureAdditional();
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
  at(slot: number): ParticleId | undefined {
    return this.ids.at(slot);
  }
  snapshot(): StateValue {
    this.requireIdle();
    return {
      format: "ningy-particles",
      version: 1,
      layout: copyStateValue(this.layout),
      backend: this.compute.capture(),
      handles: copyStateValue(this.ids.snapshot()),
      keys: this.index.keys(),
      columns: this.data.captureState(),
      configuration: copyStateValue(this.configuration.snapshot()),
      stages: this.stages.map((stage) => {
        if (!stage.archive) throw new Error("Particle stage requires an archive codec");
        return { kind: stage.archive.kind, state: copyStateValue(stage.archive.capture()) };
      }),
    };
  }
  static fromSnapshot(
    input: unknown,
    loadStage?: ParticleStageLoader,
    backends?: BackendRegistry,
  ): ParticleSystem3D {
    const s = stateRecord(input);
    if (s.format !== "ningy-particles" || s.version !== 1)
      throw new TypeError("Incompatible particle snapshot");
    const layout = stateRecord(s.layout ?? {}),
      budget =
        layout.budgetBytes === undefined
          ? undefined
          : new BufferBudget(typeof layout.budgetBytes === "number" ? layout.budgetBytes : NaN);
    const p = new ParticleSystem3D({}, { ...layout, ...(budget ? { budget } : {}) }, backends);
    p.compute.load(s.backend);
    p.configuration.restore(s.configuration);
    p.ids.restore(s.handles);
    p.data.loadState(
      copyStateValue(s.columns),
      (field, v) => Number.isFinite(v) || (field === "lifetime" && v === Infinity),
    );
    if (p.ids.size !== p.size) throw new RangeError("Particle identity count mismatch");
    p.index.restoreKeys(s.keys, p.size, (k) => {
      if (!p.ids.at(k)) throw new RangeError("Dead particle in snapshot");
    });
    const f = p.data.fields;
    for (let i = 0; i < p.size; i++)
      if (
        f.mass[i]! <= 0 ||
        f.radius[i]! <= 0 ||
        (f.invMass[i] !== 0 &&
          Math.abs(f.invMass[i]! * f.mass[i]! - 1) >
            (f.mass instanceof Float32Array ? 2e-7 : 1e-12)) ||
        f.age[i]! < 0 ||
        f.lifetime[i]! <= f.age[i]!
      )
        throw new RangeError("Invalid saved particle");
    for (const raw of stateArray(s.stages)) {
      const e = stateRecord(raw);
      if (typeof e.kind !== "string" || !loadStage)
        throw new Error("A matching particle stage loader is required");
      const count = p.stages.length;
      loadStage(p, e.kind, copyStateValue(e.state));
      if (p.stages.length !== count + 1 || p.stages[count]?.archive?.kind !== e.kind)
        throw new Error("Particle stage loader did not restore " + e.kind);
    }
    return p;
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
  applyImpulse(id: ParticleId, impulse: Vector3): void {
    checkVector(impulse, 3, "particle impulse");
    const i = this.row(id),
      f = this.data.fields,
      m = f.invMass[i]!;
    f.vx[i] = f.vx[i]! + m * impulse[0];
    f.vy[i] = f.vy[i]! + m * impulse[1];
    f.vz[i] = f.vz[i]! + m * impulse[2];
  }
  applyForce(id: ParticleId, force: Vector3): void {
    checkVector(force, 3, "force");
    const i = this.row(id),
      f = this.data.fields;
    f.fx[i] = f.fx[i]! + force[0];
    f.fy[i] = f.fy[i]! + force[1];
    f.fz[i] = f.fz[i]! + force[2];
  }
  stageResource(name: string): unknown {
    return this.stages.find((s) => s.resource?.name === name)?.resource?.value;
  }
  stageName(prefix: string, requested?: string): string {
    if (requested !== undefined) {
      if (!requested || this.stages.some((s) => s.resource?.name === requested))
        throw new Error("Invalid or occupied particle stage name");
      return requested;
    }
    let i = 0;
    while (this.stages.some((s) => s.resource?.name === prefix + i)) i++;
    return prefix + i;
  }
  addStage(stage: ParticleStage): () => void {
    this.requireIdle();
    if (stage.resource) this.stageName("", stage.resource.name);
    if (this.stages.includes(stage)) throw new Error("Particle stage already attached");
    this.stages = [...this.stages, stage];
    return () => {
      this.requireIdle();
      if (!this.stages.includes(stage)) return;
      this.stages = this.stages.filter((s) => s !== stage);
      if (stage.resource) for (const fn of this.removalListeners) fn(stage.resource.name);
    };
  }
  step(dt: number): void {
    this.requireIdle();
    positive(dt, "particle step");
    const config = this.configuration.resolve(),
      backend = this.compute.resolve(config.computeBackend, config.simdMode);
    this.phase = "emitting";
    try {
      for (const stage of this.stages) stage.emit?.(this, dt);
      this.phase = "stepping";
      const f = this.data.fields;
      for (const stage of this.stages) stage.forces?.(this, dt);
      const drag = Math.exp(-config.damping * dt),
        [gx, gy, gz] = config.gravity;
      for (let i = 0; i < this.size; i++) {
        const im = f.invMass[i]!;
        if (im !== 0) {
          f.vx[i] = (f.vx[i]! + dt * (gx + im * f.fx[i]!)) * drag;
          f.vy[i] = (f.vy[i]! + dt * (gy + im * f.fy[i]!)) * drag;
          f.vz[i] = (f.vz[i]! + dt * (gz + im * f.fz[i]!)) * drag;
        }
        f.fx[i] = 0;
        f.fy[i] = 0;
        f.fz[i] = 0;
        f.age[i] = f.age[i]! + dt;
      }
      backend.advance(f, this.size, dt, f.invMass);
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
    for (const fn of this.removalListeners) fn(id);
  }
  private requireIdle(): void {
    if (this.phase !== "idle") throw new Error("Particle system is " + this.phase);
  }
}
