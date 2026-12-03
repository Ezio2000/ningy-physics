import {
  HandleTable,
  SparseIndex,
  positive,
  copyStateValue,
  stateRecord,
  stateArray,
  type Handle,
  type StateValue,
} from "@ningy/physics-core";
import { RealColumns, BufferBudget, type RealColumnOptions } from "@ningy/physics-memory";
import { checkVector, type Vector2 } from "@ningy/physics-math";
import { Configuration, vectorParameter, type Patch } from "@ningy/physics-config";
import { ComputeDispatch, type BackendRegistry } from "@ningy/physics-compute";
import { lifetimeSeconds, type ParticleLifetime } from "./lifetime.js";
import { particleParameters } from "./particle-system.js";
export const planarParticleParameters = {
  ...particleParameters,
  gravity: vectorParameter<Vector2>([0, -9.81], {
    description: "Planar particle gravity",
    unit: "m/s²",
  }),
};
const columns = [
  "x",
  "y",
  "vx",
  "vy",
  "fx",
  "fy",
  "mass",
  "invMass",
  "radius",
  "age",
  "lifetime",
] as const;
export type PlanarParticleId = Handle<"planar-particle">;
export interface PlanarParticleOptions {
  readonly position: Vector2;
  readonly velocity?: Vector2;
  readonly mass?: number;
  readonly radius?: number;
  readonly lifetime?: ParticleLifetime;
  readonly fixed?: boolean;
}
export interface PlanarStage {
  readonly kind: string;
  capture(): StateValue;
  emit?(h: number): void;
  forces?(h: number): void;
  project?(h: number): void;
  removed?(id: PlanarParticleId): void;
}
export type PlanarStageLoader = (p: ParticleSystem2D, kind: string, state: StateValue) => void;
/** Point masses in the XY plane. Positions and velocities have exactly two independent component fields. */
export class ParticleSystem2D {
  readonly data: RealColumns<(typeof columns)[number]>;
  readonly index = new SparseIndex();
  readonly configuration = new Configuration(planarParticleParameters, "system");
  readonly compute: ComputeDispatch;
  private ids = new HandleTable<"planar-particle">();
  private stages: PlanarStage[] = [];
  private phase: "idle" | "emit" | "step" | "faulted" = "idle";
  private readonly layout: StateValue;
  constructor(
    options: Patch<typeof planarParticleParameters> = {},
    storage: RealColumnOptions = {},
    backends?: BackendRegistry,
  ) {
    this.configuration.update(options);
    this.data = new RealColumns(columns, storage, ["x", "y", "mass", "invMass", "age", "lifetime"]);
    this.compute = new ComputeDispatch(backends);
    this.layout = {
      precision: this.data.precision,
      capacity: this.data.capacity,
      growthFactor: storage.growthFactor ?? 2,
      chunkSize: storage.chunkSize ?? 1,
      budgetBytes: storage.budget?.limit ?? Number.MAX_SAFE_INTEGER,
    };
  }
  get size(): number {
    return this.data.size;
  }
  at(index: number): PlanarParticleId | undefined {
    return this.ids.at(index);
  }
  row(id: PlanarParticleId): number {
    return this.index.rowOf(this.ids.require(id));
  }
  create(o: PlanarParticleOptions): PlanarParticleId {
    if (this.phase !== "idle" && this.phase !== "emit")
      throw new Error("Planar particles are " + this.phase);
    const v = o.velocity ?? [0, 0];
    checkVector(o.position, 2, "position");
    checkVector(v, 2, "velocity");
    const settings = this.configuration.resolve(),
      m = positive(o.mass ?? settings.mass, "mass"),
      r = positive(o.radius ?? settings.radius, "radius"),
      im = o.fixed ? 0 : positive(1 / m, "inverse mass"),
      life = lifetimeSeconds(o.lifetime, settings.lifetime);
    if (
      (o.fixed !== undefined && typeof o.fixed !== "boolean") ||
      (o.fixed && v.some((x) => x !== 0))
    )
      throw new RangeError("Invalid fixed particle");
    if (this.data.precision !== "float64") {
      for (const [j, k] of (["x", "y"] as const).entries())
        this.data.assertRepresentable(k, o.position[j]!);
      this.data.assertRepresentable("vx", v[0]);
      this.data.assertRepresentable("vy", v[1]);
      this.data.assertRepresentable("mass", m, true);
      if (im) this.data.assertRepresentable("invMass", im, true);
      this.data.assertRepresentable("radius", r, true);
      if (Number.isFinite(life)) this.data.assertRepresentable("lifetime", life, true);
    }
    this.data.ensureAdditional();
    const id = this.ids.allocate(),
      i = this.index.add(id.index);
    this.data.append();
    const f = this.data.fields;
    [f.x[i], f.y[i]] = o.position;
    [f.vx[i], f.vy[i]] = v;
    f.mass[i] = m;
    f.invMass[i] = im;
    f.radius[i] = r;
    f.lifetime[i] = life;
    return id;
  }
  state(id: PlanarParticleId) {
    const i = this.row(id),
      f = this.data.fields;
    return {
      position: [f.x[i]!, f.y[i]!] as Vector2,
      velocity: [f.vx[i]!, f.vy[i]!] as Vector2,
      age: f.age[i]!,
    };
  }
  applyForce(id: PlanarParticleId, force: Vector2): void {
    checkVector(force, 2, "particle force");
    const i = this.row(id),
      f = this.data.fields;
    f.fx[i] = f.fx[i]! + force[0];
    f.fy[i] = f.fy[i]! + force[1];
  }
  remove(id: PlanarParticleId): void {
    this.idle();
    this.erase(id);
  }
  private erase(id: PlanarParticleId): void {
    const key = this.ids.require(id);
    this.data.remove(this.index.remove(key));
    this.ids.release(id);
    for (const s of this.stages) s.removed?.(id);
  }
  addStage(s: PlanarStage): () => void {
    this.idle();
    if (!s.kind || this.stages.includes(s)) throw new Error("Invalid planar stage");
    this.stages.push(s);
    return () => {
      this.idle();
      const i = this.stages.indexOf(s);
      if (i >= 0) this.stages.splice(i, 1);
    };
  }
  stagesOf(kind: string): readonly PlanarStage[] {
    return this.stages.filter((stage) => stage.kind === kind);
  }
  step(h: number): void {
    this.idle();
    positive(h, "particle step");
    const cfg = this.configuration.resolve(),
      backend = this.compute.resolve(cfg.computeBackend, cfg.simdMode);
    try {
      this.phase = "emit";
      for (const s of this.stages) s.emit?.(h);
      this.phase = "step";
      for (const s of this.stages) s.forces?.(h);
      const f = this.data.fields,
        drag = Math.exp(-cfg.damping * h);
      for (let i = 0; i < this.size; i++) {
        const im = f.invMass[i]!;
        if (im) {
          f.vx[i] = (f.vx[i]! + h * (cfg.gravity[0] + im * f.fx[i]!)) * drag;
          f.vy[i] = (f.vy[i]! + h * (cfg.gravity[1] + im * f.fy[i]!)) * drag;
        }
        f.fx[i] = f.fy[i] = 0;
        f.age[i] = f.age[i]! + h;
      }
      backend.advance(f, this.size, h, f.invMass);
      for (const s of this.stages) s.project?.(h);
      for (let i = this.size - 1; i >= 0; i--)
        if (f.age[i]! >= f.lifetime[i]!) this.erase(this.ids.at(this.index.keyAt(i))!);
      this.phase = "idle";
    } catch (e) {
      this.phase = "faulted";
      throw e;
    }
  }
  snapshot(): StateValue {
    this.idle();
    return copyStateValue({
      kind: "planar-particles",
      version: 1,
      layout: this.layout,
      backend: this.compute.capture(),
      config: this.configuration.snapshot(),
      ids: this.ids.snapshot(),
      keys: this.index.keys(),
      columns: this.data.captureState(),
      stages: this.stages.map((s) => ({ kind: s.kind, state: s.capture() })),
    });
  }
  static fromSnapshot(
    raw: unknown,
    load?: PlanarStageLoader,
    backends?: BackendRegistry,
  ): ParticleSystem2D {
    const s = stateRecord(raw);
    if (s.kind !== "planar-particles" || s.version !== 1)
      throw new RangeError("Invalid planar particle archive");
    const layout = stateRecord(s.layout);
    if (typeof layout.budgetBytes !== "number") throw new RangeError("Invalid buffer budget");
    const p = new ParticleSystem2D(
      {},
      { ...layout, budget: new BufferBudget(layout.budgetBytes) },
      backends,
    );
    p.configuration.restore(s.config);
    p.compute.load(s.backend);
    p.ids.restore(s.ids);
    p.data.loadState(
      copyStateValue(s.columns),
      (k, v) => Number.isFinite(v) || (k === "lifetime" && v === Infinity),
    );
    if (p.size !== p.ids.size) throw new Error("Inconsistent planar identity count");
    p.index.restoreKeys(s.keys, p.size, (k) => {
      if (!p.ids.at(k)) throw new RangeError("Expired planar particle");
    });
    const f = p.data.fields;
    for (let i = 0; i < p.size; i++)
      if (
        !(
          f.radius[i]! > 0 &&
          f.mass[i]! > 0 &&
          f.invMass[i]! >= 0 &&
          f.age[i]! >= 0 &&
          f.lifetime[i]! > f.age[i]!
        ) ||
        (f.invMass[i] && Math.abs(f.mass[i]! * f.invMass[i]! - 1) > 2e-7)
      )
        throw new RangeError("Invalid planar particle state");
    for (const row of stateArray(s.stages)) {
      const e = stateRecord(row),
        count = p.stages.length;
      if (!load || typeof e.kind !== "string") throw new Error("Missing planar stage loader");
      load(p, e.kind, copyStateValue(e.state));
      if (p.stages.length !== count + 1 || p.stages[count]!.kind !== e.kind)
        throw new Error("Planar stage restore mismatch");
    }
    return p;
  }
  private idle(): void {
    if (this.phase !== "idle") throw new Error("Planar particles are " + this.phase);
  }
}
