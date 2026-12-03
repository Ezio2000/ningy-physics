import { MassLayers, massKeys, extractMass, type MassTuning } from "./mass-layers.js";
export type { MassTuning } from "./mass-layers.js";
import { UnitSystem } from "@ningy/physics-config";
import type { RealArray } from "@ningy/physics-core";
import {
  ForceFields,
  ForceFieldRegistry,
  RigidTrajectory,
  type MotionIntegrator,
} from "@ningy/physics-dynamics";
import { BodyGroups } from "./body-groups.js";
import { bodyParameters } from "@ningy/physics-dynamics";
import { WorldStorage } from "./storage.js";
import { WorldEvents, type WorldEventStream } from "./events.js";
import { SimulationPipeline, StageTimer, type StageSystem, type Stage } from "./pipeline.js";
import { Vector3, rotateVector, Transform3D, checkVector } from "@ningy/physics-math";
import {
  ComputeDispatch,
  type PositionBackend,
  WorkerPool,
  type WorkerFactory,
  BackendRegistry,
  type ConstraintSchedule,
} from "@ningy/physics-compute";
import {
  decodeRuntime,
  type RigidWorldSnapshot,
  type PhysicsExtension,
  type SavedExtension,
  type StateParticipant,
} from "./snapshot.js";
import {
  IslandGraph,
  sleepParameters,
  type IslandSettings,
  type IslandPatch,
  type IslandMotion,
} from "./islands.js";
import { sampleContactArms, type ContactPose } from "@ningy/physics-constraints";
import {
  stateArray,
  copyStateValue,
  nonnegative,
  HandleTable,
  stateRecord,
  type SparseIndex,
} from "@ningy/physics-core";
import { World, type EntityId, type ComponentStorage } from "@ningy/physics-ecs";
import {
  MotionQualities,
  type BodyMotionQuality,
  LinearSweep,
  PhysicsMaterial,
  type MaterialPatch,
  type ColliderOptions,
  type MaterialSettings,
  type SweepMotion,
  type ColliderStore,
  type ContactGeometry,
  type RayHit,
} from "@ningy/physics-collision";
import { STATIC, KINEMATIC, type BodyType, type BodyParameters } from "@ningy/physics-dynamics";
import {
  ContactBatch,
  DistanceConstraints,
  ConstraintRegistry,
  CustomConstraints,
  type CustomConstraintOptions,
  FrameConstraints,
  type FrameJointOptions,
  type FrameJointTuning,
  type JointHandle,
  type DistanceParameters,
} from "@ningy/physics-constraints";
import {
  type RigidRowSolver,
  solveDistances,
  solveDistancesAsync,
  type SolverSettings,
} from "@ningy/physics-solver";
import {
  WorldConfiguration,
  type WorldOptions,
  type SystemParameters,
  type WorldSettings,
} from "./world-config.js";

declare const bodyKind: unique symbol;
export type BodyId = EntityId & { readonly [bodyKind]: true };
export type JointId = JointHandle;
export type JointOptions<V extends readonly number[]> = FrameJointOptions<V> & {
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
};
export interface DistanceJointOptions extends DistanceParameters {
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
}
export type { Stage } from "./pipeline.js";
export interface AdvanceResult {
  readonly steps: number;
  readonly alpha: number;
  readonly droppedTime: number;
}
export interface WorldRayHit {
  readonly body: BodyId;
  readonly distance: number;
}
export interface WorldContact<V> {
  readonly a: BodyId;
  readonly b: BodyId;
  readonly normal: V;
  readonly pointA: V;
  readonly pointB: V;
  readonly feature: number;
  readonly subshapeA: number;
  readonly subshapeB: number;
  readonly penetrationBeforeProjection: number;
  readonly penetration: number;
  readonly normalImpulse: number;
  readonly sensor: boolean;
}

type TickWork =
  { kind: "motion"; dt: number } | { kind: "distance"; dt: number; iterations: number };
interface RigidStore<V, State, Inertia, Spin> extends ComponentStorage {
  readonly data: {
    readonly statistics: {
      rows: number;
      capacity: number;
      usedBytes: number;
      reservedBytes: number;
      allocations: number;
      allocatedBytes: number;
    };
    readonly fields: IslandMotion &
      SweepMotion &
      ContactPose & {
        readonly x: RealArray;
        readonly y: RealArray;
        readonly z?: RealArray;
        readonly gravityFactor: RealArray;
        readonly linearDamping: RealArray;
        readonly fx: RealArray;
        readonly fy: RealArray;
        readonly fz?: RealArray;
        readonly motion: RealArray;
      };
  };
  readonly index: SparseIndex;
  row(key: number): number;
  predictOrientation(row: number, time: number, out: Float64Array): void;
  angularSweepBound(row: number, dt: number): number;
  localInertia(row: number): Inertia;
  inverseInertia(row: number): Inertia;
  angularMomentum(row: number): Spin;
  applyTorque(row: number, torque: Spin): void;
  applyAngularImpulse(row: number, impulse: Spin): void;
  state(row: number): State;
  enforceMotion(): void;
  parametersAt(row: number): Record<keyof BodyParameters, number>;
  validateParameters(patch: BodyParameters): void;
  configure(row: number, patch: BodyParameters): void;
  integrateVelocities(dt: number, gravity: V): void;
  integrateAngularVelocities(dt: number): void;
  integratePositions(dt: number, backend: PositionBackend): void;
  integrateOrientations(dt: number): void;
  clearForces(): void;
  applyForce(row: number, force: V, offset?: V): void;
  applyImpulse(row: number, impulse: V, offset?: V): void;
}
interface QueryColliders<V> extends ColliderStore {
  raycast(origin: V, direction: V, maxDistance?: number, mask?: number): RayHit | undefined;
}

/** Shared clock and lifecycle. Dimensional storage and numerical kernels are supplied by each concrete world. */
export abstract class PhysicsWorld<
  V extends readonly number[],
  Definition extends BodyParameters &
    MassTuning<V, Inertia> & {
      readonly shape?: unknown;
      readonly motionQuality?: BodyMotionQuality;
      readonly group?: string;
    },
  State,
  Inertia,
  Spin,
  ConcreteWorld = unknown,
> {
  readonly configuration: WorldConfiguration<V>;
  readonly forceFields: ForceFields<V>;
  private readonly trajectory: RigidTrajectory<V>;
  private restoringFields = false;
  private readonly retirements = new Set<PhysicsExtension>();
  private readonly extensions = new Map<string, PhysicsExtension>();
  private readonly extensionInstallers = new Map<
    string,
    (target: ConcreteWorld, entry: SavedExtension) => void
  >();
  private readonly disconnect = new Map<string, () => void>();
  private opaqueStages = 0;
  protected readonly contacts: ContactBatch;
  private readonly jointHandles = new HandleTable<"joint">();
  private readonly joints: DistanceConstraints<"joint">;
  private readonly frames: FrameConstraints;
  readonly constraintTypes: ConstraintRegistry;
  private readonly customConstraints: CustomConstraints;
  protected abstract readonly rowSolver: RigidRowSolver;
  protected abstract readonly rowContacts: import("@ningy/physics-solver").ContactRowSolver;
  protected abstract readonly bodies: RigidStore<V, State, Inertia, Spin>;
  protected abstract readonly colliders: QueryColliders<V>;
  private readonly schedule = new SimulationPipeline();
  private timer: StageTimer | undefined;
  private eventQueue: WorldEvents | undefined;
  get events(): WorldEventStream {
    return (this.eventQueue ??= new WorldEvents());
  }
  startProfiling(
    clock: () => number,
    report?: (sample: import("./pipeline.js").StepTimings) => void,
  ): StageTimer {
    this.requireIdle();
    return (this.timer = new StageTimer(clock, report));
  }
  stopProfiling(): void {
    this.requireIdle();
    this.timer = undefined;
  }
  get stepTimings() {
    return this.timer?.latest;
  }
  stageSequence(): readonly string[] {
    return this.schedule.sequence();
  }
  registerStage(system: StageSystem): () => void {
    return this.addExtension({
      name: system.name,
      stage: system.stage,
      ...(system.before ? { before: system.before } : {}),
      ...(system.after ? { after: system.after } : {}),
      step: (dt) => system.step(dt),
      kind: "stage",
      capture: () => null,
      restore: (s) => {
        if (s !== null) throw new Error("Unexpected stateless stage state");
      },
    });
  }
  getJointIds(): JointId[] {
    return [
      ...this.joints.slotsInUse(),
      ...this.frames.slotsInUse(),
      ...this.customConstraints.slotsInUse(),
    ].map((key) => this.jointHandles.at(key)!);
  }
  private readonly kineticEnergyAt = (i: number) => {
    const f = this.bodies.data.fields,
      v2 = f.vx[i]! ** 2 + f.vy[i]! ** 2 + (f.vz?.[i] ?? 0) ** 2,
      l = this.bodies.angularMomentum(i);
    const rot =
      typeof l === "number"
        ? l * (f.omega?.[i] ?? 0)
        : Vector3.dot(l as unknown as Vector3, [f.wx?.[i] ?? 0, f.wy?.[i] ?? 0, f.wz?.[i] ?? 0]);
    return 0.5 * (v2 / f.invMass[i]! + rot);
  };
  private readonly eventBody = (key: number) => this.entities.entityAt(key) as BodyId;
  private phase: "idle" | "commands" | "stepping" | "worker" | "faulted" = "idle";
  private accumulator = 0;
  private elapsed = 0;
  private ticks = 0;
  private previousDt = 0;
  private readonly compute: ComputeDispatch;
  private readonly ownedPools = new WeakSet<WorkerPool>();
  get backends(): BackendRegistry {
    return this.compute.registry;
  }
  private unitCache: UnitSystem | undefined;
  get units(): UnitSystem {
    const s = this.effectiveSettings,
      u = this.unitCache;
    if (!u || s.lengthScale !== u.length || s.massScale !== u.mass || s.timeUnitScale !== u.time)
      this.unitCache = new UnitSystem(s.lengthScale, s.massScale, s.timeUnitScale);
    return this.unitCache!;
  }
  advanceHostTime(hostTime: number): AdvanceResult {
    return this.advance(hostTime * this.units.time);
  }
  getOutsideBounds(): BodyId[] {
    const bounds = this.effectiveSettings.worldBounds;
    if (!bounds) return [];
    const f = this.bodies.data.fields,
      ids: BodyId[] = [];
    for (let i = 0; i < this.bodyCount; i++)
      if (
        f.x[i]! < bounds.min[0]! ||
        f.x[i]! > bounds.max[0]! ||
        f.y[i]! < bounds.min[1]! ||
        f.y[i]! > bounds.max[1]! ||
        (f.z && (f.z[i]! < bounds.min[2]! || f.z[i]! > bounds.max[2]!))
      )
        ids.push(this.bodyAt(this.bodies.index.keyAt(i)));
    return ids;
  }
  private confineCenters(bounds: import("./environment.js").WorldBounds<V>): void {
    const f = this.bodies.data.fields,
      positions = [f.x, f.y, f.z],
      velocities = [f.vx, f.vy, f.vz];
    for (let k = 0; k < this.dimension; k++) {
      const p = positions[k]!,
        v = velocities[k]!,
        lo = bounds.min[k]!,
        hi = bounds.max[k]!;
      for (let i = 0; i < this.bodyCount; i++) {
        if (!f.invMass[i]) continue;
        if (p[i]! < lo) {
          p[i] = lo;
          v[i] = Math.max(0, v[i]!);
        } else if (p[i]! > hi) {
          p[i] = hi;
          v[i] = Math.min(0, v[i]!);
        }
      }
    }
  }
  get frequency(): number {
    return 1 / this.effectiveSettings.timeStep;
  }
  createWorkerPool(factory: WorkerFactory): WorkerPool {
    const s = this.effectiveSettings,
      pool = new WorkerPool(factory, {
        workerCount: s.workerCount,
        batchSize: s.batchSize,
        parallelThreshold: s.parallelThreshold,
      });
    this.ownedPools.add(pool);
    return pool;
  }
  private readonly islands = new IslandGraph();
  private topologyDirty = true;
  private queryDirty = true;
  protected invalidateQueries(): void {
    this.queryDirty = true;
  }
  protected syncQueries(): void {
    if (this.queryDirty) this.sync();
  }
  get queryStatistics() {
    const t = this.colliders.sceneIndex;
    return { candidates: t.lastCandidates, rebuilds: t.rebuilds, refits: t.refits };
  }
  private previousSettings: WorldSettings<V> | undefined;
  private rebuildIslands(): void {
    this.islands.rebuild(
      this.bodies.index,
      this.bodies.data.fields,
      this.contacts,
      this.joints,
      this.frames,
      this.customConstraints,
    );
    this.islands.resolve(this.effectiveSettings);
    this.topologyDirty = false;
  }
  private ensureIslands(): void {
    if (this.topologyDirty) this.rebuildIslands();
  }
  private islandSettings(key: number): IslandSettings {
    const base = this.effectiveSettings;
    if (!this.islands.hasOverrides) return base;
    this.ensureIslands();
    this.islands.resolve(base);
    return this.islands.settings(key, base);
  }
  private islandAnchor(body: BodyId): number {
    const row = this.row(body);
    if (!this.bodies.data.fields.invMass[row])
      throw new RangeError("Island anchor must be dynamic");
    return body.index;
  }
  /** Bind an override to the island containing this dynamic body, including after a split or merge. */
  configureIsland(anchor: BodyId, patch: IslandPatch): void {
    this.setIslandPolicy(anchor, patch, false);
  }
  replaceIslandParameters(anchor: BodyId, patch: IslandPatch): void {
    this.setIslandPolicy(anchor, patch, true);
  }
  private setIslandPolicy(anchor: BodyId, patch: IslandPatch, replace: boolean): void {
    this.requireWritable();
    const k = this.islandAnchor(anchor);
    this.islands.configure(k, patch, replace);
    this.ensureIslands();
    this.islands.resolve(this.effectiveSettings);
    this.islands.wake(k, this.bodies.index, this.bodies.data.fields);
  }
  islandOverrides(anchor: BodyId): IslandPatch {
    return this.islands.overrides(this.islandAnchor(anchor));
  }
  resetIslandParameters(anchor: BodyId, ...fields: (keyof IslandPatch)[]): void {
    const local = fields.length ? this.islandOverrides(anchor) : {};
    for (const name of fields) delete local[name];
    this.replaceIslandParameters(anchor, local);
  }
  getIslandParameters(body: BodyId): IslandSettings {
    const s = this.islandSettings(this.islandAnchor(body));
    return Object.fromEntries(
      Object.keys(sleepParameters).map((k) => [k, s[k as keyof IslandSettings]]),
    ) as IslandSettings;
  }
  protected wakeKey(key: number): void {
    const i = this.bodies.index.rowOf(key),
      f = this.bodies.data.fields;
    if (i < 0 || !f.invMass[i] || (!f.sleeping[i] && !f.quietTime[i])) return;
    if (this.islandSettings(key).wakePropagationMode === "body") {
      f.sleeping[i] = 0;
      f.quietTime[i] = 0;
      return;
    }
    this.ensureIslands();
    this.islands.wake(key, this.bodies.index, f);
  }
  wakeBody(id: BodyId): void {
    this.requireWritable();
    this.wakeKey(this.entities.require(id));
  }
  isBodySleeping(id: BodyId): boolean {
    return !!this.bodies.data.fields.sleeping[this.row(id)];
  }
  get sleepingBodyCount(): number {
    const f = this.bodies.data.fields;
    let count = 0;
    for (let i = 0; i < this.bodies.index.size; i++) count += f.sleeping[i]!;
    return count;
  }
  get islandCount(): number {
    this.ensureIslands();
    return this.islands.size;
  }
  getIslands() {
    this.ensureIslands();
    return this.islands.groups(
      (key) => this.entities.entityAt(key) as BodyId,
      this.bodies.index,
      this.bodies.data.fields,
    );
  }
  protected wakeAffected(key: number): void {
    this.wakeKey(key);
    const wakeEdge = (a: number, b: number) => {
      if (a === key) this.wakeKey(b);
      else if (b === key) this.wakeKey(a);
    };
    this.frames.edges(wakeEdge);
    this.customConstraints.edges(wakeEdge);
    const contacts = this.contacts.data.fields,
      joints = this.joints.data.fields;
    for (let i = 0; i < this.contacts.size; i++)
      if (!contacts.sensor[i]) {
        if (contacts.keyA[i] === key) this.wakeKey(contacts.keyB[i]!);
        else if (contacts.keyB[i] === key) this.wakeKey(contacts.keyA[i]!);
      }
    for (let i = 0; i < this.joints.size; i++) {
      if (joints.keyA[i] === key) this.wakeKey(joints.keyB[i]!);
      else if (joints.keyB[i] === key) this.wakeKey(joints.keyA[i]!);
    }
  }
  private tickSettings: WorldSettings<V> | undefined;
  get effectiveSettings(): WorldSettings<V> {
    return this.tickSettings ?? this.configuration.current();
  }
  private sweep: { broadPhase: LinearSweep; impact: ContactBatch } | undefined;
  private readonly motionQualities: MotionQualities;
  private readonly bodyGroups: BodyGroups;
  private readonly materialMass = new Map<number, number>();
  private readonly massLayers: MassLayers<V, Inertia>;
  private predictionCount = 0;
  get speculativeContacts(): number {
    return this.predictionCount;
  }
  private impactCount = 0;
  private clampedTime = 0;
  private readonly collect = (contact: Readonly<ContactGeometry>): void =>
    this.contacts.touch(contact, this.bodies.index, this.bodies.data.fields);

  protected constructor(
    configuration: WorldConfiguration<V>,
    private readonly memory: WorldStorage,
    protected readonly entities: World,
    private readonly dimension: 2 | 3,
    private readonly algorithmState: StateParticipant | undefined,
    fieldRegistry?: ForceFieldRegistry,
    integrator?: MotionIntegrator,
    constraintRegistry?: ConstraintRegistry,
    backends?: BackendRegistry,
  ) {
    this.massLayers = new MassLayers(dimension);
    this.compute = new ComputeDispatch(backends);
    this.bodyGroups = new BodyGroups(
      (key, settings) => {
        this.bodies.configure(this.bodies.row(key), settings);
        this.wakeKey(key);
      },
      (patch) => this.bodies.validateParameters(patch),
    );
    this.motionQualities = new MotionQualities(dimension);
    this.forceFields = new ForceFields<V>(
      dimension,
      () => {
        if (this.restoringFields) return;
        this.requireStructural();
        const f = this.bodies.data.fields;
        f.sleeping.fill(0, 0, this.bodies.index.size);
        f.quietTime.fill(0, 0, this.bodies.index.size);
      },
      fieldRegistry,
    );
    this.trajectory = new RigidTrajectory(this.forceFields, integrator);
    this.frames = new FrameConstraints(this.jointHandles, dimension);
    this.constraintTypes = constraintRegistry ?? new ConstraintRegistry();
    this.customConstraints = new CustomConstraints(
      this.constraintTypes,
      this.jointHandles,
      dimension,
    );
    this.configuration = configuration;
    this.contacts = new ContactBatch(memory.columns(memory.settings.initialContactCapacity));
    this.joints = new DistanceConstraints(
      this.jointHandles,
      memory.columns(memory.settings.initialConstraintCapacity),
    );
  }
  protected abstract insert(key: number, options: Definition): void;
  protected abstract massDefaults(
    key: number,
    settings: MassTuning<V, Inertia>,
  ): MassTuning<V, Inertia>;
  private applyMassLayer(key: number, p: MassTuning<V, Inertia>): () => void {
    if (!this.bodies.data.fields.invMass[this.bodies.row(key)]) return () => {};
    const row = this.colliders.index.rowOf(key),
      useMaterial =
        p.mass === undefined &&
        p.density === undefined &&
        row >= 0 &&
        (this.materialMass.has(key) ||
          this.massLayers.prefersMaterial(key) ||
          this.colliders.materials.providesDensity(row)),
      density = useMaterial
        ? this.colliders.materials.resolved(row, this.colliders.data.fields).density
        : undefined;
    const commit = this.prepareMassEdit(
      key,
      this.massDefaults(key, density === undefined ? p : { ...p, density }),
    );
    return () => {
      commit();
      if (density === undefined) this.materialMass.delete(key);
      else this.materialMass.set(key, density);
    };
  }
  protected abstract prepareMassEdit(key: number, patch: MassTuning<V, Inertia>): () => void;
  protected trackMaterialDensity(key: number, density: number): void {
    this.materialMass.set(key, density);
  }
  private prepareMaterialMass(key: number, density: number | undefined): (() => void) | undefined {
    const previous = this.materialMass.get(key);
    if (previous === undefined || density === undefined || previous === density) return;
    const layer = this.massLayers.inherit(
      key,
      this.massLayers.inGroup(this.bodyGroups.groupOf(key)),
    );
    const commit = this.prepareMassEdit(key, {
      density,
      ...(layer.inertia === undefined ? {} : { inertia: layer.inertia }),
    });
    return () => {
      commit();
      this.materialMass.set(key, density);
    };
  }
  private syncMaterialMass(key: number): void {
    const previous = this.materialMass.get(key);
    if (previous === undefined) return;
    const row = this.colliders.index.rowOf(key),
      density = this.colliders.materials.resolved(row, this.colliders.data.fields).density;
    if (previous !== density) this.prepareMaterialMass(key, density)?.();
  }
  useMaterialDensity(body: BodyId): void {
    this.requireWritable();
    const row = this.colliderRow(body),
      density = this.colliders.materials.resolved(row, this.colliders.data.fields).density;
    this.prepareMassEdit(body.index, { density })();
    this.materialMass.set(body.index, density);
    this.massLayers.materialSource(body.index, true);
    this.massLayers.setBody(
      body.index,
      this.massLayers.without(this.massLayers.forBody(body.index), ["mass", "density"]),
    );
    this.wakeAffected(body.index);
  }
  protected shiftMassCenter(key: number, delta: Vector3): void {
    const i = this.bodies.row(key),
      f = this.bodies.data.fields;
    if (delta.some((x) => x !== 0)) {
      const world = rotateVector(this.rowSolver.bodyFrame(i).orientation, delta),
        dv = Vector3.cross([f.wx?.[i] ?? 0, f.wy?.[i] ?? 0, f.wz?.[i] ?? f.omega?.[i] ?? 0], world);
      f.x[i] = f.x[i]! + world[0];
      f.y[i] = f.y[i]! + world[1];
      f.vx[i] = f.vx[i]! + dv[0];
      f.vy[i] = f.vy[i]! + dv[1];
      if (f.z && f.vz) {
        f.z[i] = f.z[i]! + world[2];
        f.vz[i] = f.vz[i]! + dv[2];
      }
      this.frames.shiftCenter(key, delta);
      this.customConstraints.shiftCenter(key, delta);
    }
    this.wakeAffected(key);
    this.contacts.forget(key);
    this.trajectory.forget(key);
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  protected abstract solve(
    batch: ContactBatch,
    settings: SolverSettings,
    dtRatio: number,
    dt: number,
  ): void | import("@ningy/physics-solver").ConstraintConvergence;
  private measurements = {
    slices: 0,
    manifoldBuilds: 0,
    anchorUpdates: 0,
    velocityIterations: 0,
    residual: 0,
    measured: true,
  };
  get solverStatistics() {
    return { ...this.measurements };
  }
  private recordSolve(report: void | import("@ningy/physics-solver").ConstraintConvergence): void {
    if (!report) {
      this.measurements.measured = false;
      return;
    }
    this.measurements.velocityIterations += report.iterations;
    this.measurements.residual = Math.max(this.measurements.residual, report.residual);
  }
  protected abstract vector(x: number, y: number, z: number): V;

  get time(): number {
    return this.elapsed;
  }
  get stepCount(): number {
    return this.ticks;
  }
  get bodyCount(): number {
    return this.entities.size;
  }
  get contactCount(): number {
    return this.contacts.size;
  }
  get toiEvents(): number {
    return this.impactCount;
  }
  get ccdClampedTime(): number {
    return this.clampedTime;
  }
  get candidateCount(): number {
    return this.colliders.candidateCount;
  }

  createBody(options: Definition): BodyId {
    this.requireStructural();
    const entity = this.entities.create();
    try {
      const hasAuthored = massKeys.some((k) => options[k] !== undefined),
        local = hasAuthored ? this.massLayers.checked(options) : {};
      if (this.massLayers.hasGroup(options.group)) {
        const settings = this.massLayers.inherit(
            entity.index,
            this.massLayers.inGroup(options.group),
            local,
          ),
          input = { ...options };
        for (const k of massKeys) delete input[k];
        this.insert(entity.index, { ...input, ...settings });
      } else this.insert(entity.index, options);
      if (hasAuthored) this.massLayers.setBody(entity.index, local);
      if (options.motionQuality) this.configureMotion(entity as BodyId, options.motionQuality);
      const tuning: BodyParameters = {};
      for (const k of Object.keys(bodyParameters) as (keyof BodyParameters)[])
        if (options[k] !== undefined) tuning[k] = options[k];
      if (options.group !== undefined || Object.keys(tuning).length)
        this.bodyGroups.attach(entity.index, options.group, tuning);
    } catch (error) {
      this.massLayers.forget(entity.index);
      this.materialMass.delete(entity.index);
      this.bodyGroups.forget(entity.index);
      this.motionQualities.remove(entity.index);
      this.entities.destroy(entity);
      throw error;
    }
    this.topologyDirty = true;
    this.invalidateQueries();
    return entity as BodyId;
  }
  protected abstract insertCollider(
    key: number,
    shape: NonNullable<Definition["shape"]>,
    options: ColliderOptions,
  ): void;
  /** Attach geometry to an existing body. Its local origin starts at the current center of mass. */
  createCollider(
    body: BodyId,
    shape: NonNullable<Definition["shape"]>,
    options: ColliderOptions = {},
  ): void {
    this.requireStructural();
    const key = this.entities.require(body);
    if (this.colliders.index.rowOf(key) >= 0) throw new RangeError("Body already has a collider");
    try {
      this.insertCollider(key, shape, options);
      const layer = this.massLayers.inherit(
        key,
        this.massLayers.inGroup(this.bodyGroups.groupOf(key)),
      );
      this.applyMassLayer(key, layer)();
    } catch (error) {
      this.colliders.remove(key);
      throw error;
    }
    this.topologyDirty = true;
    this.invalidateQueries();
    this.wakeKey(key);
  }
  hasCollider(body: BodyId): boolean {
    return this.entities.has(body) && this.colliders.index.rowOf(body.index) >= 0;
  }
  /** Remove the body's collision surface. Its velocity and current inertial state survive removal. */
  destroyCollider(body: BodyId): void {
    this.requireStructural();
    this.colliderRow(body);
    const key = body.index;
    this.wakeAffected(key);
    this.colliders.remove(key);
    this.materialMass.delete(key);
    this.motionQualities.remove(key);
    this.contacts.forget(key);
    this.trajectory.forget(key);
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  destroyBody(body: BodyId): void {
    this.requireStructural();
    const key = this.entities.require(body);
    for (const e of this.extensions.values())
      if (e.bodies?.includes(body)) this.disconnect.get(e.name)!();
    this.wakeAffected(key);
    this.eventQueue?.forgetBody(body);
    this.islands.forget(key);
    this.contacts.forget(key);
    this.trajectory.forget(key);
    this.motionQualities.remove(key);
    this.bodyGroups.forget(key);
    this.massLayers.forget(key);
    this.materialMass.delete(key);
    this.joints.forget(key);
    this.frames.forget(key);
    this.customConstraints.forget(key);
    this.entities.destroy(body);
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  hasBody(body: BodyId): boolean {
    return this.entities.has(body);
  }
  get jointCount(): number {
    return this.jointHandles.size;
  }
  createDistanceJoint(options: DistanceJointOptions): JointId {
    this.requireStructural();
    const a = this.row(options.bodyA),
      b = this.row(options.bodyB),
      f = this.bodies.data.fields;
    const rest = Math.hypot(f.x[b]! - f.x[a]!, f.y[b]! - f.y[a]!, f.z ? f.z[b]! - f.z[a]! : 0);
    const joint = this.joints.create(options.bodyA.index, options.bodyB.index, rest, options);
    this.topologyDirty = true;
    this.invalidateQueries();
    this.wakeKey(options.bodyA.index);
    this.wakeKey(options.bodyB.index);
    return joint;
  }
  createJoint(options: JointOptions<V>): JointId {
    this.requireStructural();
    const a = this.row(options.bodyA),
      b = this.row(options.bodyB),
      id = this.frames.create(
        options.bodyA.index,
        options.bodyB.index,
        this.rowSolver.bodyFrame(a),
        this.rowSolver.bodyFrame(b),
        options,
      );
    this.wakeKey(options.bodyA.index);
    this.wakeKey(options.bodyB.index);
    this.topologyDirty = true;
    this.invalidateQueries();
    return id;
  }
  createConstraint(
    options: CustomConstraintOptions & { readonly bodyA: BodyId; readonly bodyB: BodyId },
  ): JointId {
    this.requireStructural();
    const a = this.entities.require(options.bodyA),
      b = this.entities.require(options.bodyB),
      id = this.customConstraints.create(a, b, options);
    this.wakeKey(a);
    this.wakeKey(b);
    this.topologyDirty = true;
    this.invalidateQueries();
    return id;
  }
  configureConstraint(id: JointId, parameters: import("@ningy/physics-core").StateValue): void {
    this.requireWritable();
    this.customConstraints.configure(id, parameters);
    for (const key of this.customConstraints.endpoints(id)) this.wakeKey(key);
  }
  jointFeedback(id: JointId) {
    if (this.customConstraints.has(id)) return this.customConstraints.feedback(id);
    if (!this.joints.has(id)) return this.frames.feedback(id);
    const s = this.joints.sample(id),
      [a, b] = this.joints.endpoints(id),
      f = this.bodies.data.fields,
      i = this.bodies.row(a),
      j = this.bodies.row(b),
      length = Math.hypot(f.x[j]! - f.x[i]!, f.y[j]! - f.y[i]!, f.z ? f.z[j]! - f.z[i]! : 0);
    return {
      force: s.normal.map(
        (n) => n * s.signedForce,
      ) as unknown as import("@ningy/physics-math").Vector3,
      torque: [0, 0, 0] as const,
      coordinates: [length],
      error: Math.abs(length - s.restLength),
    };
  }
  hasJoint(id: JointId): boolean {
    return this.jointHandles.has(id);
  }
  configureJoint(id: JointId, patch: DistanceParameters | FrameJointTuning): void {
    this.requireWritable();
    const store = this.joints.has(id) ? this.joints : this.frames;
    store.configure(id, patch);
    for (const key of store.endpoints(id)) this.wakeKey(key);
  }
  jointForce(id: JointId): number {
    return this.joints.has(id)
      ? this.joints.reactionForce(id)
      : Math.hypot(...this.jointFeedback(id).force);
  }
  destroyJoint(id: JointId): void {
    this.requireStructural();
    const store = this.customConstraints.has(id)
      ? this.customConstraints
      : this.joints.has(id)
        ? this.joints
        : this.frames;
    for (const key of store.endpoints(id)) this.wakeKey(key);
    store.destroy(id);
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  getBody(body: BodyId): State {
    return this.bodies.state(this.row(body));
  }
  /** Resolve a portable body reference within this world. Expired generations are rejected. */
  resolveBody(index: number, generation: number): BodyId {
    if (!Number.isSafeInteger(index) || index < 0) throw new RangeError("Invalid body index");
    const id = this.entities.entityAt(index) as BodyId;
    if (id.generation !== generation) throw new RangeError("Expired body reference");
    return id;
  }
  /** Set center-of-mass velocity. Kinematic motion is consumed by the next integration stage. */
  setLinearVelocity(body: BodyId, velocity: V): void {
    this.requireWritable();
    const i = this.row(body),
      f = this.bodies.data.fields;
    checkVector(velocity, this.dimension, "velocity");
    if (f.motion[i] === STATIC && velocity.some((x) => x !== 0))
      throw new RangeError("Static bodies must remain at rest");
    f.vx[i] = velocity[0]!;
    f.vy[i] = velocity[1]!;
    if (f.vz) f.vz[i] = velocity[2]!;
    this.bodies.enforceMotion();
    this.wakeAffected(body.index);
  }
  /** Teleport a body center and discard contact impulses computed at its old location. */
  setPosition(body: BodyId, position: V): void {
    this.requireWritable();
    const i = this.row(body),
      f = this.bodies.data.fields;
    checkVector(position, this.dimension, "position");
    this.wakeAffected(body.index);
    f.x[i] = position[0]!;
    f.y[i] = position[1]!;
    if (f.z) f.z[i] = position[2]!;
    this.contacts.forget(body.index);
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  get colliderCount(): number {
    return this.colliders.index.size;
  }
  get managedBufferBytes(): number {
    return this.memory.budget.reservedBytes;
  }
  get bufferStatistics() {
    return {
      bodies: this.bodies.data.statistics,
      colliders: this.colliders.data.statistics,
      contacts: this.contacts.data.statistics,
      distances: this.joints.data.statistics,
      jacobians: this.rowSolver.rows.data.statistics,
      contactRows: this.rowContacts.rows.data.statistics,
      ...(this.sweep ? { impacts: this.sweep.impact.data.statistics } : {}),
    };
  }
  inspectColliders(): (import("@ningy/physics-collision").ColliderInspection & {
    readonly body: BodyId;
  })[] {
    this.syncQueries();
    return Array.from({ length: this.colliderCount }, (_, i) => {
      const key = this.colliders.index.keyAt(i);
      return {
        body: this.bodyAt(key),
        ...this.colliders.describe(i, this.rowSolver.bodyFrame(this.bodies.row(key))),
      };
    });
  }
  inspectBroadPhase() {
    const nodes: { bounds: import("@ningy/physics-geometry").Aabb; leaf: boolean }[] = [];
    this.colliders.policy.active.nodes?.((b, leaf) =>
      nodes.push({
        bounds: {
          minX: b.minX,
          minY: b.minY,
          minZ: b.minZ,
          maxX: b.maxX,
          maxY: b.maxY,
          maxZ: b.maxZ,
        },
        leaf,
      }),
    );
    return nodes;
  }
  inspectJoints() {
    return this.getJointIds().map((id) => {
      const custom = this.customConstraints.has(id),
        frame = this.frames.has(id),
        [a, b] = (custom ? this.customConstraints : frame ? this.frames : this.joints).endpoints(
          id,
        ),
        pa = this.rowSolver.bodyFrame(this.bodies.row(a)),
        pb = this.rowSolver.bodyFrame(this.bodies.row(b)),
        local = custom
          ? this.customConstraints.localFrames(id)
          : frame
            ? this.frames.localFrames(id)
            : undefined;
      return {
        joint: id,
        kind: local?.kind ?? "distance",
        a: this.bodyAt(a),
        b: this.bodyAt(b),
        frameA: local ? Transform3D.compose(pa, local.frameA) : pa,
        frameB: local ? Transform3D.compose(pb, local.frameB) : pb,
        force: this.jointForce(id),
      };
    });
  }
  getBodyForce(body: BodyId): V {
    const row = this.row(body),
      f = this.bodies.data.fields;
    return this.vector(f.fx[row]!, f.fy[row]!, f.fz?.[row] ?? 0);
  }
  getBodyType(body: BodyId): BodyType {
    const motion = this.bodies.data.fields.motion[this.row(body)];
    return motion === STATIC ? "static" : motion === KINEMATIC ? "kinematic" : "dynamic";
  }
  /** Rigid velocity v + ω × (point − COM), in world coordinates. */
  velocityAtPoint(body: BodyId, point: V): V {
    const i = this.row(body),
      f = this.bodies.data.fields;
    checkVector(point, f.z ? 3 : 2, "world point");
    const x = point[0]! - f.x[i]!,
      y = point[1]! - f.y[i]!,
      z = (point[2] ?? 0) - (f.z?.[i] ?? 0),
      wx = f.wx?.[i] ?? 0,
      wy = f.wy?.[i] ?? 0,
      wz = f.wz?.[i] ?? f.omega?.[i] ?? 0;
    return this.vector(
      f.vx[i]! + wy * z - wz * y,
      f.vy[i]! + wz * x - wx * z,
      (f.vz?.[i] ?? 0) + wx * y - wy * x,
    );
  }
  getBodyIds(): BodyId[] {
    const index = this.bodies.index;
    return Array.from(
      { length: index.size },
      (_, row) => this.entities.entityAt(index.keyAt(row)) as BodyId,
    );
  }
  getMassDistribution(body: BodyId) {
    const row = this.row(body),
      im = this.bodies.data.fields.invMass[row]!,
      center = this.colliders.massGeometry(body.index)?.center ?? ([0, 0, 0] as const);
    return {
      mass: im ? 1 / im : Infinity,
      inertia: this.bodies.localInertia(row),
      centerOfMass: this.vector(...center),
      usesMaterialDensity: this.materialMass.has(body.index),
    };
  }
  getMassProperties(body: BodyId) {
    const row = this.row(body),
      f = this.bodies.data.fields;
    return {
      inverseMass: f.invMass[row]!,
      inverseInertia: this.bodies.inverseInertia(row),
      gravityFactor: f.gravityFactor[row]!,
    };
  }
  getAngularMomentum(body: BodyId): Spin {
    return this.bodies.angularMomentum(this.row(body));
  }
  applyTorque(body: BodyId, torque: Spin): void {
    this.requireWritable();
    this.bodies.applyTorque(this.row(body), torque);
    this.wakeKey(body.index);
  }
  applyAngularImpulse(body: BodyId, impulse: Spin): void {
    this.requireWritable();
    this.bodies.applyAngularImpulse(this.row(body), impulse);
    this.wakeKey(body.index);
  }
  maxJointError(): number {
    const j = this.joints.data.fields,
      f = this.bodies.data.fields;
    let max = Math.max(this.frames.maximumError, this.customConstraints.maximumError);
    for (let i = 0; i < this.joints.size; i++) {
      const a = this.bodies.row(j.keyA[i]!),
        b = this.bodies.row(j.keyB[i]!);
      const distance = Math.hypot(
        f.x[b]! - f.x[a]!,
        f.y[b]! - f.y[a]!,
        f.z ? f.z[b]! - f.z[a]! : 0,
      );
      max = Math.max(max, Math.abs(distance - j.length[i]!));
    }
    return max;
  }
  applyForce(body: BodyId, force: V, offset?: V): void {
    this.requireWritable();
    this.bodies.applyForce(this.row(body), force, offset);
    this.wakeKey(body.index);
  }
  applyImpulse(body: BodyId, impulse: V, offset?: V): void {
    this.requireWritable();
    const row = this.row(body);
    if (this.bodies.data.fields.sleeping[row]) {
      checkVector(impulse, this.dimension, "impulse");
      if (offset) checkVector(offset, this.dimension, "lever arm");
      if (Math.hypot(...impulse) < this.islandSettings(body.index).wakeImpulseThreshold) return;
    }
    this.bodies.applyImpulse(row, impulse, offset);
    this.wakeKey(body.index);
  }
  /** Apply an instantaneous radial impulse with linear distance falloff. Return the number of affected dynamic bodies. */
  applyRadialImpulse(center: V, radius: number, impulse: number): number {
    this.requireWritable();
    checkVector(center, this.dimension, "radial origin");
    if (!(radius > 0) || !Number.isFinite(radius) || !Number.isFinite(impulse))
      throw new RangeError("Invalid radial impulse");
    const f = this.bodies.data.fields;
    let count = 0;
    for (let i = 0; i < this.bodies.index.size; i++) {
      if (!f.invMass[i]) continue;
      const x = f.x[i]! - center[0]!,
        y = f.y[i]! - center[1]!,
        z = (f.z?.[i] ?? 0) - (center[2] ?? 0),
        r = Math.hypot(x, y, z);
      if (
        r <= 0 ||
        r >= radius ||
        (f.sleeping[i] &&
          Math.abs(impulse) * (1 - r / radius) <
            this.islandSettings(this.bodies.index.keyAt(i)).wakeImpulseThreshold)
      )
        continue;
      const j = (impulse * (1 - r / radius)) / r;
      this.bodies.applyImpulse(i, this.vector(j * x, j * y, j * z));
      this.wakeKey(this.bodies.index.keyAt(i));
      count++;
    }
    return count;
  }
  createMaterial(settings: MaterialPatch = {}): PhysicsMaterial {
    return new PhysicsMaterial(settings);
  }
  private colliderRow(body: BodyId): number {
    const row = this.colliders.index.rowOf(this.entities.require(body));
    if (row < 0) throw new RangeError("Body has no collider");
    return row;
  }
  getColliderMaterial(body: BodyId): PhysicsMaterial | undefined {
    return this.colliders.materials.shared(this.colliderRow(body));
  }
  getMaterialSettings(body: BodyId): MaterialSettings {
    return this.colliders.materials.resolved(this.colliderRow(body), this.colliders.data.fields);
  }
  configureCollider(body: BodyId, options: ColliderOptions): void {
    this.requireWritable();
    const key = this.entities.require(body);
    const density = options.materialOverride?.density ?? options.material?.settings.density;
    const commit = this.prepareMaterialMass(key, density);
    this.colliders.configure(key, options);
    commit?.();
    this.wakeAffected(key);
  }
  setColliderMaterial(
    body: BodyId,
    material: PhysicsMaterial,
    overrides: MaterialPatch = {},
  ): void {
    this.requireWritable();
    const key = this.entities.require(body);
    const commit = this.prepareMaterialMass(key, overrides.density ?? material.settings.density);
    this.colliders.setMaterial(key, material, overrides);
    commit?.();
    this.wakeAffected(key);
  }
  private readonly wakeMaterialContacts = (key: number) => {
    this.syncMaterialMass(key);
    this.wakeAffected(key);
  };
  configureMotion(body: BodyId, patch: BodyMotionQuality): void {
    this.requireWritable();
    const key = this.entities.require(body),
      row = this.colliderRow(body);
    if (patch.sweptRadius && !this.colliders.data.fields.radius[row])
      throw new RangeError("A plane cannot have a swept radius");
    this.motionQualities.set(key, patch);
    this.wakeKey(key);
  }
  resetMotion(body: BodyId): void {
    this.requireWritable();
    const key = this.entities.require(body);
    this.motionQualities.remove(key);
    this.wakeKey(key);
  }
  getBodyGroupMassParameters(name: string) {
    this.bodyGroups.groupSettings(name);
    return this.massLayers.checked(this.massLayers.inGroup(name));
  }
  getBodyMassOverrides(body: BodyId) {
    return this.massLayers.checked(this.massLayers.forBody(this.entities.require(body)));
  }
  getBodyGroupParameters(name: string) {
    return this.bodyGroups.groupSettings(name);
  }
  bodyOverrides(body: BodyId) {
    return this.bodyGroups.bodyOverrides(this.entities.require(body));
  }
  bodyGroupOverrides(name: string) {
    return this.bodyGroups.groupOverrides(name);
  }
  replaceBodyParameters(body: BodyId, patch: BodyParameters): void {
    this.requireWritable();
    this.bodyGroups.replaceBody(this.entities.require(body), patch);
  }
  replaceBodyGroupParameters(name: string, patch: BodyParameters): void {
    this.requireWritable();
    this.bodyGroups.replaceGroup(name, patch);
  }
  distanceJointSettings(id: JointId) {
    if (!this.joints.has(id)) throw new RangeError("Not a distance joint");
    return this.joints.settings(id);
  }
  createBodyGroup(name: string, settings: BodyParameters & MassTuning<V, Inertia> = {}): void {
    this.requireStructural();
    const { mass, density, inertia, centerOfMass, ...motion } = settings;
    const physical = this.massLayers.checked(
      extractMass({ mass, density, inertia, centerOfMass } as MassTuning<V, Inertia>),
    );
    this.bodyGroups.create(name, motion);
    this.massLayers.setGroup(name, physical);
  }
  configureBodyGroup(name: string, patch: BodyParameters & MassTuning<V, Inertia>): void {
    this.requireWritable();
    this.bodyGroups.groupSettings(name);
    const { mass, density, inertia, centerOfMass, ...motion } = patch;
    this.bodies.validateParameters(motion);
    const physical = extractMass({ mass, density, inertia, centerOfMass } as MassTuning<
      V,
      Inertia
    >);
    if (Object.keys(physical).length) {
      this.replaceBodyGroupMassOverrides(
        name,
        this.massLayers.update(this.massLayers.inGroup(name), physical),
      );
    }
    if (Object.keys(motion).length) this.bodyGroups.configure(name, motion);
    else this.bodyGroups.groupSettings(name);
  }
  /** Replace exactly the local mass distribution fields. Omitted fields resume inheritance. */
  replaceBodyMassOverrides(body: BodyId, overrides: MassTuning<V, Inertia>): void {
    this.requireWritable();
    const k = this.entities.require(body);
    this.prepareBodyMassOverrides(k, this.massLayers.checked(overrides), false)();
  }
  private prepareBodyMassOverrides(
    k: number,
    local: MassTuning<V, Inertia>,
    useMaterial: boolean,
  ): () => void {
    if (!this.bodies.data.fields.invMass[this.bodies.row(k)])
      throw new RangeError("Mass changes require a dynamic body");
    const inherited = this.massLayers.inherit(
      k,
      this.massLayers.inGroup(this.bodyGroups.groupOf(k)),
      local,
      useMaterial,
    );
    const commit = this.applyMassLayer(k, inherited);
    return () => {
      commit();
      this.massLayers.setBody(k, local);
      this.massLayers.materialSource(k, useMaterial);
    };
  }
  replaceBodyGroupMassOverrides(name: string, overrides: MassTuning<V, Inertia>): void {
    this.requireWritable();
    this.bodyGroups.groupSettings(name);
    const next = this.massLayers.checked(overrides),
      commits = this.bodyGroups
        .membersOf(name)
        .map((k) => this.applyMassLayer(k, this.massLayers.inherit(k, next)));
    for (const commit of commits) commit();
    this.massLayers.setGroup(name, next);
  }
  setBodyGroup(body: BodyId, name?: string): void {
    this.requireWritable();
    const k = this.entities.require(body);
    if (name !== undefined) this.bodyGroups.groupSettings(name);
    const change =
        this.massLayers.hasGroup(name) || this.massLayers.hasGroup(this.bodyGroups.groupOf(k)),
      commit = change
        ? this.applyMassLayer(k, this.massLayers.inherit(k, this.massLayers.inGroup(name)))
        : undefined;
    this.bodyGroups.assign(k, name);
    commit?.();
  }
  resetBodyParameters(
    body: BodyId,
    ...fields: (keyof BodyParameters | keyof MassTuning<V, Inertia>)[]
  ): void {
    this.requireWritable();
    const k = this.entities.require(body),
      physical = fields.length ? massKeys.filter((v) => fields.includes(v)) : massKeys,
      rest = fields.filter(
        (v) => !massKeys.includes(v as (typeof massKeys)[number]),
      ) as (keyof BodyParameters)[];
    if (physical.length) {
      const resetSource = physical.includes("mass") || physical.includes("density");
      const local = this.massLayers.without(this.massLayers.forBody(k), physical),
        commit = this.applyMassLayer(
          k,
          this.massLayers.inherit(
            k,
            this.massLayers.inGroup(this.bodyGroups.groupOf(k)),
            local,
            resetSource ? false : undefined,
          ),
        );
      commit();
      this.massLayers.setBody(k, local);
      if (resetSource) this.massLayers.materialSource(k, false);
    }
    if (!fields.length || rest.length) this.bodyGroups.reset(k, rest);
  }
  getBodyParameters(body: BodyId) {
    return this.bodyGroups.settings(this.entities.require(body));
  }
  configureBody(body: BodyId, patch: BodyParameters & MassTuning<V, Inertia>): void {
    this.requireWritable();
    const key = this.entities.require(body),
      { mass, density, inertia, centerOfMass, ...tuning } = patch;
    const commit =
      mass !== undefined ||
      density !== undefined ||
      inertia !== undefined ||
      centerOfMass !== undefined
        ? this.prepareBodyMassOverrides(
            key,
            this.massLayers.update(this.massLayers.forBody(key), patch),
            mass === undefined && density === undefined && this.massLayers.prefersMaterial(key),
          )
        : undefined;
    if (Object.keys(tuning).length) this.bodyGroups.edit(key, tuning);
    commit?.();
    this.wakeKey(key);
  }
  configure(options: WorldOptions<V>): void {
    this.configuration.update(options);
  }
  configureSystem<K extends keyof SystemParameters>(
    system: K,
    patch: Partial<SystemParameters[K]>,
  ): void {
    this.configuration.configureSystem(system, patch);
  }
  applyPreset(...names: string[]): void {
    this.configuration.applyPreset(...names);
  }
  /** Queue a structural edit for the start of the next fixed tick. */
  defer(command: () => void): void {
    this.entities.defer(command);
  }
  /** Named stateful extensions can rejoin snapshots on a new world. */
  getExtension(name: string): PhysicsExtension | undefined {
    return this.extensions.get(name);
  }
  /** Retire a dependent stage when one of its resources disappears. */
  retireExtension(extension: PhysicsExtension): void {
    if (this.extensions.get(extension.name) !== extension) return;
    if (this.phase === "idle" || this.phase === "commands") this.disconnect.get(extension.name)!();
    else this.retirements.add(extension);
  }
  /** Restart copies installation functions, never a stage object bound to the source world. */
  protected restartRegistries() {
    return {
      backends: this.backends.fork(),
      constraintRegistry: this.constraintTypes.fork(),
      fieldRegistry: this.forceFields.registry.fork(),
    };
  }
  protected restartLoader(
    fallback?: (target: ConcreteWorld, entries: readonly SavedExtension[]) => void,
  ) {
    if (!this.extensions.size) return undefined;
    if (this.extensionInstallers.size !== this.extensions.size) {
      if (fallback) return fallback;
      const missing = [...this.extensions.keys()].filter(
        (name) => !this.extensionInstallers.has(name),
      );
      throw new Error("Supply restart installers for " + missing.join(", "));
    }
    const installers = new Map(this.extensionInstallers);
    return (target: ConcreteWorld, entries: readonly SavedExtension[]) => {
      for (const entry of entries) installers.get(entry.name)!(target, entry);
    };
  }
  addExtension(
    extension: PhysicsExtension,
    install?: (target: ConcreteWorld, entry: SavedExtension) => void,
  ): () => void {
    this.requireStructural();
    if (!extension.name || this.extensions.has(extension.name))
      throw new Error("Duplicate extension name");
    for (const body of extension.bodies ?? []) this.entities.require(body);
    for (const name of extension.dependencies ?? [])
      if (!this.extensions.has(name)) throw new Error("Missing extension dependency " + name);
    const off = this.schedule.register(extension);
    this.extensions.set(extension.name, extension);
    if (install) this.extensionInstallers.set(extension.name, install);
    const dispose = () => {
      this.requireStructural();
      if (this.extensions.get(extension.name) !== extension) return;
      for (const other of this.extensions.values())
        if (other.dependencies?.includes(extension.name)) this.disconnect.get(other.name)!();
      this.disconnect.delete(extension.name);
      this.extensions.delete(extension.name);
      this.extensionInstallers.delete(extension.name);
      off();
      extension.onDetach?.();
    };
    this.disconnect.set(extension.name, dispose);
    return dispose;
  }
  on(stage: Stage, listener: (dt: number) => void): () => void {
    const off = this.schedule.listen(stage, listener);
    this.opaqueStages++;
    let live = true;
    return () => {
      if (live) {
        live = false;
        this.opaqueStages--;
        off();
      }
    };
  }
  raycast(
    origin: V,
    direction: V,
    maxDistance = Infinity,
    mask = 0xffffffff,
  ): WorldRayHit | undefined {
    this.syncQueries();
    const hit = this.colliders.raycast(origin, direction, maxDistance, mask);
    return hit
      ? { body: this.entities.entityAt(hit.key) as BodyId, distance: hit.distance }
      : undefined;
  }
  /** Snapshot of the latest substep's manifold values. Reading this allocates caller-owned values. */
  getContacts(): WorldContact<V>[] {
    const f = this.contacts.data.fields,
      result: WorldContact<V>[] = [];
    const motion = this.bodies.data.fields,
      arms = new Float64Array(6);
    for (let i = 0; i < this.contacts.size; i++) {
      const a = this.bodies.row(f.keyA[i]!),
        b = this.bodies.row(f.keyB[i]!);
      sampleContactArms(f, i, motion, a, b, arms);
      const separation =
        (motion.x[b]! - motion.x[a]! + arms[3]! - arms[0]!) * f.nx[i]! +
        (motion.y[b]! - motion.y[a]! + arms[4]! - arms[1]!) * f.ny[i]! +
        ((motion.z ? motion.z[b]! - motion.z[a]! : 0) + arms[5]! - arms[2]!) * f.nz[i]!;
      result.push({
        a: this.entities.entityAt(f.keyA[i]!) as BodyId,
        b: this.entities.entityAt(f.keyB[i]!) as BodyId,
        feature: f.feature[i]!,
        subshapeA: f.subshapeA[i]!,
        subshapeB: f.subshapeB[i]!,
        pointA: this.vector(
          motion.x[a]! + arms[0]!,
          motion.y[a]! + arms[1]!,
          (motion.z?.[a] ?? 0) + arms[2]!,
        ),
        pointB: this.vector(
          motion.x[b]! + arms[3]!,
          motion.y[b]! + arms[4]!,
          (motion.z?.[b] ?? 0) + arms[5]!,
        ),
        normal: this.vector(f.nx[i]!, f.ny[i]!, f.nz[i]!),
        penetrationBeforeProjection: f.depth[i]!,
        penetration: Math.max(0, f.targetSeparation[i]! - separation),
        normalImpulse: f.normalImpulse[i]!,
        sensor: !!f.sensor[i],
      });
    }
    return result;
  }
  bodyAt(slot: number): BodyId {
    return this.entities.entityAt(slot) as BodyId;
  }
  jointAt(slot: number): JointId | undefined {
    return this.jointHandles.at(slot);
  }
  snapshot(): RigidWorldSnapshot {
    this.requireIdle();
    if (this.opaqueStages)
      throw new Error("Register stateful stages with addExtension before snapshot");
    if (!this.algorithmState)
      throw new Error("Custom algorithms require a state participant for snapshots");
    // Derived proxy poses must have the same representation before and after read-only queries.
    this.sync();
    return {
      format: "ningy-physics",
      version: 11,
      storage: this.memory.settings,
      bodyGroups: this.bodyGroups.capture(),
      massLayers: this.massLayers.capture(),
      ...(this.islands.hasOverrides ? { islandSettings: this.islands.captureOverrides() } : {}),
      ...(this.materialMass.size ? { materialMass: [...this.materialMass] } : {}),
      motionQualities: this.motionQualities.capture(),
      predictions: this.predictionCount,
      ...(this.eventQueue ? { events: this.eventQueue.capture() } : {}),
      backend: this.compute.capture(),
      trajectory: this.trajectory.capture(),
      dimension: this.dimension,
      ecs: this.entities.snapshot(),
      configuration: this.configuration.saveRuntime(),
      previousSettings: copyStateValue(this.previousSettings ?? null),
      elapsed: this.elapsed,
      ticks: this.ticks,
      remainder: this.accumulator,
      previousDt: this.previousDt,
      impacts: this.impactCount,
      solverMetrics: this.solverStatistics,
      clamped: this.clampedTime,
      contacts: this.contacts.captureState(),
      joints: copyStateValue({
        ...stateRecord(this.joints.captureState()),
        ...(this.frames.size ? { frames: this.frames.capture() } : {}),
        ...(this.customConstraints.size ? { custom: this.customConstraints.capture() } : {}),
      }),
      algorithms: {
        name: this.algorithmState.name,
        state: copyStateValue(this.algorithmState.capture()),
      },
      extensions: [...this.extensions.values()].map((e) => ({
        name: e.name,
        kind: e.kind ?? e.name,
        stage: e.stage,
        ...(e.before?.length ? { before: [...e.before] } : {}),
        ...(e.after?.length ? { after: [...e.after] } : {}),
        state: copyStateValue(e.capture()),
      })),
    };
  }
  protected restoreRuntime(
    saved: Record<string, unknown>,
    install: (entries: readonly SavedExtension[]) => void,
  ): void {
    const s = decodeRuntime(saved);

    this.previousSettings =
      saved.previousSettings === null
        ? undefined
        : this.configuration.decodeSettings(saved.previousSettings);
    this.compute.load(saved.backend);
    this.elapsed = s.elapsed;
    this.ticks = s.ticks;
    this.accumulator = s.remainder;
    this.previousDt = s.previousDt;
    this.impactCount = s.impacts;
    this.measurements = { ...s.solverMetrics };
    this.clampedTime = s.clamped;
    const check = (key: number) => {
      this.entities.entityAt(key);
    };
    if (saved.islandSettings !== undefined)
      this.islands.restoreOverrides(saved.islandSettings, (k) => {
        const id = this.entities.entityAt(k) as BodyId;
        this.islandAnchor(id);
      });
    if (saved.events !== undefined) {
      this.eventQueue = new WorldEvents();
      this.eventQueue.restore(saved.events);
    }
    if (saved.bodyGroups === undefined) {
      const members = [];
      for (let i = 0; i < this.bodyCount; i++) {
        const actual = this.bodies.parametersAt(i),
          local = Object.fromEntries(
            (Object.keys(actual) as (keyof BodyParameters)[])
              .filter((k) => actual[k] !== bodyParameters[k].defaultValue)
              .map((k) => [k, actual[k]]),
          );
        if (Object.keys(local).length) members.push([this.bodies.index.keyAt(i), null, local]);
      }
      this.bodyGroups.restore({ groups: [], members }, check);
    } else this.bodyGroups.restore(saved.bodyGroups, check);
    if (saved.massLayers !== undefined)
      this.massLayers.restore(saved.massLayers, check, (n) => {
        this.bodyGroups.groupSettings(n);
      });
    if (saved.materialMass !== undefined) {
      for (const item of stateArray(saved.materialMass)) {
        const [key, value] = stateArray(item);
        if (
          typeof key !== "number" ||
          typeof value !== "number" ||
          !Number.isFinite(value) ||
          value <= 0 ||
          this.materialMass.has(key)
        )
          throw new RangeError("Invalid material-derived mass");
        check(key);
        if (
          !this.colliders.massGeometry(key) ||
          !this.bodies.data.fields.invMass[this.bodies.row(key)]
        )
          throw new RangeError("Invalid material mass owner");
        this.materialMass.set(key, value);
      }
    }
    if (saved.massLayers === undefined) {
      for (const id of this.getBodyIds()) {
        const m = this.getMassDistribution(id);
        if (!Number.isFinite(m.mass)) continue;
        const natural = this.massDefaults(id.index, { mass: m.mass }),
          center =
            natural.centerOfMass && m.centerOfMass.some((v, i) => v !== natural.centerOfMass![i]),
          expected = center
            ? this.massDefaults(id.index, { mass: m.mass, centerOfMass: m.centerOfMass })
            : natural,
          values = (v: unknown): readonly number[] => (Array.isArray(v) ? v : [Number(v)]),
          defaults = values(expected.inertia),
          precision = this.memory.settings.storagePrecision,
          tol = precision === "float64" ? 1e-12 : 5e-6,
          custom = values(m.inertia).some(
            (v, i) => Math.abs(v - defaults[i]!) > tol * Math.max(1, Math.abs(v)),
          );
        this.massLayers.setBody(id.index, {
          ...(m.mass !== 1 && !m.usesMaterialDensity ? { mass: m.mass } : {}),
          ...(center ? { centerOfMass: m.centerOfMass } : {}),
          ...(custom ? { inertia: m.inertia } : {}),
        });
      }
    }
    this.motionQualities.restore(saved.motionQualities, check);
    this.predictionCount = s.predictions;
    this.contacts.loadState(s.contacts, check);
    this.restoringFields = true;
    try {
      this.trajectory.load(saved.trajectory, check);
    } finally {
      this.restoringFields = false;
    }
    this.joints.loadRows(s.joints, check);
    this.frames.load(stateRecord(s.joints).frames ?? [], check);
    this.customConstraints.load(stateRecord(s.joints).custom ?? [], check);
    if (
      this.customConstraints.slotsInUse().some((k) => {
        const id = this.jointHandles.at(k)!;
        return this.joints.has(id) || this.frames.has(id);
      })
    )
      throw new RangeError("Duplicate custom constraint ownership");
    if (
      this.frames.size + this.joints.size + this.customConstraints.size !==
      this.jointHandles.size
    )
      throw new RangeError("Joint ownership mismatch");
    for (const key of this.frames.slotsInUse()) {
      const id = this.jointHandles.at(key)!;
      if (this.joints.has(id)) throw new RangeError("Duplicate joint ownership");
    }
    this.algorithmState!.restore(s.algorithm);
    install(s.extensions);
    const extensions = [...this.extensions.values()];
    if (this.opaqueStages || extensions.length !== s.extensions.length)
      throw new Error("Snapshot extension registry differs");
    for (let i = 0; i < extensions.length; i++) {
      const dest = extensions[i]!,
        entry = s.extensions[i]!;
      if (
        dest.name !== entry.name ||
        (dest.kind ?? dest.name) !== entry.kind ||
        dest.stage !== entry.stage ||
        JSON.stringify(dest.before ?? []) !== JSON.stringify(entry.before ?? []) ||
        JSON.stringify(dest.after ?? []) !== JSON.stringify(entry.after ?? [])
      )
        throw new Error("Snapshot extension order differs");
      dest.restore(entry.state);
    }
    this.topologyDirty = true;
    this.invalidateQueries();
  }
  /** Execute one configured tick, independent of wall time. */
  step(): void {
    this.requireIdle();
    this.schedule.validate();
    this.timer?.begin();
    this.timer?.enter("configuration");
    const settings = this.configuration.beginStep();
    let backend: PositionBackend;
    try {
      this.trajectory.check(settings.integrator);
      backend = this.compute.resolve(settings.computeBackend, settings.simdMode);
    } catch (error) {
      this.configuration.endStep();
      throw error;
    }
    try {
      for (const job of this.tick(settings)) {
        this.invalidateQueries();
        if (job.kind === "motion") this.bodies.integratePositions(job.dt, backend);
        else
          solveDistances(
            this.joints,
            this.bodies.index,
            this.bodies.data.fields,
            job.dt,
            job.iterations,
          );
      }
    } catch (e) {
      this.phase = "faulted";
      throw e;
    } finally {
      this.timer?.finish();
      this.configuration.endStep();
    }
  }
  /** The fixed-step pipeline is shared with step(). Only independent motion and distance rows cross worker barriers. */
  async stepAsync(pool: WorkerPool, schedule?: ConstraintSchedule): Promise<void> {
    this.requireIdle();
    this.schedule.validate();
    this.timer?.begin();
    this.timer?.enter("configuration");
    const settings = this.configuration.beginStep();
    try {
      this.trajectory.check(settings.integrator);
    } catch (error) {
      this.configuration.endStep();
      throw error;
    }
    try {
      if (this.ownedPools.has(pool)) {
        const p = pool.configuration.resolve();
        if (
          p.workerCount !== settings.workerCount ||
          p.batchSize !== settings.batchSize ||
          p.parallelThreshold !== settings.parallelThreshold
        )
          pool.configuration.update({
            workerCount: settings.workerCount,
            batchSize: settings.batchSize,
            parallelThreshold: settings.parallelThreshold,
          });
      }
      for (const job of this.tick(settings)) {
        this.invalidateQueries();
        this.phase = "worker";
        const f = this.bodies.data.fields,
          n = this.bodies.index.size;
        if (job.kind === "motion") {
          await pool.advance(f, n, job.dt, f.motion, f.sleeping);
          this.bodies.integrateOrientations(job.dt);
        } else
          await solveDistancesAsync(
            this.joints,
            this.bodies.index,
            f,
            n,
            job.dt,
            job.iterations,
            pool,
            schedule ?? settings.islandSchedulingStrategy,
          );
        this.phase = "stepping";
      }
    } catch (e) {
      this.phase = "faulted";
      throw e;
    } finally {
      this.timer?.finish();
      this.configuration.endStep();
    }
  }
  private *tick(settings: WorldSettings<V>): Generator<TickWork, void> {
    const temporal = settings.solverStrategy === "tgs" ? settings.temporalSubsteps : 1,
      ccd =
        settings.ccdEnabled &&
        (settings.ccdMode !== "discrete" ||
          this.motionQualities.hasMode("sweep") ||
          this.motionQualities.hasMode("speculative")),
      slices = settings.substeps * temporal * (ccd ? settings.ccdSubsteps : 1),
      dt = settings.timeStep / slices;
    const solverSettings =
      temporal === 1
        ? settings
        : {
            ...settings,
            velocityIterations: settings.temporalIterations,
            positionIterations: Math.min(1, settings.positionIterations),
          };
    this.measurements = {
      slices,
      manifoldBuilds: 0,
      anchorUpdates: 0,
      velocityIterations: 0,
      residual: 0,
      measured: true,
    };
    try {
      this.tickSettings = settings;
      this.phase = "stepping";
      this.dispatch("configuration", settings.timeStep);
      this.eventQueue?.begin(this.ticks + 1);
      this.phase = "commands";
      this.dispatch("commands", settings.timeStep);
      this.entities.flush();
      this.phase = "stepping";
      this.impactCount = 0;
      this.predictionCount = 0;
      this.clampedTime = 0;
      if (this.previousSettings && this.previousSettings !== settings) {
        const last = this.previousSettings;
        const changed = Object.entries(settings).some(([k, value]) => {
          const old = last[k as keyof typeof last];
          return Array.isArray(value) && Array.isArray(old)
            ? value.some((v, i) => v !== old[i])
            : value !== old;
        });
        if (changed) {
          const f = this.bodies.data.fields;
          f.sleeping.fill(0, 0, this.bodies.index.size);
          f.quietTime.fill(0, 0, this.bodies.index.size);
        }
      }
      this.previousSettings = settings;
      for (const key of this.materialMass.keys()) this.syncMaterialMass(key);
      this.dispatch("before-step", settings.timeStep);
      for (let i = 0; i < slices; i++) {
        this.dispatch("before-substep", dt);
        this.dispatch("force-evaluation", dt);
        this.dispatch("velocity-integration", dt);
        if (
          this.trajectory.begin(
            settings.integrator,
            this.bodies.data.fields,
            this.bodies.index,
            this.elapsed + i * dt,
            dt,
            settings.gravity,
          )
        )
          this.bodies.integrateAngularVelocities(dt);
        else this.bodies.integrateVelocities(dt, settings.gravity);
        this.bodies.enforceMotion();
        this.dispatch("motion", dt);
        if (ccd) yield* this.continuousMotion(dt, solverSettings);
        else yield { kind: "motion", dt };
        this.trajectory.finish(this.bodies.data.fields, this.bodies.index, dt);
        this.bodies.enforceMotion();
        this.dispatch("bounds", dt);
        this.sync();
        this.dispatch("collision", dt);
        if (i % temporal === 0 || (i + 1) % temporal === 0) {
          if (!settings.contactPersistence) this.contacts.invalidate();
          this.contacts.begin();
          this.colliders.detect(this.collect, settings.determinismMode === "ordered");
          this.contacts.end();
          this.measurements.manifoldBuilds++;
        } else {
          this.contacts.refresh(this.bodies.data.fields, settings.contactBreakingThreshold);
          this.measurements.anchorUpdates++;
        }
        this.dispatch("islands", dt);
        this.rebuildIslands();
        this.islands.synchronizeWake(this.bodies.index, this.bodies.data.fields);
        this.dispatch("constraints", dt);
        const trackedJoints = this.eventQueue ? this.getJointIds() : undefined;
        const jointCount = this.jointCount;
        if (this.joints.size) yield { kind: "distance", dt, iterations: settings.jointIterations };
        if (this.frames.size || this.customConstraints.size)
          this.recordSolve(
            this.rowSolver.solveJoints(
              this.frames,
              dt,
              solverSettings,
              this.previousDt ? dt / this.previousDt : 1,
              this.customConstraints,
            ),
          );
        this.recordSolve(
          this.solve(this.contacts, solverSettings, this.previousDt ? dt / this.previousDt : 1, dt),
        );
        this.bodies.enforceMotion();
        if (settings.boundsPolicy === "clamp" && settings.worldBounds)
          this.confineCenters(settings.worldBounds);
        this.invalidateQueries();
        this.previousDt = dt;
        if (this.jointCount !== jointCount) this.rebuildIslands();
        this.dispatch("after-substep", dt);
        this.dispatch("sleep", dt);
        if (!this.forceFields.timeDependent)
          this.islands.evaluate(
            this.joints,
            this.bodies.index,
            this.bodies.data.fields,
            settings,
            this.forceFields.size ? true : settings.gravity,
            dt,
            this.frames,
            this.customConstraints,
            this.kineticEnergyAt,
          );
        if (this.eventQueue)
          this.eventQueue.update(
            i,
            this.contacts,
            this.eventBody,
            this.getBodyIds().filter((id) => this.isBodySleeping(id)),
            trackedJoints?.filter((id) => !this.jointHandles.has(id)) ?? [],
            this.getOutsideBounds(),
          );
      }
      this.dispatch("synchronization", settings.timeStep);
      this.bodies.clearForces();
      this.elapsed += settings.timeStep;
      this.ticks++;
      this.dispatch("after-step", settings.timeStep);
      this.dispatch("events", settings.timeStep);
      this.eventQueue?.dispatch();
      this.phase = "idle";
      for (const e of this.retirements) this.retireExtension(e);
      this.retirements.clear();
    } catch (error) {
      this.phase = "faulted";
      throw error;
    } finally {
      this.tickSettings = undefined;
    }
  }
  /** Advance by wall-clock seconds. Dropped time is expressed in simulated seconds. */
  advance(seconds: number): AdvanceResult {
    this.requireIdle();
    nonnegative(seconds, "frame delta");
    const settings = this.configuration.resolve(),
      accepted = Math.min(seconds, settings.maxFrameDelta);
    if (settings.simulationMode === "manual")
      return {
        steps: 0,
        alpha: Math.max(0, Math.min(1, this.accumulator / settings.timeStep)),
        droppedTime: 0,
      };
    this.accumulator += accepted * settings.timeScale;
    let droppedTime = (seconds - accepted) * settings.timeScale,
      steps = 0;
    let dt = settings.timeStep;
    while (steps < settings.maxStepsPerFrame && this.accumulator + dt * 1e-12 >= dt) {
      this.step();
      this.accumulator = Math.max(0, this.accumulator - dt);
      steps++;
      dt = this.configuration.resolve().timeStep;
    }
    if (this.accumulator >= dt) {
      const excess = Math.floor(this.accumulator / dt) * dt;
      this.accumulator -= excess;
      droppedTime += excess;
    }
    return { steps, alpha: this.accumulator / dt, droppedTime };
  }
  get broadPhaseDescription() {
    this.colliders.policy.configure(this.effectiveSettings);
    return this.colliders.policy.description;
  }
  protected sync(): void {
    this.colliders.policy.configure(this.effectiveSettings);
    const f = this.bodies.data.fields;
    this.colliders.sync(this.bodies.index, f, this.wakeMaterialContacts);
    this.queryDirty = false;
  }
  private *continuousMotion(dt: number, settings: WorldSettings<V>): Generator<TickWork, void> {
    const profiles = this.motionQualities;
    if (settings.ccdMode !== "speculative" && !profiles.hasMode("speculative")) {
      yield* this.sweptMotion(dt, settings);
      return;
    }
    this.sync();
    const sweep = (this.sweep ??= {
        broadPhase: new LinearSweep(),
        impact: new ContactBatch(this.memory.columns(this.memory.settings.initialContactCapacity)),
      }),
      batch = sweep.impact;
    let safe = dt;
    batch.begin();
    sweep.broadPhase.first(
      this.colliders,
      this.bodies.index,
      this.bodies.data.fields,
      dt,
      this.bodies,
      settings,
      { global: settings.ccdMode, query: "speculative", qualities: profiles },
      (hit) => {
        if (hit.clamped) {
          safe = Math.min(safe, hit.time);
          return;
        }
        for (const point of hit.contacts) {
          const p = {
            ...point,
            restGap: settings.speculativeContactDistance + settings.ccdSlop,
            friction: 0,
            restitution: 0,
            depth: 0,
          };
          delete p.material;
          this.wakeKey(p.a);
          this.wakeKey(p.b);
          batch.touch(p, this.bodies.index, this.bodies.data.fields);
        }
      },
    );
    batch.end();
    this.predictionCount += batch.size;
    if (batch.size) this.recordSolve(this.solve(batch, settings, 0, dt));
    if (safe < dt) this.clampedTime += dt - safe;
    if (
      sweep.broadPhase.needsAngularSweep ||
      settings.ccdMode === "sweep" ||
      profiles.hasMode("sweep")
    )
      yield* this.sweptMotion(safe, settings);
    else if (safe > 0) yield { kind: "motion", dt: safe };
  }
  private *sweptMotion(dt: number, settings: WorldSettings<V>): Generator<TickWork, void> {
    const sweep = (this.sweep ??= {
      broadPhase: new LinearSweep(),
      impact: new ContactBatch(this.memory.columns(this.memory.settings.initialContactCapacity)),
    });
    let remaining = dt,
      events = 0;
    while (remaining > 0) {
      this.sync();
      const hit = sweep.broadPhase.first(
        this.colliders,
        this.bodies.index,
        this.bodies.data.fields,
        remaining,
        this.bodies,
        settings,
        { global: settings.ccdMode, query: "sweep", qualities: this.motionQualities },
      );
      if (!hit) {
        yield { kind: "motion", dt: remaining };
        return;
      }
      if (hit.time > 0) yield { kind: "motion", dt: hit.time };
      remaining -= hit.time;
      if (hit.clamped || events === settings.maxToiEvents) {
        this.clampedTime += remaining;
        return;
      }
      for (const point of hit.contacts) {
        this.wakeKey(point.a);
        this.wakeKey(point.b);
      }
      sweep.impact.begin();
      for (const point of hit.contacts)
        sweep.impact.touch(point, this.bodies.index, this.bodies.data.fields);
      sweep.impact.end();
      this.recordSolve(this.solve(sweep.impact, settings, 0, dt));
      this.bodies.enforceMotion();
      events++;
      this.impactCount++;
    }
  }
  protected row(body: BodyId): number {
    return this.bodies.row(this.entities.require(body));
  }
  private dispatch(stage: Stage, dt: number): void {
    this.timer?.enter(stage);
    this.schedule.run(stage, dt);
  }
  protected requireWritable(): void {
    if (this.phase === "worker" || this.phase === "faulted")
      throw new Error("Cannot change body state during " + this.phase);
  }
  private requireIdle(): void {
    if (this.phase !== "idle") throw new Error("Cannot step a world in phase " + this.phase);
  }
  private requireStructural(): void {
    if (this.phase !== "idle" && this.phase !== "commands")
      throw new Error("Defer structural edits while stepping");
  }
}
