import {
  refreshContactArms,
  witnessSeparation,
  type ContactPose,
} from "@ningy/physics-constraints";
import { hasOwnKey, nonnegative, type Handle, type SparseIndex } from "@ningy/physics-core";
import { World, type EntityId, type ComponentStorage } from "@ningy/physics-ecs";
import {
  LinearSweep,
  type SweepMotion,
  type ColliderStore,
  type ContactGeometry,
  type RayHit,
} from "@ningy/physics-collision";
import type { BodyParameters } from "@ningy/physics-dynamics";
import {
  ContactBatch,
  DistanceConstraints,
  type DistanceParameters,
} from "@ningy/physics-constraints";
import { solveDistances, type SolverSettings } from "@ningy/physics-solver";
import {
  WorldConfiguration,
  type WorldOptions,
  type WorldPreset,
  type WorldSettings,
} from "./world-config.js";

declare const bodyKind: unique symbol;
export type BodyId = EntityId & { readonly [bodyKind]: true };
export type JointId = Handle<"distance-joint">;
export interface DistanceJointOptions extends DistanceParameters {
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
}
export type Stage = "before-step" | "before-substep" | "after-substep" | "after-step";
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
  readonly penetrationBeforeProjection: number;
  readonly penetration: number;
  readonly normalImpulse: number;
  readonly sensor: boolean;
}

interface RigidStore<V, State, Inertia, Spin> extends ComponentStorage {
  readonly data: {
    readonly fields: SweepMotion &
      ContactPose & {
        readonly x: Float64Array;
        readonly y: Float64Array;
        readonly z?: Float64Array;
        readonly gravityFactor: Float64Array;
      };
  };
  readonly index: SparseIndex;
  row(key: number): number;
  predictOrientation(row: number, time: number, out: Float64Array): void;
  angularSweepBound(row: number, dt: number): number;
  inverseInertia(row: number): Inertia;
  angularMomentum(row: number): Spin;
  applyTorque(row: number, torque: Spin): void;
  applyAngularImpulse(row: number, impulse: Spin): void;
  state(row: number): State;
  configure(row: number, patch: BodyParameters): void;
  integrateVelocities(dt: number, gravity: V): void;
  integratePositions(dt: number): void;
  clearForces(): void;
  applyForce(row: number, force: V, offset?: V): void;
  applyImpulse(row: number, impulse: V, offset?: V): void;
}
interface QueryColliders<V> extends ColliderStore {
  raycast(origin: V, direction: V, maxDistance?: number, mask?: number): RayHit | undefined;
}

/** Shared clock and lifecycle. Dimensional storage and numerical kernels are supplied by each concrete world. */
export abstract class PhysicsWorld<V extends readonly number[], Definition, State, Inertia, Spin> {
  readonly configuration: WorldConfiguration<V>;
  protected readonly entities = new World();
  protected readonly contacts = new ContactBatch();
  private readonly joints = new DistanceConstraints<"distance-joint">();
  protected abstract readonly bodies: RigidStore<V, State, Inertia, Spin>;
  protected abstract readonly colliders: QueryColliders<V>;
  private readonly stages: Record<Stage, readonly ((dt: number) => void)[]> = {
    "before-step": [],
    "before-substep": [],
    "after-substep": [],
    "after-step": [],
  };
  private phase: "idle" | "commands" | "stepping" | "faulted" = "idle";
  private accumulator = 0;
  private elapsed = 0;
  private ticks = 0;
  private previousDt = 0;
  private tickSettings: WorldSettings<V> | undefined;
  protected get effectiveSettings(): WorldSettings<V> {
    return this.tickSettings ?? this.configuration.resolve();
  }
  private sweep: { broadPhase: LinearSweep; impact: ContactBatch } | undefined;
  private impactCount = 0;
  private clampedTime = 0;
  private readonly collect = (contact: Readonly<ContactGeometry>): void =>
    this.contacts.touch(contact, this.bodies.index, this.bodies.data.fields);

  protected constructor(gravity: V, options: WorldOptions<V>) {
    this.configuration = new WorldConfiguration(gravity, options);
  }
  protected abstract insert(key: number, options: Definition): void;
  protected abstract solve(batch: ContactBatch, settings: SolverSettings, dtRatio: number): void;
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
      this.insert(entity.index, options);
    } catch (error) {
      this.entities.destroy(entity);
      throw error;
    }
    return entity as BodyId;
  }
  destroyBody(body: BodyId): void {
    this.requireStructural();
    const key = this.entities.require(body);
    this.contacts.forget(key);
    this.joints.forget(key);
    this.entities.destroy(body);
  }
  hasBody(body: BodyId): boolean {
    return this.entities.has(body);
  }
  get jointCount(): number {
    return this.joints.size;
  }
  createDistanceJoint(options: DistanceJointOptions): JointId {
    this.requireStructural();
    const a = this.row(options.bodyA),
      b = this.row(options.bodyB),
      f = this.bodies.data.fields;
    const rest = Math.hypot(f.x[b]! - f.x[a]!, f.y[b]! - f.y[a]!, f.z ? f.z[b]! - f.z[a]! : 0);
    return this.joints.create(options.bodyA.index, options.bodyB.index, rest, options);
  }
  hasJoint(id: JointId): boolean {
    return this.joints.has(id);
  }
  configureJoint(id: JointId, patch: DistanceParameters): void {
    this.joints.configure(id, patch);
  }
  jointForce(id: JointId): number {
    return this.joints.reactionForce(id);
  }
  destroyJoint(id: JointId): void {
    this.requireStructural();
    this.joints.destroy(id);
  }
  getBody(body: BodyId): State {
    return this.bodies.state(this.row(body));
  }
  getBodyIds(): BodyId[] {
    const index = this.bodies.index;
    return Array.from(
      { length: index.size },
      (_, row) => this.entities.entityAt(index.keyAt(row)) as BodyId,
    );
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
    this.bodies.applyTorque(this.row(body), torque);
  }
  applyAngularImpulse(body: BodyId, impulse: Spin): void {
    this.bodies.applyAngularImpulse(this.row(body), impulse);
  }
  maxJointError(): number {
    const j = this.joints.data.fields,
      f = this.bodies.data.fields;
    let max = 0;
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
    this.bodies.applyForce(this.row(body), force, offset);
  }
  applyImpulse(body: BodyId, impulse: V, offset?: V): void {
    this.bodies.applyImpulse(this.row(body), impulse, offset);
  }
  configureBody(body: BodyId, patch: BodyParameters): void {
    this.bodies.configure(this.row(body), patch);
  }
  configure(options: WorldOptions<V>): void {
    this.configuration.update(options);
  }
  configureSystem(system: "solver", patch: Partial<SolverSettings>): void {
    this.configuration.configureSystem(system, patch);
  }
  applyPreset(name: WorldPreset): void {
    this.configuration.applyPreset(name);
  }
  /** Queue a structural edit for the start of the next fixed tick. */
  defer(command: () => void): void {
    this.entities.defer(command);
  }
  on(stage: Stage, listener: (dt: number) => void): () => void {
    if (!hasOwnKey(this.stages, stage)) throw new RangeError("Unknown simulation stage");
    const registration = (dt: number) => listener(dt);
    this.stages[stage] = [...this.stages[stage], registration];
    return () => {
      this.stages[stage] = this.stages[stage].filter((f) => f !== registration);
    };
  }
  raycast(
    origin: V,
    direction: V,
    maxDistance = Infinity,
    mask = 0xffffffff,
  ): WorldRayHit | undefined {
    this.sync();
    const hit = this.colliders.raycast(origin, direction, maxDistance, mask);
    return hit
      ? { body: this.entities.entityAt(hit.key) as BodyId, distance: hit.distance }
      : undefined;
  }
  /** Snapshot of the latest substep's manifold values. Reading this allocates caller-owned values. */
  getContacts(): WorldContact<V>[] {
    const f = this.contacts.data.fields,
      result: WorldContact<V>[] = [];
    const motion = this.bodies.data.fields;
    for (let i = 0; i < this.contacts.size; i++) {
      const a = this.bodies.row(f.keyA[i]!),
        b = this.bodies.row(f.keyB[i]!);
      refreshContactArms(f, i, motion, a, b);
      const separation = witnessSeparation(f, i, motion, a, b);
      result.push({
        a: this.entities.entityAt(f.keyA[i]!) as BodyId,
        b: this.entities.entityAt(f.keyB[i]!) as BodyId,
        feature: f.feature[i]!,
        pointA: this.vector(
          motion.x[a]! + f.rax[i]!,
          motion.y[a]! + f.ray[i]!,
          (motion.z?.[a] ?? 0) + f.raz[i]!,
        ),
        pointB: this.vector(
          motion.x[b]! + f.rbx[i]!,
          motion.y[b]! + f.rby[i]!,
          (motion.z?.[b] ?? 0) + f.rbz[i]!,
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
  /** Execute one configured tick, independent of wall time. */
  step(): void {
    this.requireIdle();
    const settings = this.configuration.resolve(),
      dt = settings.timeStep / settings.substeps;
    try {
      this.tickSettings = settings;
      this.phase = "commands";
      this.entities.flush();
      this.phase = "stepping";
      this.impactCount = 0;
      this.clampedTime = 0;
      this.dispatch("before-step", settings.timeStep);
      for (let i = 0; i < settings.substeps; i++) {
        this.dispatch("before-substep", dt);
        this.bodies.integrateVelocities(dt, settings.gravity);
        if (settings.ccdMode === "sweep") this.integrateSwept(dt, settings);
        else this.bodies.integratePositions(dt);
        this.sync();
        this.contacts.begin();
        this.colliders.detect(this.collect);
        this.contacts.end();
        this.solve(this.contacts, settings, this.previousDt ? dt / this.previousDt : 1);
        if (this.joints.size)
          solveDistances(
            this.joints,
            this.bodies.index,
            this.bodies.data.fields,
            dt,
            settings.jointIterations,
          );
        this.previousDt = dt;
        this.dispatch("after-substep", dt);
      }
      this.bodies.clearForces();
      this.elapsed += settings.timeStep;
      this.ticks++;
      this.dispatch("after-step", settings.timeStep);
      this.phase = "idle";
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
  private sync(): void {
    const f = this.bodies.data.fields;
    this.colliders.sync(this.bodies.index, f);
  }
  private integrateSwept(dt: number, settings: WorldSettings<V>): void {
    const sweep = (this.sweep ??= { broadPhase: new LinearSweep(), impact: new ContactBatch() });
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
      );
      if (!hit) {
        this.bodies.integratePositions(remaining);
        return;
      }
      if (hit.time > 0) this.bodies.integratePositions(hit.time);
      remaining -= hit.time;
      if (hit.clamped || events === settings.maxToiEvents) {
        this.clampedTime += remaining;
        return;
      }
      sweep.impact.begin();
      for (const point of hit.contacts)
        sweep.impact.touch(point, this.bodies.index, this.bodies.data.fields);
      sweep.impact.end();
      this.solve(sweep.impact, settings, 0);
      events++;
      this.impactCount++;
    }
  }
  private row(body: BodyId): number {
    return this.bodies.row(this.entities.require(body));
  }
  private dispatch(stage: Stage, dt: number): void {
    for (const listener of this.stages[stage]) listener(dt);
  }
  private requireIdle(): void {
    if (this.phase !== "idle") throw new Error("Cannot step a world in phase " + this.phase);
  }
  private requireStructural(): void {
    if (this.phase !== "idle" && this.phase !== "commands")
      throw new Error("Defer structural edits while stepping");
  }
}
