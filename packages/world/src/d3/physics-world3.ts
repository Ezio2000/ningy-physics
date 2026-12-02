import { ContractError, type Disposable, type Entity, ValidationError } from "@ningy/physics-core";
import {
  ChangeTracker,
  ConfigurationStore,
  type ParameterChange,
  type ParameterMap,
  ParameterRegistry,
  type ParameterSchema,
  PresetRegistry,
  type SchemaPatch,
  type SchemaValues,
} from "@ningy/physics-config";
import {
  type ColliderStore3,
  ColliderStore3 as ColliderStoreClass,
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type ContactDispatcher3,
  ContactManager3,
  type RaycastHit3,
  type RaycastOptions,
  TreeBroadPhase3,
  collisionSchema,
  createDefaultDispatcher3,
  materialSchema,
  raycastColliders3,
  shouldCollide,
} from "@ningy/physics-collision";
import {
  ContactConstraintStore3,
  prepareContactConstraints3,
  storeContactImpulses3,
} from "@ningy/physics-constraints";
import {
  BODY_ALLOW_SLEEP,
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_KINEMATIC,
  BODY_STATIC,
  type BodyId,
  type BodyTypeName,
  type ForceField3,
  LOCK_ROTATION_X,
  LOCK_ROTATION_Y,
  LOCK_ROTATION_Z,
  RigidBodyStore3,
  bodySchema,
  bodyTypeCode,
  bodyTypeName,
  clearForces3,
  integratePositions3,
  integrateVelocities3,
  updateWorldInertias3,
} from "@ningy/physics-dynamics";
import { type System, SystemScheduler, World } from "@ningy/physics-ecs";
import { MassProperties3, accumulateMassProperties } from "@ningy/physics-geometry";
import { Matrix3, Quaternion, Vector3 } from "@ningy/physics-math";
import { type ContactSolver3, SequentialImpulseSolver3, solverSchema } from "@ningy/physics-solver";
import { type Clock, defaultClock } from "../shared/clock.js";
import { BUILTIN_PRESETS } from "../shared/presets.js";
import { FixedTimestep } from "../shared/timestep/fixed-timestep.js";
import { sleepSchema, worldSchema } from "../shared/world-schema.js";
import {
  type BodyDescriptor3,
  type ColliderDescriptor3,
  type ColliderId,
  type QuaternionInput,
  type Vector3Input,
  toQuaternion,
  toVector3,
} from "./descriptors3.js";
import {
  ContactBegan3,
  ContactEnded3,
  type ContactEvent3,
  Collider3,
  RigidBody3,
} from "./components3.js";
import { UnionFind } from "./island/union-find.js";
import { STAGE } from "./pipeline/stages3.js";

/** World-level configuration accepted by the constructor and `configure`. */
export interface WorldConfiguration3 extends SchemaPatch<typeof worldSchema.parameters> {
  readonly solver?: SchemaPatch<typeof solverSchema.parameters>;
  readonly collision?: SchemaPatch<typeof collisionSchema.parameters>;
  readonly sleep?: SchemaPatch<typeof sleepSchema.parameters>;
  readonly body?: SchemaPatch<typeof bodySchema.parameters>;
  readonly material?: SchemaPatch<typeof materialSchema.parameters>;
}

export interface WorldOptions3 extends WorldConfiguration3 {
  /** Presets applied before the explicit configuration. */
  readonly preset?: string | readonly string[];
  /** Millisecond clock for statistics; defaults to the platform's high-resolution timer. */
  readonly clock?: Clock;
  /** Shares an existing ECS world (multi-system setups); a private one is created otherwise. */
  readonly ecs?: World;
}

/** Counters refreshed after every simulation step. */
export interface WorldStatistics3 {
  bodyCount: number;
  awakeBodyCount: number;
  colliderCount: number;
  contactCount: number;
  touchingContactCount: number;
  constraintCount: number;
  islandCount: number;
  stepCount: number;
  /** Wall time of the last simulation step in milliseconds. */
  stepTime: number;
}

/** Systems that `configureSystem` can address. */
export type ConfigurableSystem3 = "solver" | "collision" | "sleep";

const SYSTEM_SCHEMAS = {
  solver: solverSchema,
  collision: collisionSchema,
  sleep: sleepSchema,
} as const;

const ALL_SCHEMAS = [
  worldSchema,
  sleepSchema,
  solverSchema,
  collisionSchema,
  bodySchema,
  materialSchema,
];

/**
 * 3D physics world (Facade). Owns the ECS world whose entities are bodies
 * and colliders, the configuration store, the domain stores, the broad
 * phase, contacts and the solver, and runs the simulation pipeline.
 *
 * The pipeline is a set of ECS systems ordered by name constraints (see
 * {@link STAGE}); extensions add stages with `pipeline.add` and declare
 * where they run with `after` / `before`.
 *
 * All public methods validate their inputs (handles, numbers, rotations);
 * internal stages trust the established invariants.
 */
export class PhysicsWorld3D implements Disposable {
  readonly ecs: World;
  readonly configuration: ConfigurationStore;
  readonly bodies = new RigidBodyStore3();
  readonly colliders: ColliderStore3 = new ColliderStoreClass();
  readonly broadPhase = new TreeBroadPhase3();
  readonly contacts: ContactManager3;
  readonly pipeline = new SystemScheduler();
  readonly forceFields: ForceField3[] = [];
  readonly statistics: WorldStatistics3 = {
    bodyCount: 0,
    awakeBodyCount: 0,
    colliderCount: 0,
    contactCount: 0,
    touchingContactCount: 0,
    constraintCount: 0,
    islandCount: 0,
    stepCount: 0,
    stepTime: 0,
  };

  private readonly dispatcher: ContactDispatcher3;
  private readonly constraints = new ContactConstraintStore3();
  private readonly solver: ContactSolver3 = new SequentialImpulseSolver3();
  private readonly timestep = new FixedTimestep();
  private readonly tracker: ChangeTracker;
  private readonly unsubscribe: () => void;
  private readonly islands = new UnionFind();
  /** Per-island minimum sleep time, indexed by union-find root. */
  private minSleep = new Float64Array(256);
  private readonly bodyColliders = new Map<Entity, Entity[]>();
  private readonly bodyGroups = new Map<Entity, string>();
  private readonly gravity = new Vector3();
  private readonly clock: Clock;
  private bodyVersion = -1;
  private dt = 0;
  private stepping = false;
  private destroyingBody: Entity | undefined;
  private disposed = false;
  private world!: SchemaValues<typeof worldSchema.parameters>;
  private solverSettings!: SchemaValues<typeof solverSchema.parameters>;
  private collision!: SchemaValues<typeof collisionSchema.parameters>;
  private sleep!: SchemaValues<typeof sleepSchema.parameters>;
  private material!: SchemaValues<typeof materialSchema.parameters>;

  constructor(options: WorldOptions3 = {}) {
    const registry = new ParameterRegistry();
    for (const schema of ALL_SCHEMAS) registry.register(schema);
    const presets = new PresetRegistry();
    for (const preset of BUILTIN_PRESETS) presets.register(preset);
    this.configuration = new ConfigurationStore(registry, presets);
    this.tracker = new ChangeTracker(this.configuration);
    const { preset, clock, ecs, ...configuration } = options;
    this.clock = clock ?? defaultClock();
    this.ecs = ecs ?? new World();
    this.ecs.registerStorage(RigidBody3, this.bodies);
    this.ecs.registerStorage(Collider3, this.colliders);
    this.bodies.onRemove = (_row, entity) => this.releaseBody(entity);
    this.colliders.onRemove = (row, entity) => this.releaseCollider(row, entity);
    this.dispatcher = createDefaultDispatcher3();
    this.contacts = new ContactManager3(this.colliders, this.broadPhase, this.dispatcher);
    this.configuration.transaction(() => {
      if (preset !== undefined) this.configuration.applyPreset(preset);
      this.configure(configuration);
    });
    // Immediate-policy changes (e.g. density) take effect as soon as they commit.
    this.unsubscribe = this.configuration.observe((changes) => {
      if (!this.stepping) this.applyChanges(changes.filter((c) => c.update === "immediate"));
    });
    this.tracker.take();
    this.refreshSettings();
    this.broadPhase.margin = this.collision.aabbMargin;
    this.installStages();
  }

  get isDisposed(): boolean {
    return this.disposed;
  }

  /** Interpolation factor between the last two fixed steps, for rendering. */
  get interpolationAlpha(): number {
    return this.timestep.alpha;
  }

  /** Contacts that began touching during the last `step` / `simulate` call. */
  get contactBegan(): readonly ContactEvent3[] {
    return this.eventList(ContactBegan3);
  }

  /** Contacts that stopped touching during the last `step` / `simulate` call. */
  get contactEnded(): readonly ContactEvent3[] {
    return this.eventList(ContactEnded3);
  }

  // ---------------------------------------------------------------- bodies

  createBody(descriptor: BodyDescriptor3 = {}): BodyId {
    this.requireUsable();
    const type = descriptor.type ?? "dynamic";
    if (type !== "static" && type !== "kinematic" && type !== "dynamic") {
      throw new ValidationError("type", `unknown body type "${String(type)}"`);
    }
    const position = toVector3(descriptor.position ?? ZERO, "position");
    const orientation = toQuaternion(descriptor.orientation ?? IDENTITY, "orientation");
    const entity = this.ecs.spawn();
    const parameters = bodyParameters(descriptor);
    if (descriptor.group !== undefined) this.bodyGroups.set(entity, descriptor.group);
    if (Object.keys(parameters).length > 0) {
      this.configuration.set(bodySchema, parameters, { object: entity });
    }
    this.ecs.add(entity, RigidBody3, {
      type: bodyTypeCode(type),
      position,
      orientation,
      ...(descriptor.linearVelocity && type !== "static"
        ? { linearVelocity: toVector3(descriptor.linearVelocity, "linearVelocity") }
        : {}),
      ...(descriptor.angularVelocity && type !== "static"
        ? { angularVelocity: toVector3(descriptor.angularVelocity, "angularVelocity") }
        : {}),
      locks: lockBits(descriptor.lockRotation),
    });
    this.bodyColliders.set(entity, []);
    const row = this.bodies.rowOf(entity);
    this.refreshBodyParameters(row, entity);
    this.bodies.setMassProperties(row, EMPTY_MASS);
    return entity as BodyId;
  }

  /** Destroys a body and all of its colliders. */
  destroyBody(body: BodyId): void {
    this.requireUsable();
    this.requireBody(body);
    this.ecs.despawn(body);
  }

  hasBody(body: Entity): boolean {
    return this.bodies.has(body);
  }

  getBodyType(body: BodyId): BodyTypeName {
    return bodyTypeName(this.bodies.columns.type[this.requireBody(body)]!);
  }

  /** Body origin in world space. */
  getPosition(body: BodyId, out = new Vector3()): Vector3 {
    return this.bodies.getOrigin(this.requireBody(body), out);
  }

  getOrientation(body: BodyId, out = new Quaternion()): Quaternion {
    return out.fromArray(this.bodies.columns.orientation, this.requireBody(body) * 4);
  }

  /** Centre of mass in world space. */
  getCenterOfMass(body: BodyId, out = new Vector3()): Vector3 {
    return out.fromArray(this.bodies.columns.position, this.requireBody(body) * 3);
  }

  getLinearVelocity(body: BodyId, out = new Vector3()): Vector3 {
    return out.fromArray(this.bodies.columns.linearVelocity, this.requireBody(body) * 3);
  }

  getAngularVelocity(body: BodyId, out = new Vector3()): Vector3 {
    return out.fromArray(this.bodies.columns.angularVelocity, this.requireBody(body) * 3);
  }

  getMass(body: BodyId): number {
    return this.bodies.columns.mass[this.requireBody(body)]!;
  }

  isAwake(body: BodyId): boolean {
    return this.bodies.isAwake(this.requireBody(body));
  }

  /** Teleports the body origin; wakes the body. */
  setPosition(body: BodyId, position: Vector3Input): void {
    const row = this.requireBody(body);
    this.bodies.setOrigin(row, toVector3(position, "position", SCRATCH));
    this.wake(row);
    this.updateBodyColliders(body);
  }

  setOrientation(body: BodyId, orientation: QuaternionInput): void {
    const row = this.requireBody(body);
    this.bodies.setOrientation(row, toQuaternion(orientation, "orientation", SCRATCH_Q));
    this.wake(row);
    this.updateBodyColliders(body);
  }

  setLinearVelocity(body: BodyId, velocity: Vector3Input): void {
    const row = this.requireMovable(body);
    toVector3(velocity, "velocity", SCRATCH).toArray(this.bodies.columns.linearVelocity, row * 3);
    this.wake(row);
  }

  setAngularVelocity(body: BodyId, velocity: Vector3Input): void {
    const row = this.requireMovable(body);
    toVector3(velocity, "velocity", SCRATCH).toArray(this.bodies.columns.angularVelocity, row * 3);
    this.wake(row);
  }

  /** Accumulates a force for the next step, at a world point or the centre of mass. Dynamic bodies only. */
  applyForce(body: BodyId, force: Vector3Input, point?: Vector3Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.bodies.applyForce(
      row,
      toVector3(force, "force", SCRATCH),
      point && toVector3(point, "point", SCRATCH2),
    );
    this.wake(row);
  }

  applyTorque(body: BodyId, torque: Vector3Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.bodies.applyTorque(row, toVector3(torque, "torque", SCRATCH));
    this.wake(row);
  }

  applyImpulse(body: BodyId, impulse: Vector3Input, point?: Vector3Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.wake(row);
    this.bodies.applyImpulse(
      row,
      toVector3(impulse, "impulse", SCRATCH),
      point && toVector3(point, "point", SCRATCH2),
    );
  }

  applyAngularImpulse(body: BodyId, impulse: Vector3Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.wake(row);
    this.bodies.applyAngularImpulse(row, toVector3(impulse, "impulse", SCRATCH));
  }

  wakeUp(body: BodyId): void {
    this.wake(this.requireBody(body));
  }

  /** Puts a dynamic body to sleep immediately; it wakes again when disturbed. */
  putToSleep(body: BodyId): void {
    const row = this.requireBody(body);
    if (this.bodies.isDynamic(row)) this.bodies.setAwake(row, false);
  }

  /** Moves a body into a configuration group (or out of all groups with `undefined`). */
  setBodyGroup(body: BodyId, group: string | undefined): void {
    const row = this.requireBody(body);
    if (group === undefined) this.bodyGroups.delete(body);
    else this.bodyGroups.set(body, group);
    this.refreshBodyParameters(row, body);
  }

  // ------------------------------------------------------------- colliders

  createCollider(body: BodyId, descriptor: ColliderDescriptor3): ColliderId {
    this.requireUsable();
    this.requireBody(body);
    const shape = descriptor.shape;
    if (shape === undefined || typeof shape.computeAabb !== "function") {
      throw new ValidationError("shape", "expected a collision shape");
    }
    if (!this.dispatcher.supports(shape.type, shape.type)) {
      throw new ValidationError("shape", `shape type ${shape.type} has no contact generator`);
    }
    const localPosition = toVector3(descriptor.position ?? ZERO, "position");
    const localOrientation = toQuaternion(descriptor.orientation ?? IDENTITY, "orientation");
    const entity = this.ecs.spawn();
    const material = materialParameters(descriptor);
    if (Object.keys(material).length > 0) {
      this.configuration.set(materialSchema, material, { object: entity });
    }
    const values = this.configuration.resolve(materialSchema, { object: entity });
    this.ecs.add(entity, Collider3, {
      body,
      shape,
      localPosition,
      localOrientation,
      density: values.density,
      friction: values.friction,
      restitution: values.restitution,
      ...filterParameters(descriptor),
      isSensor: descriptor.isSensor === true,
    });
    this.bodyColliders.get(body)!.push(entity);
    const row = this.colliders.rowOf(entity);
    this.syncColliderBodyRows();
    this.colliders.columns.bodyRow[row] = this.bodies.rowOf(body);
    this.colliders.updatePose(row, this.bodies.columns);
    this.colliders.columns.proxy[row] = this.broadPhase.createProxy(
      this.colliders.columns.aabb,
      row * 6,
      entity,
    );
    this.recomputeMass(body);
    return entity as ColliderId;
  }

  destroyCollider(collider: ColliderId): void {
    this.requireUsable();
    if (!this.colliders.has(collider)) throw new RangeError(`Unknown collider ${collider}`);
    this.ecs.despawn(collider);
  }

  hasCollider(collider: Entity): boolean {
    return this.colliders.has(collider);
  }

  /** Body a collider is attached to. */
  getColliderBody(collider: ColliderId): BodyId {
    const row = this.colliders.rowOf(collider);
    if (row < 0) throw new RangeError(`Unknown collider ${collider}`);
    return this.colliders.columns.body[row]! as BodyId;
  }

  /** Colliders attached to a body. */
  getBodyColliders(body: BodyId): readonly ColliderId[] {
    this.requireBody(body);
    return this.bodyColliders.get(body)! as ColliderId[];
  }

  // --------------------------------------------------------- configuration

  /** Applies world-level configuration in one transaction. */
  configure(patch: WorldConfiguration3): void {
    const { solver, collision, sleep, body, material, ...worldValues } = patch;
    this.configuration.transaction(() => {
      this.configuration.set(worldSchema, worldValues);
      if (solver) this.configuration.set(solverSchema, solver);
      if (collision) this.configuration.set(collisionSchema, collision);
      if (sleep) this.configuration.set(sleepSchema, sleep);
      if (body) this.configuration.set(bodySchema, body);
      if (material) this.configuration.set(materialSchema, material);
    });
  }

  /** Replaces the active presets. */
  applyPreset(names: string | readonly string[]): void {
    this.configuration.applyPreset(names);
  }

  /** System-level overrides, which win over world-level values for that system. */
  configureSystem<S extends ConfigurableSystem3>(
    system: S,
    patch: SchemaPatch<(typeof SYSTEM_SCHEMAS)[S]["parameters"]>,
  ): void {
    const schema = SYSTEM_SCHEMAS[system];
    if (schema === undefined)
      throw new ValidationError("system", `unknown system "${String(system)}"`);
    // Each system name maps to its own schema; the union is narrowed by the map above.
    this.configuration.set(schema as ParameterSchema, patch as SchemaPatch<ParameterMap>, {
      system,
    });
  }

  configureBody(body: BodyId, patch: SchemaPatch<typeof bodySchema.parameters>): void {
    this.requireBody(body);
    this.configuration.set(bodySchema, patch, { object: body });
  }

  configureGroup(group: string, patch: SchemaPatch<typeof bodySchema.parameters>): void {
    this.configuration.set(bodySchema, patch, { group });
  }

  configureCollider(
    collider: ColliderId,
    patch: SchemaPatch<typeof materialSchema.parameters>,
  ): void {
    if (!this.colliders.has(collider)) throw new RangeError(`Unknown collider ${collider}`);
    this.configuration.set(materialSchema, patch, { object: collider });
  }

  // --------------------------------------------------------------- queries

  raycast(
    origin: Vector3Input,
    direction: Vector3Input,
    maxDistance: number,
    options?: RaycastOptions,
  ): (RaycastHit3 & { readonly body: BodyId; readonly collider: ColliderId }) | undefined {
    this.syncColliderBodyRows();
    return raycastColliders3(
      this.broadPhase,
      this.colliders,
      toVector3(origin, "origin"),
      toVector3(direction, "direction"),
      maxDistance,
      options,
    ) as (RaycastHit3 & { readonly body: BodyId; readonly collider: ColliderId }) | undefined;
  }

  /**
   * Visits colliders whose broad-phase (fat) bounds overlap the box
   * `[min, max]`; return false from `visit` to stop. Candidates may lie up to
   * the broad-phase margin outside the box.
   */
  queryAabb(min: Vector3Input, max: Vector3Input, visit: (collider: ColliderId) => boolean): void {
    const lo = toVector3(min, "min");
    const hi = toVector3(max, "max");
    const box = new Float64Array([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]);
    this.broadPhase.query(box, 0, (user) => visit(user as ColliderId));
  }

  // ------------------------------------------------------------ simulation

  /**
   * Advances simulated time by `frameDelta` seconds using fixed steps of
   * `timeStep` (each split into `substeps`). Returns the number of fixed
   * steps run. Contact events of all of them are available afterwards.
   */
  step(frameDelta: number): number {
    this.requireUsable();
    if (!Number.isFinite(frameDelta) || frameDelta < 0) {
      throw new ValidationError("frameDelta", "expected a non-negative finite number");
    }
    this.clearEvents();
    // The start of a step() call is a simulation boundary: pending changes
    // (time step, time scale, ...) must be visible to the accumulator.
    this.stageConfiguration();
    const w = this.world;
    const steps = this.timestep.advance(
      frameDelta,
      w.timeStep,
      w.timeScale,
      w.maxFrameDelta,
      w.maxStepsPerFrame,
    );
    for (let i = 0; i < steps; i++) this.runFixedStep();
    return steps;
  }

  /** Runs exactly one fixed step of `timeStep` (with its sub-steps), independent of the accumulator. */
  simulate(): void {
    this.requireUsable();
    this.clearEvents();
    this.stageConfiguration();
    this.runFixedStep();
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubscribe();
    this.tracker.dispose();
    this.bodies.dispose();
    this.colliders.dispose();
  }

  // ---------------------------------------------------------------- stages

  private installStages(): void {
    const stage = (name: string, after: readonly string[], run: () => void): System => ({
      name,
      after,
      run,
    });
    this.pipeline
      .add(stage(STAGE.configuration, [], () => this.stageConfiguration()))
      .add(stage(STAGE.forces, [STAGE.configuration], () => this.stageForces()))
      .add(stage(STAGE.integrateVelocities, [STAGE.forces], () => this.stageIntegrateVelocities()))
      .add(
        stage(STAGE.collisionBounds, [STAGE.integrateVelocities], () =>
          this.stageCollisionBounds(),
        ),
      )
      .add(stage(STAGE.broadPhase, [STAGE.collisionBounds], () => this.stageBroadPhase()))
      .add(stage(STAGE.narrowPhase, [STAGE.broadPhase], () => this.stageNarrowPhase()))
      .add(
        stage(STAGE.prepareConstraints, [STAGE.narrowPhase], () => this.stagePrepareConstraints()),
      )
      .add(
        stage(STAGE.solveVelocities, [STAGE.prepareConstraints], () => this.stageSolveVelocities()),
      )
      .add(
        stage(STAGE.integratePositions, [STAGE.solveVelocities], () =>
          this.stageIntegratePositions(),
        ),
      )
      .add(
        stage(STAGE.solvePositions, [STAGE.integratePositions], () => this.stageSolvePositions()),
      )
      .add(stage(STAGE.sleep, [STAGE.solvePositions], () => this.stageSleep()))
      .add(stage(STAGE.finalize, [STAGE.sleep], () => this.stageFinalize()));
  }

  private runFixedStep(): void {
    const start = this.clock();
    const substeps = this.world.substeps;
    const dt = this.world.timeStep / substeps;
    for (let i = 0; i < substeps; i++) {
      this.dt = dt;
      this.stepping = true;
      try {
        this.pipeline.run(this.ecs, dt);
      } finally {
        this.stepping = false;
      }
    }
    this.statistics.stepCount++;
    this.statistics.stepTime = this.clock() - start;
  }

  private stageConfiguration(): void {
    if (this.tracker.hasPending) this.applyChanges(this.tracker.take());
    this.refreshSettings();
    this.syncColliderBodyRows();
  }

  private stageForces(): void {
    for (const field of this.forceFields) field.apply(this.bodies, this.dt);
  }

  private stageIntegrateVelocities(): void {
    integrateVelocities3(this.bodies, this.gravity, this.dt);
  }

  private stageCollisionBounds(): void {
    const colliders = this.colliders;
    const c = colliders.columns;
    const b = this.bodies.columns;
    for (let row = 0; row < colliders.size; row++) {
      const body = c.bodyRow[row]!;
      if (b.type[body] === BODY_STATIC || (b.flags[body]! & BODY_AWAKE) === 0) continue;
      colliders.updatePose(row, b);
      this.broadPhase.moveProxy(c.proxy[row]!, c.aabb, row * 6);
    }
  }

  private stageBroadPhase(): void {
    const c = this.colliders.columns;
    const types = this.bodies.columns.type;
    this.contacts.findNewPairs((a, b) => {
      const bodyA = c.bodyRow[a]!;
      const bodyB = c.bodyRow[b]!;
      if (bodyA === bodyB) return false;
      if (types[bodyA] !== BODY_DYNAMIC && types[bodyB] !== BODY_DYNAMIC) return false;
      return shouldCollide(
        c.layer[a]!,
        c.mask[a]!,
        c.group[a]!,
        c.layer[b]!,
        c.mask[b]!,
        c.group[b]!,
      );
    });
  }

  private stageNarrowPhase(): void {
    const c = this.colliders.columns;
    const b = this.bodies.columns;
    const isMoving = (body: number) =>
      b.type[body] !== BODY_STATIC && (b.flags[body]! & BODY_AWAKE) !== 0;
    this.contacts.collide({
      speculativeDistance: this.collision.speculativeDistance,
      edgeAxisTolerance: this.collision.edgeAxisTolerance,
      contactMatchDistance: this.collision.contactMatchDistance,
      frictionCombine: this.material.frictionCombine,
      restitutionCombine: this.material.restitutionCombine,
      isActive: (rowA, rowB) => isMoving(c.bodyRow[rowA]!) || isMoving(c.bodyRow[rowB]!),
    });
    // A moving body touching a sleeping one wakes it before the solver runs.
    const contacts = this.contacts.contacts;
    const cc = contacts.columns;
    for (let row = 0; row < contacts.size; row++) {
      if ((cc.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      const bodyA = c.bodyRow[this.colliders.rowOf(cc.colliderA[row]! as Entity)]!;
      const bodyB = c.bodyRow[this.colliders.rowOf(cc.colliderB[row]! as Entity)]!;
      const awakeA = isMoving(bodyA);
      const awakeB = isMoving(bodyB);
      if (awakeA && !awakeB && b.type[bodyB] === BODY_DYNAMIC) this.bodies.setAwake(bodyB, true);
      if (awakeB && !awakeA && b.type[bodyA] === BODY_DYNAMIC) this.bodies.setAwake(bodyA, true);
    }
    this.flushContactEvents();
  }

  private stagePrepareConstraints(): void {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    prepareContactConstraints3(
      this.constraints,
      this.contacts.contacts,
      this.colliders,
      b,
      (row) => b.type[row] === BODY_DYNAMIC && (b.flags[row]! & BODY_AWAKE) !== 0,
      s.warmStarting ? s.warmStartFactor : 0,
    );
  }

  private stageSolveVelocities(): void {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    if (s.warmStarting) this.solver.warmStart(this.constraints, b);
    this.solver.solveVelocities(this.constraints, b, 1 / this.dt, s);
    this.solver.applyRestitution(this.constraints, b, s);
    storeContactImpulses3(this.constraints, this.contacts.contacts);
  }

  private stageIntegratePositions(): void {
    integratePositions3(this.bodies, this.dt);
  }

  private stageSolvePositions(): void {
    if (this.solverSettings.positionIterations === 0 || this.constraints.size === 0) return;
    this.solver.solvePositions(this.constraints, this.bodies.columns, this.solverSettings);
    updateWorldInertias3(this.bodies);
  }

  /**
   * Groups dynamic bodies connected by touching contacts into islands
   * (union-find) and puts an island to sleep when all its bodies have rested
   * for `timeToSleep`. An island containing any restless body is fully
   * awake, which also wakes sleeping bodies a moving body has reached.
   */
  private stageSleep(): void {
    const bodies = this.bodies;
    const b = bodies.columns;
    const n = bodies.size;
    const islands = this.islands;
    islands.reset(n);
    const c = this.colliders.columns;
    const cc = this.contacts.contacts.columns;
    for (let row = 0; row < this.contacts.contacts.size; row++) {
      if ((cc.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      const bodyA = c.bodyRow[this.colliders.rowOf(cc.colliderA[row]! as Entity)]!;
      const bodyB = c.bodyRow[this.colliders.rowOf(cc.colliderB[row]! as Entity)]!;
      if (b.type[bodyA] === BODY_DYNAMIC && b.type[bodyB] === BODY_DYNAMIC)
        islands.union(bodyA, bodyB);
    }
    const sleep = this.sleep;
    const linear = sleep.linearThreshold * sleep.linearThreshold;
    const angular = sleep.angularThreshold * sleep.angularThreshold;
    if (this.minSleep.length < n)
      this.minSleep = new Float64Array(Math.max(n, 2 * this.minSleep.length));
    const minSleep = this.minSleep;
    minSleep.fill(Infinity, 0, n);
    for (let row = 0; row < n; row++) {
      if (b.type[row] !== BODY_DYNAMIC) continue;
      if ((b.flags[row]! & BODY_AWAKE) !== 0) {
        const v = b.linearVelocity;
        const w = b.angularVelocity;
        const i = row * 3;
        const isResting =
          sleep.enabled &&
          (b.flags[row]! & BODY_ALLOW_SLEEP) !== 0 &&
          v[i]! * v[i]! + v[i + 1]! * v[i + 1]! + v[i + 2]! * v[i + 2]! < linear &&
          w[i]! * w[i]! + w[i + 1]! * w[i + 1]! + w[i + 2]! * w[i + 2]! < angular;
        b.sleepTime[row] = isResting ? b.sleepTime[row]! + this.dt : 0;
      }
      const root = islands.find(row);
      if (b.sleepTime[row]! < minSleep[root]!) minSleep[root] = b.sleepTime[row]!;
    }
    let awake = 0;
    let islandCount = 0;
    for (let row = 0; row < n; row++) {
      if (b.type[row] !== BODY_DYNAMIC) {
        if (b.type[row] === BODY_KINEMATIC) awake++;
        continue;
      }
      const root = islands.find(row);
      if (root === row) islandCount++;
      const shouldSleep = sleep.enabled && minSleep[root]! >= sleep.timeToSleep;
      const isAwake = bodies.isAwake(row);
      if (shouldSleep && isAwake) bodies.setAwake(row, false);
      else if (!shouldSleep && !isAwake) bodies.setAwake(row, true);
      if (!shouldSleep) awake++;
    }
    this.statistics.islandCount = islandCount;
    this.statistics.awakeBodyCount = awake;
  }

  private stageFinalize(): void {
    clearForces3(this.bodies);
    const s = this.statistics;
    s.bodyCount = this.bodies.size;
    s.colliderCount = this.colliders.size;
    s.contactCount = this.contacts.contacts.size;
    s.constraintCount = this.constraints.size;
    let touching = 0;
    const contacts = this.contacts.contacts;
    for (let row = 0; row < contacts.size; row++) if (contacts.isTouching(row)) touching++;
    s.touchingContactCount = touching;
  }

  // ---------------------------------------------------------- internals

  private refreshSettings(): void {
    const store = this.configuration;
    this.world = store.resolve(worldSchema);
    this.solverSettings = store.resolve(solverSchema, { system: "solver" });
    this.collision = store.resolve(collisionSchema, { system: "collision" });
    this.sleep = store.resolve(sleepSchema, { system: "sleep" });
    this.material = store.resolve(materialSchema);
    const g = this.world.gravity;
    this.gravity.set(g[0]!, g[1]!, g[2]!);
  }

  /** Applies committed configuration changes to the stores and caches they affect. */
  private applyChanges(changes: readonly ParameterChange[]): void {
    let allBodies = false;
    let allColliders = false;
    let rebuildBroadPhase = false;
    const bodies = new Set<Entity>();
    const groups = new Set<string>();
    const colliders = new Set<Entity>();
    for (const change of changes) {
      if (change.schema === bodySchema.id) {
        if (change.level === "object") bodies.add(change.target as Entity);
        else if (change.level === "group") groups.add(change.target as string);
        else allBodies = true;
      } else if (change.schema === materialSchema.id) {
        if (change.level === "object") colliders.add(change.target as Entity);
        else allColliders = true;
      } else if (change.schema === collisionSchema.id && change.key === "aabbMargin") {
        rebuildBroadPhase = true;
      }
    }
    for (let row = 0; row < this.bodies.size; row++) {
      const entity = this.bodies.entityAt(row);
      const group = this.bodyGroups.get(entity);
      if (allBodies || bodies.has(entity) || (group !== undefined && groups.has(group))) {
        this.refreshBodyParameters(row, entity);
      }
    }
    if (allColliders || colliders.size > 0) {
      const massDirty = new Set<Entity>();
      for (let row = 0; row < this.colliders.size; row++) {
        const entity = this.colliders.entityAt(row);
        if (!allColliders && !colliders.has(entity)) continue;
        if (this.refreshColliderMaterial(row, entity))
          massDirty.add(this.colliders.columns.body[row]! as Entity);
      }
      for (const body of massDirty) this.recomputeMass(body);
    }
    if (rebuildBroadPhase) this.rebuildBroadPhase();
  }

  private refreshBodyParameters(row: number, entity: Entity): void {
    const group = this.bodyGroups.get(entity);
    const values = this.configuration.resolve(bodySchema, {
      ...(group === undefined ? {} : { group }),
      object: entity,
    });
    const b = this.bodies.columns;
    b.linearDamping[row] = values.linearDamping;
    b.angularDamping[row] = values.angularDamping;
    b.gravityFactor[row] = values.gravityFactor;
    b.maxLinearSpeed[row] = values.maxLinearSpeed;
    b.maxAngularSpeed[row] = values.maxAngularSpeed;
    b.flags[row] = values.allowSleep
      ? b.flags[row]! | BODY_ALLOW_SLEEP
      : b.flags[row]! & ~BODY_ALLOW_SLEEP;
    if (!values.allowSleep && b.type[row] === BODY_DYNAMIC) this.bodies.setAwake(row, true);
  }

  /** Writes resolved material values; returns true when the density changed. */
  private refreshColliderMaterial(row: number, entity: Entity): boolean {
    const values = this.configuration.resolve(materialSchema, { object: entity });
    const c = this.colliders.columns;
    const densityChanged = c.density[row] !== values.density;
    c.density[row] = values.density;
    c.friction[row] = values.friction;
    c.restitution[row] = values.restitution;
    return densityChanged;
  }

  /** Combines the mass properties of a body's non-sensor colliders in its origin frame. */
  private recomputeMass(body: Entity): void {
    const row = this.bodies.rowOf(body);
    if (row < 0) return;
    const total = TOTAL_MASS.setZero();
    const c = this.colliders.columns;
    for (const collider of this.bodyColliders.get(body) ?? []) {
      const colliderRow = this.colliders.rowOf(collider);
      if (colliderRow < 0 || this.colliders.isSensor(colliderRow)) continue;
      this.colliders.shape(colliderRow).computeMassProperties(c.density[colliderRow]!, PART_MASS);
      LOCAL_Q.fromArray(c.localOrientation, colliderRow * 4);
      LOCAL_P.fromArray(c.localPosition, colliderRow * 3);
      accumulateMassProperties(total, PART_MASS, LOCAL_R.setFromQuaternion(LOCAL_Q), LOCAL_P);
    }
    this.bodies.setMassProperties(row, total);
  }

  private rebuildBroadPhase(): void {
    this.broadPhase.margin = this.collision.aabbMargin;
    const c = this.colliders.columns;
    for (let row = 0; row < this.colliders.size; row++) {
      this.broadPhase.destroyProxy(c.proxy[row]!);
      c.proxy[row] = this.broadPhase.createProxy(c.aabb, row * 6, this.colliders.entityAt(row));
    }
  }

  private updateBodyColliders(body: Entity): void {
    this.syncColliderBodyRows();
    const c = this.colliders.columns;
    for (const collider of this.bodyColliders.get(body) ?? []) {
      const row = this.colliders.rowOf(collider);
      this.colliders.updatePose(row, this.bodies.columns);
      this.broadPhase.moveProxy(c.proxy[row]!, c.aabb, row * 6);
    }
  }

  /** Re-derives collider → body rows after bodies were removed (rows swap). */
  private syncColliderBodyRows(): void {
    if (this.bodyVersion === this.bodies.version) return;
    this.bodyVersion = this.bodies.version;
    const c = this.colliders.columns;
    for (let row = 0; row < this.colliders.size; row++) {
      c.bodyRow[row] = this.bodies.rowOf(c.body[row]! as Entity);
    }
  }

  private releaseBody(body: Entity): void {
    this.destroyingBody = body;
    try {
      for (const collider of [...(this.bodyColliders.get(body) ?? [])]) {
        if (this.ecs.isAlive(collider)) this.ecs.despawn(collider);
      }
    } finally {
      this.destroyingBody = undefined;
    }
    this.bodyColliders.delete(body);
    this.bodyGroups.delete(body);
    this.configuration.dropObject(body);
  }

  private releaseCollider(row: number, collider: Entity): void {
    const c = this.colliders.columns;
    this.broadPhase.destroyProxy(c.proxy[row]!);
    this.contacts.removeContactsOf(collider);
    this.flushContactEvents();
    const body = c.body[row]! as Entity;
    const list = this.bodyColliders.get(body);
    if (list !== undefined) {
      const index = list.indexOf(collider);
      if (index >= 0) list.splice(index, 1);
    }
    this.configuration.dropObject(collider);
    if (body !== this.destroyingBody && this.bodies.has(body)) {
      this.wake(this.bodies.rowOf(body));
      this.recomputeMass(body);
    }
  }

  private flushContactEvents(): void {
    const c = this.colliders.columns;
    const bodyOf = (collider: Entity) => {
      const row = this.colliders.rowOf(collider);
      return (row >= 0 ? c.body[row]! : -1) as BodyId;
    };
    const began = this.ecs.events(ContactBegan3);
    for (const event of this.contacts.beginEvents) {
      began.send({
        ...event,
        bodyA: bodyOf(event.colliderA),
        bodyB: bodyOf(event.colliderB),
      } as ContactEvent3);
    }
    const ended = this.ecs.events(ContactEnded3);
    for (const event of this.contacts.endEvents) {
      ended.send({
        ...event,
        bodyA: bodyOf(event.colliderA),
        bodyB: bodyOf(event.colliderB),
      } as ContactEvent3);
    }
    this.contacts.beginEvents.length = 0;
    this.contacts.endEvents.length = 0;
  }

  private clearEvents(): void {
    this.ecs.events(ContactBegan3).clear();
    this.ecs.events(ContactEnded3).clear();
  }

  private eventList(type: typeof ContactBegan3): ContactEvent3[] {
    const list: ContactEvent3[] = [];
    this.ecs.events(type).forEach((event) => list.push(event));
    return list;
  }

  private wake(row: number): void {
    if (this.bodies.columns.type[row] !== BODY_STATIC) this.bodies.setAwake(row, true);
  }

  private requireBody(body: Entity): number {
    const row = this.bodies.rowOf(body);
    if (row < 0) throw new RangeError(`Unknown body ${body}`);
    return row;
  }

  private requireMovable(body: Entity): number {
    const row = this.requireBody(body);
    if (this.bodies.columns.type[row] === BODY_STATIC) {
      throw new ValidationError("body", "static bodies cannot be given a velocity");
    }
    return row;
  }

  private requireUsable(): void {
    if (this.disposed) throw new ContractError("The physics world has been disposed");
    if (this.stepping)
      throw new ContractError("Structural changes during a step must use world.ecs.commands");
  }
}

function bodyParameters(descriptor: BodyDescriptor3): SchemaPatch<typeof bodySchema.parameters> {
  const result: Record<string, unknown> = {};
  for (const key of Object.keys(bodySchema.parameters)) {
    const value = (descriptor as Record<string, unknown>)[key];
    if (value !== undefined) result[key] = value;
  }
  return result as SchemaPatch<typeof bodySchema.parameters>;
}

function materialParameters(
  descriptor: ColliderDescriptor3,
): SchemaPatch<typeof materialSchema.parameters> {
  const result: Record<string, number> = {};
  if (descriptor.density !== undefined) result.density = descriptor.density;
  if (descriptor.friction !== undefined) result.friction = descriptor.friction;
  if (descriptor.restitution !== undefined) result.restitution = descriptor.restitution;
  return result;
}

function filterParameters(descriptor: ColliderDescriptor3): {
  layer?: number;
  mask?: number;
  group?: number;
} {
  const result: { layer?: number; mask?: number; group?: number } = {};
  const check = (value: number | undefined, path: string, min: number, max: number) => {
    if (value === undefined) return undefined;
    if (!Number.isInteger(value) || value < min || value > max) {
      throw new ValidationError(path, `expected an integer in [${min}, ${max}]`);
    }
    return value;
  };
  const layer = check(descriptor.layer, "layer", 0, 0xffffffff);
  const mask = check(descriptor.mask, "mask", 0, 0xffffffff);
  const group = check(descriptor.group, "group", -0x80000000, 0x7fffffff);
  if (layer !== undefined) result.layer = layer;
  if (mask !== undefined) result.mask = mask;
  if (group !== undefined) result.group = group;
  return result;
}

function lockBits(lock: BodyDescriptor3["lockRotation"]): number {
  if (lock === undefined || lock === false) return 0;
  if (lock === true) return LOCK_ROTATION_X | LOCK_ROTATION_Y | LOCK_ROTATION_Z;
  return (
    (lock.x ? LOCK_ROTATION_X : 0) | (lock.y ? LOCK_ROTATION_Y : 0) | (lock.z ? LOCK_ROTATION_Z : 0)
  );
}

/** Module-private temporaries; never escape a method call. */
const ZERO = Object.freeze([0, 0, 0] as const);
const IDENTITY = Object.freeze([0, 0, 0, 1] as const);
const EMPTY_MASS = new MassProperties3();
const TOTAL_MASS = new MassProperties3();
const PART_MASS = new MassProperties3();
const LOCAL_Q = new Quaternion();
const LOCAL_P = new Vector3();
const LOCAL_R = new Matrix3();
const SCRATCH = new Vector3();
const SCRATCH2 = new Vector3();
const SCRATCH_Q = new Quaternion();
