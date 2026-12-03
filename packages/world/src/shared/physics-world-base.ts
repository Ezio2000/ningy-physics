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
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type CollideOptions,
  type ContactEvent,
  type ContactManagerState,
  TreeBroadPhase,
  collisionSchema,
  materialSchema,
  shouldCollide,
} from "@ningy/physics-collision";
import {
  BODY_ALLOW_SLEEP,
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_KINEMATIC,
  BODY_STATIC,
  type BodyId,
  type BodyTypeName,
  bodySchema,
  bodyTypeName,
} from "@ningy/physics-dynamics";
import {
  type ComponentType,
  type EventType,
  type System,
  SystemScheduler,
  World,
} from "@ningy/physics-ecs";
import {
  JOINT_COLLIDE_CONNECTED,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
} from "@ningy/physics-constraints";
import { solverSchema } from "@ningy/physics-solver";
import { type Clock, defaultClock } from "./clock.js";
import { UnionFind } from "./island/union-find.js";
import { STAGE } from "./pipeline/stages.js";
import { BUILTIN_PRESETS } from "./presets.js";
import { FixedTimestep } from "./timestep/fixed-timestep.js";
import {
  type PhysicsWorldState,
  WORLD_STATE_FORMAT,
  WORLD_STATE_VERSION,
  type WorldStateExtension,
  checkWorldStateHeader,
  isTrusted,
  markTrusted,
} from "./state/world-state.js";
import {
  type JointLimits,
  type JointMotor,
  type JointSpring,
  validateLimits,
  validateMotor,
  validateSpring,
} from "./joint-options.js";
import { sleepSchema, worldSchema } from "./world-schema.js";

declare const colliderBrand: unique symbol;

/** Identity of a collider; colliders are ECS entities like bodies. */
export type ColliderId = Entity & { readonly [colliderBrand]: true };

declare const jointBrand: unique symbol;

/** Identity of a joint; joints are ECS entities like bodies and colliders. */
export type JointId = Entity & { readonly [jointBrand]: true };

/** Body store features the dimension-independent world logic uses. */
export interface WorldBodyStore {
  readonly size: number;
  readonly version: number;
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  readonly columns: {
    readonly type: Uint8Array;
    readonly flags: Uint8Array;
    readonly sleepTime: Float64Array;
    readonly mass: Float64Array;
    readonly linearDamping: Float64Array;
    readonly angularDamping: Float64Array;
    readonly gravityFactor: Float64Array;
    readonly maxLinearSpeed: Float64Array;
    readonly maxAngularSpeed: Float64Array;
  };
  has(entity: Entity): boolean;
  rowOf(entity: Entity): number;
  entityAt(row: number): Entity;
  isAwake(row: number): boolean;
  isDynamic(row: number): boolean;
  setAwake(row: number, isAwake: boolean): void;
  dispose(): void;
}

/** Collider store features the dimension-independent world logic uses. */
export interface WorldColliderStore<TBodyColumns> {
  readonly size: number;
  readonly version: number;
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  readonly columns: {
    readonly body: Float64Array;
    readonly bodyRow: Int32Array;
    readonly proxy: Int32Array;
    readonly aabb: Float64Array;
    readonly density: Float64Array;
    readonly friction: Float64Array;
    readonly restitution: Float64Array;
    readonly layer: Uint32Array;
    readonly mask: Uint32Array;
    readonly group: Int32Array;
  };
  has(entity: Entity): boolean;
  rowOf(entity: Entity): number;
  entityAt(row: number): Entity;
  isSensor(row: number): boolean;
  updatePose(row: number, bodies: TBodyColumns): void;
  dispose(): void;
}

/** Joint store features the world logic uses; `JointStore2` and `JointStore3` satisfy it. */
export interface WorldJointStore {
  readonly size: number;
  readonly version: number;
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  readonly columns: {
    readonly type: Uint8Array;
    readonly flags: Uint8Array;
    readonly bodyA: Float64Array;
    readonly bodyB: Float64Array;
    readonly rowA: Int32Array;
    readonly rowB: Int32Array;
    readonly lower: Float64Array;
    readonly upper: Float64Array;
    readonly motorSpeed: Float64Array;
    readonly maxMotorForce: Float64Array;
    readonly hertz: Float64Array;
    readonly dampingRatio: Float64Array;
  };
  has(entity: Entity): boolean;
  rowOf(entity: Entity): number;
  dispose(): void;
}

/** Contact lifecycle features the world logic uses; both contact managers satisfy it. */
export interface WorldContacts {
  readonly beginEvents: ContactEvent[];
  readonly endEvents: ContactEvent[];
  readonly contacts: {
    readonly size: number;
    readonly columns: {
      readonly flags: Uint8Array;
      readonly colliderA: Float64Array;
      readonly colliderB: Float64Array;
    };
  };
  findNewPairs(canCollide: (rowA: number, rowB: number) => boolean): void;
  collide(options: CollideOptions): void;
  removeContactsOf(collider: Entity): void;
  removeContactsWhere(predicate: (colliderA: Entity, colliderB: Entity) => boolean): void;
  saveState(): ContactManagerState;
  loadState(state: ContactManagerState): void;
}

/** Payload of contact begin / end events. */
export interface ContactEventData {
  readonly colliderA: ColliderId;
  readonly colliderB: ColliderId;
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
  readonly isSensor: boolean;
}

/** Counters refreshed after every simulation step. */
export interface WorldStatistics {
  bodyCount: number;
  awakeBodyCount: number;
  colliderCount: number;
  jointCount: number;
  contactCount: number;
  touchingContactCount: number;
  constraintCount: number;
  islandCount: number;
  /** Bodies moved back to a time of impact by continuous collision in the last sub-step. */
  continuousBodyCount: number;
  stepCount: number;
  /** Wall time of the last simulation step in milliseconds. */
  stepTime: number;
}

/** World-level configuration shared by 2D and 3D worlds (gravity is dimension-specific). */
export interface WorldConfigurationBase extends Omit<
  SchemaPatch<typeof worldSchema.parameters>,
  "gravity"
> {
  readonly solver?: SchemaPatch<typeof solverSchema.parameters>;
  readonly collision?: SchemaPatch<typeof collisionSchema.parameters>;
  readonly sleep?: SchemaPatch<typeof sleepSchema.parameters>;
  readonly body?: SchemaPatch<typeof bodySchema.parameters>;
  readonly material?: SchemaPatch<typeof materialSchema.parameters>;
}

export interface WorldOptionsBase {
  /** Presets applied before the explicit configuration. */
  readonly preset?: string | readonly string[];
  /** Millisecond clock for statistics; defaults to the platform's high-resolution timer. */
  readonly clock?: Clock;
  /** Shares an existing ECS world; a private one is created otherwise. */
  readonly ecs?: World;
}

/** Systems that `configureSystem` can address. */
export type ConfigurableSystem = "solver" | "collision" | "sleep";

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

/** Dimension-specific parts a concrete world hands to the base. */
export interface WorldSetup<TBodies, TColliders, TContacts, TJoints> {
  readonly dimension: 2 | 3;
  readonly bodies: TBodies;
  readonly colliders: TColliders;
  readonly joints: TJoints;
  readonly bodyComponent: ComponentType;
  readonly colliderComponent: ComponentType;
  readonly jointComponent: ComponentType;
  readonly createContacts: (colliders: TColliders, broadPhase: TreeBroadPhase) => TContacts;
  readonly began: EventType<ContactEventData>;
  readonly ended: EventType<ContactEventData>;
}

/**
 * Dimension-independent physics world (Facade + Template Method).
 *
 * Owns the ECS world whose entities are bodies, colliders and joints, the
 * layered configuration, the broad phase, contacts, the joint graph (body →
 * joints, collision filtering between jointed bodies, islands and waking
 * across joints), fixed time stepping, sleeping, events and statistics.
 * Concrete 2D and 3D worlds provide the stores, contact manager and the
 * kernels that depend on the dimension (force fields, integration,
 * constraint preparation and solving, mass properties, the rest test)
 * through the abstract hooks, and the pose-dependent public API.
 *
 * The pipeline is a set of ECS systems ordered by name constraints (see
 * {@link STAGE}); extensions add stages with `pipeline.add`. Structural
 * changes that stages queue on `ecs.commands` apply after the whole
 * pipeline run (one substep), never between stages.
 */
export abstract class PhysicsWorldBase<
  TBodies extends WorldBodyStore,
  TColliders extends WorldColliderStore<TBodies["columns"]>,
  TContacts extends WorldContacts,
  TJoints extends WorldJointStore,
> implements Disposable {
  readonly ecs: World;
  readonly configuration: ConfigurationStore;
  readonly bodies: TBodies;
  readonly colliders: TColliders;
  readonly joints: TJoints;
  readonly broadPhase: TreeBroadPhase;
  readonly contacts: TContacts;
  // Stages share body, collider and contact row indices derived at the
  // start of the step; commands queued by extension stages apply after it.
  readonly pipeline = new SystemScheduler({ flush: "afterRun" });
  readonly statistics: WorldStatistics = {
    bodyCount: 0,
    awakeBodyCount: 0,
    colliderCount: 0,
    jointCount: 0,
    contactCount: 0,
    touchingContactCount: 0,
    constraintCount: 0,
    islandCount: 0,
    continuousBodyCount: 0,
    stepCount: 0,
    stepTime: 0,
  };

  /** Seconds of the sub-step being simulated. */
  protected dt = 0;
  protected world!: SchemaValues<typeof worldSchema.parameters>;
  protected solverSettings!: SchemaValues<typeof solverSchema.parameters>;
  protected collision!: SchemaValues<typeof collisionSchema.parameters>;
  protected sleep!: SchemaValues<typeof sleepSchema.parameters>;
  protected material!: SchemaValues<typeof materialSchema.parameters>;
  protected readonly bodyColliders = new Map<Entity, Entity[]>();
  protected readonly bodyGroups = new Map<Entity, string>();
  /** Joints attached to each body (a mouse joint is listed once). */
  protected readonly bodyJoints = new Map<Entity, Entity[]>();

  private readonly setup: WorldSetup<TBodies, TColliders, TContacts, TJoints>;
  private readonly timestep = new FixedTimestep();
  private readonly tracker: ChangeTracker;
  private readonly unsubscribe: () => void;
  private readonly islands = new UnionFind();
  /** Per-island minimum sleep time, indexed by union-find root. */
  private minSleep = new Float64Array(256);
  private readonly clock: Clock;
  private bodyVersion = -1;
  private jointBodyVersion = -1;
  private stepping = false;
  /** Set while loading state: configuration observers must not touch the stores. */
  private isLoading = false;
  private readonly stateExtensions = new Map<string, WorldStateExtension>();
  private destroyingBody: Entity | undefined;
  private disposed = false;

  protected constructor(
    setup: WorldSetup<TBodies, TColliders, TContacts, TJoints>,
    options: WorldOptionsBase,
  ) {
    this.setup = setup;
    this.bodies = setup.bodies;
    this.colliders = setup.colliders;
    this.joints = setup.joints;
    const registry = new ParameterRegistry();
    for (const schema of ALL_SCHEMAS) registry.register(schema);
    const presets = new PresetRegistry();
    for (const preset of BUILTIN_PRESETS) presets.register(preset);
    this.configuration = new ConfigurationStore(registry, presets);
    this.tracker = new ChangeTracker(this.configuration);
    this.clock = options.clock ?? defaultClock();
    this.ecs = options.ecs ?? new World();
    this.ecs.registerStorage(setup.bodyComponent, setup.bodies as never);
    this.ecs.registerStorage(setup.colliderComponent, setup.colliders as never);
    this.ecs.registerStorage(setup.jointComponent, setup.joints as never);
    this.bodies.onRemove = (_row, entity) => this.releaseBody(entity);
    this.colliders.onRemove = (row, entity) => this.releaseCollider(row, entity);
    this.joints.onRemove = (row, entity) => this.releaseJoint(row, entity);
    this.broadPhase = new TreeBroadPhase({ dimension: setup.dimension });
    this.contacts = setup.createContacts(setup.colliders, this.broadPhase);
    // Immediate-policy changes (e.g. density) take effect as soon as they commit.
    this.unsubscribe = this.configuration.observe((changes) => {
      if (!this.stepping && !this.isLoading) {
        this.applyChanges(changes.filter((c) => c.update === "immediate"));
      }
    });
    this.installStages();
    // Event queues exist from the start so saved events can be loaded into a fresh world.
    this.clearEvents();
  }

  get isDisposed(): boolean {
    return this.disposed;
  }

  /** Interpolation factor between the last two fixed steps, for rendering. */
  get interpolationAlpha(): number {
    return this.timestep.alpha;
  }

  /** Contacts that began touching during the last `step` / `simulate` call. */
  get contactBegan(): readonly ContactEventData[] {
    return this.eventList(this.setup.began);
  }

  /** Contacts that stopped touching during the last `step` / `simulate` call. */
  get contactEnded(): readonly ContactEventData[] {
    return this.eventList(this.setup.ended);
  }

  // ---------------------------------------------------------------- bodies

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

  getMass(body: BodyId): number {
    return this.bodies.columns.mass[this.requireBody(body)]!;
  }

  isAwake(body: BodyId): boolean {
    return this.bodies.isAwake(this.requireBody(body));
  }

  wakeUp(body: BodyId): void {
    this.wake(this.requireBody(body));
  }

  /** Puts a dynamic body to sleep immediately; it wakes again when disturbed. */
  putToSleep(body: BodyId): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.bodies.setAwake(row, false);
    // Rested long enough by the sleep test's standard, or the next step's
    // island test would wake it again.
    const sleepTime = this.bodies.columns.sleepTime;
    sleepTime[row] = Math.max(sleepTime[row]!, this.sleep.timeToSleep, this.world.timeStep);
  }

  /** Moves a body into a configuration group (or out of all groups with `undefined`). */
  setBodyGroup(body: BodyId, group: string | undefined): void {
    const row = this.requireBody(body);
    if (group === undefined) this.bodyGroups.delete(body);
    else this.bodyGroups.set(body, group);
    this.refreshBodyParameters(row, body);
  }

  // ------------------------------------------------------------- colliders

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

  // ---------------------------------------------------------------- joints

  /** Destroys a joint; its bodies wake and, unless `collideConnected`, may collide again. */
  destroyJoint(joint: JointId): void {
    this.requireUsable();
    this.requireJoint(joint);
    this.ecs.despawn(joint);
  }

  hasJoint(joint: Entity): boolean {
    return this.joints.has(joint);
  }

  /** The two bodies a joint connects (the same body twice for a mouse joint). */
  getJointBodies(joint: JointId): readonly [BodyId, BodyId] {
    const row = this.requireJoint(joint);
    const j = this.joints.columns;
    return [j.bodyA[row]! as BodyId, j.bodyB[row]! as BodyId];
  }

  /** Joints attached to a body. */
  getBodyJoints(body: BodyId): readonly JointId[] {
    this.requireBody(body);
    return this.bodyJoints.get(body)! as JointId[];
  }

  /** Enables limits on the joint coordinate, or disables them with `undefined`. */
  setJointLimits(joint: JointId, limits: JointLimits | undefined): void {
    const row = this.requireJointFeature(joint, JOINT_LIMIT, "limits");
    const j = this.joints.columns;
    if (limits === undefined) {
      j.flags[row] = j.flags[row]! & ~JOINT_LIMIT;
    } else {
      const value = validateLimits(limits, "limits");
      j.lower[row] = value.lower;
      j.upper[row] = value.upper;
      j.flags[row] = j.flags[row]! | JOINT_LIMIT;
    }
    this.wakeJoint(row);
  }

  /** Enables the joint motor, or disables it with `undefined`. */
  setJointMotor(joint: JointId, motor: JointMotor | undefined): void {
    const row = this.requireJointFeature(joint, JOINT_MOTOR, "motor");
    const j = this.joints.columns;
    if (motor === undefined) {
      j.flags[row] = j.flags[row]! & ~JOINT_MOTOR;
    } else {
      const value = validateMotor(motor, "motor");
      j.motorSpeed[row] = value.speed;
      j.maxMotorForce[row] = value.maxForce;
      j.flags[row] = j.flags[row]! | JOINT_MOTOR;
    }
    this.wakeJoint(row);
  }

  /** Enables the joint spring, or disables it with `undefined`. */
  setJointSpring(joint: JointId, spring: JointSpring | undefined): void {
    const row = this.requireJointFeature(joint, JOINT_SPRING, "spring");
    const j = this.joints.columns;
    if (spring === undefined) {
      j.flags[row] = j.flags[row]! & ~JOINT_SPRING;
    } else {
      const value = validateSpring(spring, "spring");
      j.hertz[row] = value.hertz;
      j.dampingRatio[row] = value.dampingRatio;
      j.flags[row] = j.flags[row]! | JOINT_SPRING;
    }
    this.wakeJoint(row);
  }

  // --------------------------------------------------------- configuration

  /** Replaces the active presets. */
  applyPreset(names: string | readonly string[]): void {
    this.configuration.applyPreset(names);
  }

  /** System-level overrides, which win over world-level values for that system. */
  configureSystem<S extends ConfigurableSystem>(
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

  /**
   * Visits colliders whose broad-phase (fat) bounds overlap the box with
   * corners `min` and `max` (2D worlds pass z = 0); return false from
   * `visit` to stop. Candidates may lie up to the broad-phase margin outside.
   */
  protected queryBounds(box: Float64Array, visit: (collider: ColliderId) => boolean): void {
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

  // ----------------------------------------------------------------- state

  /**
   * Adds an extension whose state is saved and loaded with the world's,
   * under `name` (for example a particle system running as a stage).
   */
  registerStateExtension(name: string, extension: WorldStateExtension): void {
    if (this.stateExtensions.has(name)) {
      throw new ContractError(`A state extension named "${name}" is already registered`);
    }
    this.stateExtensions.set(name, extension);
  }

  unregisterStateExtension(name: string): void {
    this.stateExtensions.delete(name);
  }

  /**
   * Copies the complete simulation state (memento) between steps: entities
   * and their stores, broad phase, contacts with warm-start impulses,
   * configuration (with changes not yet applied), the step accumulator and
   * registered extensions, and the pipeline's change-detection ticks. Force
   * fields, pipeline stages and event observers are setup, not state, and
   * are not included.
   */
  saveState(): PhysicsWorldState {
    this.requireUsable();
    if (this.stepping) throw new ContractError("Cannot save the state during a step");
    const entries = <T>(map: Map<Entity, T>, copy: (value: T) => T) =>
      [...map].map(([key, value]) => [key, copy(value)] as const);
    const statistics: Record<string, number> = { ...this.statistics, stepTime: 0 };
    return markTrusted({
      format: WORLD_STATE_FORMAT,
      version: WORLD_STATE_VERSION,
      dimension: this.setup.dimension,
      ecs: this.ecs.saveState(),
      pipeline: this.pipeline.saveState(),
      configuration: this.configuration.snapshot(),
      pendingChanges: this.tracker.saveState(),
      broadPhase: this.broadPhase.saveState(),
      contacts: this.contacts.saveState(),
      accumulator: this.timestep.saveState(),
      statistics,
      bodyColliders: entries(this.bodyColliders, (list) => [...list]),
      bodyJoints: entries(this.bodyJoints, (list) => [...list]),
      bodyGroups: entries(this.bodyGroups, (group) => group),
      extensions: [...this.stateExtensions].map(([name, extension]) => ({
        name,
        state: extension.saveState(),
      })),
    });
  }

  /**
   * Replaces the simulation state with `state` from {@link saveState} (or
   * `decodeWorldState`). Later steps then match those of the saved world
   * bit for bit. Handles created after the save become stale.
   *
   * State that did not come from `saveState` in this process is untrusted:
   * it is checked for consistency, and on any error the previous state is
   * restored and a `ValidationError` is thrown.
   */
  loadState(state: PhysicsWorldState): void {
    this.requireUsable();
    if (this.stepping) throw new ContractError("Cannot load a state during a step");
    const checked = checkWorldStateHeader(state, this.setup.dimension);
    if (isTrusted(state)) {
      this.applyState(checked);
      return;
    }
    const backup = this.saveState();
    try {
      this.applyState(checked);
      this.checkLoadedState();
    } catch (error) {
      this.applyState(backup);
      if (error instanceof ValidationError) throw error;
      throw new ValidationError("state", error instanceof Error ? error.message : String(error));
    }
  }

  /**
   * Loads `state`. Mismatches with this world's setup (extensions,
   * component names) are detected before anything changes; only damaged
   * untrusted data can fail part-way, which `loadState` undoes.
   */
  private applyState(state: PhysicsWorldState): void {
    const saved = new Map(state.extensions.map((entry) => [entry.name, entry.state]));
    for (const name of saved.keys()) {
      if (!this.stateExtensions.has(name)) {
        throw new ValidationError("extensions", `no state extension named "${name}" is registered`);
      }
    }
    for (const name of this.stateExtensions.keys()) {
      if (!saved.has(name)) {
        throw new ValidationError("extensions", `the state has no entry for extension "${name}"`);
      }
    }
    this.isLoading = true;
    try {
      // The ECS checks component names before it changes anything.
      this.ecs.loadState(state.ecs);
      this.pipeline.loadState(state.pipeline);
      this.configuration.restore(state.configuration);
      this.tracker.loadState(state.pendingChanges);
      this.broadPhase.loadState(state.broadPhase);
      this.contacts.loadState(state.contacts);
      this.timestep.loadState(state.accumulator);
      const lists = (target: Map<Entity, Entity[]>, source: PhysicsWorldState["bodyColliders"]) => {
        target.clear();
        for (const [key, list] of source) target.set(key, [...list]);
      };
      lists(this.bodyColliders, state.bodyColliders);
      lists(this.bodyJoints, state.bodyJoints);
      this.bodyGroups.clear();
      for (const [body, group] of state.bodyGroups) this.bodyGroups.set(body, group);
      const statistics = this.statistics as unknown as Record<string, number>;
      for (const key of Object.keys(statistics)) {
        const value = state.statistics[key];
        if (key !== "stepTime" && typeof value === "number") statistics[key] = value;
      }
      for (const [name, extension] of this.stateExtensions) extension.loadState(saved.get(name));
      // Row caches and settings derive from the loaded stores and configuration.
      this.bodyVersion = -1;
      this.jointBodyVersion = -1;
      this.refreshSettings();
    } finally {
      this.isLoading = false;
    }
  }

  /** Cross-store consistency of untrusted state; throws `ValidationError`. */
  private checkLoadedState(): void {
    const invalid = (reason: string) => new ValidationError("state", reason);
    const bodies = this.bodies;
    const colliders = this.colliders;
    const c = colliders.columns;
    const listed = new Set<Entity>();
    for (const [body, list] of this.bodyColliders) {
      if (!bodies.has(body)) throw invalid("collider list of an unknown body");
      for (const collider of list) {
        const row = colliders.rowOf(collider);
        if (row < 0 || c.body[row] !== body || listed.has(collider)) {
          throw invalid("collider listed under the wrong body");
        }
        listed.add(collider);
      }
    }
    if (listed.size !== colliders.size || this.bodyColliders.size !== bodies.size) {
      throw invalid("collider lists do not cover the stores");
    }
    for (let row = 0; row < colliders.size; row++) {
      const proxy = c.proxy[row]!;
      if (!this.broadPhase.tree.isProxy(proxy, colliders.entityAt(row))) {
        throw invalid("collider proxy is not its tree leaf");
      }
    }
    if (this.broadPhase.proxyCount !== colliders.size) throw invalid("orphan broad-phase proxies");
    const joints = this.joints;
    const j = joints.columns;
    for (let row = 0; row < joints.size; row++) {
      if (!bodies.has(j.bodyA[row]! as Entity) || !bodies.has(j.bodyB[row]! as Entity)) {
        throw invalid("joint of an unknown body");
      }
    }
    for (const [body, list] of this.bodyJoints) {
      if (!bodies.has(body)) throw invalid("joint list of an unknown body");
      for (const joint of list) if (!joints.has(joint)) throw invalid("unknown joint listed");
    }
    const contacts = this.contacts.contacts;
    for (let row = 0; row < contacts.size; row++) {
      const a = contacts.columns.colliderA[row]! as Entity;
      const b = contacts.columns.colliderB[row]! as Entity;
      if (!colliders.has(a) || !colliders.has(b)) throw invalid("contact of an unknown collider");
    }
    for (const body of this.bodyGroups.keys()) {
      if (!bodies.has(body)) throw invalid("group of an unknown body");
    }
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubscribe();
    this.tracker.dispose();
    this.bodies.dispose();
    this.colliders.dispose();
    this.joints.dispose();
  }

  // ------------------------------------------------------ dimension hooks

  /** Adds force-field contributions to awake bodies. */
  protected abstract applyForceFields(): void;
  protected abstract integrateVelocities(): void;
  /** Builds constraint rows; returns their count for statistics. */
  protected abstract prepareConstraints(): number;
  protected abstract solveVelocities(): void;
  protected abstract integratePositions(): void;
  protected abstract solvePositions(): void;
  /**
   * Continuous collision after the position solve (only called while
   * `collision.continuous` is on); returns the number of bodies moved back.
   */
  protected abstract solveContinuous(): number;
  protected abstract clearForces(): void;
  /** True when body `row` moves slower than the sleep thresholds (squared speeds given). */
  protected abstract isResting(
    row: number,
    linearThresholdSquared: number,
    angularThresholdSquared: number,
  ): boolean;
  /** Recomputes the body's mass properties from its non-sensor colliders. */
  protected abstract recomputeMass(body: Entity): void;
  /** Called after settings were refreshed from the configuration. */
  protected abstract onSettingsRefreshed(): void;
  /** Feature flags (`JOINT_LIMIT | JOINT_MOTOR | JOINT_SPRING`) a joint type supports. */
  protected abstract jointFeatures(type: number): number;

  // ------------------------------------------------- helpers for subclasses

  /** Registers configuration overrides and lifecycle bookkeeping of a new body entity. */
  /**
   * Validates a new body's or collider's overrides before its entity is
   * spawned, so a rejected descriptor leaves nothing behind.
   */
  protected checkNewBody(parameters: SchemaPatch<typeof bodySchema.parameters>): void {
    this.configuration.checkNewObject(bodySchema, parameters);
  }

  protected checkNewCollider(material: SchemaPatch<typeof materialSchema.parameters>): void {
    this.configuration.checkNewObject(materialSchema, material);
  }

  protected registerBody(
    entity: Entity,
    parameters: SchemaPatch<typeof bodySchema.parameters>,
    group?: string,
  ): void {
    if (group !== undefined) this.bodyGroups.set(entity, group);
    if (Object.keys(parameters).length > 0)
      this.configuration.set(bodySchema, parameters, { object: entity });
    this.bodyColliders.set(entity, []);
    this.bodyJoints.set(entity, []);
  }

  /** Finishes body creation once its row exists: resolved parameters. */
  protected finishBody(entity: Entity): number {
    const row = this.bodies.rowOf(entity);
    this.refreshBodyParameters(row, entity);
    return row;
  }

  /** Material overrides of a new collider entity; returns the resolved material. */
  protected registerColliderMaterial(
    entity: Entity,
    patch: SchemaPatch<typeof materialSchema.parameters>,
  ): SchemaValues<typeof materialSchema.parameters> {
    if (Object.keys(patch).length > 0)
      this.configuration.set(materialSchema, patch, { object: entity });
    return this.configuration.resolve(materialSchema, { object: entity });
  }

  /** Finishes collider creation once its row exists: pose, proxy and body mass. */
  protected finishCollider(entity: Entity, body: Entity): void {
    this.bodyColliders.get(body)!.push(entity);
    const row = this.colliders.rowOf(entity);
    const c = this.colliders.columns;
    c.bodyRow[row] = this.bodies.rowOf(body);
    this.colliders.updatePose(row, this.bodies.columns);
    c.proxy[row] = this.broadPhase.createProxy(c.aabb, row * 6, entity);
    this.wakeOverlapping(row);
    this.recomputeMass(body);
  }

  /**
   * Finishes joint creation once its row exists: body rows, the body → joint
   * lists, removal of contacts the joint excludes, and waking both bodies.
   */
  protected finishJoint(entity: Entity): void {
    const row = this.joints.rowOf(entity);
    const j = this.joints.columns;
    const bodyA = j.bodyA[row]! as Entity;
    const bodyB = j.bodyB[row]! as Entity;
    // Only this row; other rows are refreshed at the next step (a full sync
    // here would make creating n joints O(n²)).
    j.rowA[row] = this.bodies.rowOf(bodyA);
    j.rowB[row] = this.bodies.rowOf(bodyB);
    this.bodyJoints.get(bodyA)!.push(entity);
    if (bodyB !== bodyA) this.bodyJoints.get(bodyB)!.push(entity);
    if (bodyA !== bodyB && (j.flags[row]! & JOINT_COLLIDE_CONNECTED) === 0) {
      const c = this.colliders.columns;
      this.contacts.removeContactsWhere((colliderA, colliderB) => {
        const a = c.body[this.colliders.rowOf(colliderA)]!;
        const b = c.body[this.colliders.rowOf(colliderB)]!;
        return (a === bodyA && b === bodyB) || (a === bodyB && b === bodyA);
      });
      this.flushContactEvents();
    }
    this.wakeJoint(row);
  }

  /** Re-derives joint → body rows after bodies were removed (rows swap). */
  protected syncJointBodyRows(): void {
    if (this.jointBodyVersion === this.bodies.version) return;
    this.jointBodyVersion = this.bodies.version;
    const j = this.joints.columns;
    for (let row = 0; row < this.joints.size; row++) {
      j.rowA[row] = this.bodies.rowOf(j.bodyA[row]! as Entity);
      j.rowB[row] = this.bodies.rowOf(j.bodyB[row]! as Entity);
    }
  }

  protected requireJoint(joint: Entity): number {
    const row = this.joints.rowOf(joint);
    if (row < 0) throw new RangeError(`Unknown joint ${joint}`);
    return row;
  }

  /**
   * Refreshes collider poses and proxies of one body after a teleport, and
   * wakes the bodies it touched: their contacts may no longer hold them.
   */
  protected updateBodyColliders(body: Entity): void {
    this.syncColliderBodyRows();
    const c = this.colliders.columns;
    for (const collider of this.bodyColliders.get(body) ?? []) {
      this.wakeTouching(collider);
      const row = this.colliders.rowOf(collider);
      this.colliders.updatePose(row, this.bodies.columns);
      this.broadPhase.moveProxy(c.proxy[row]!, c.aabb, row * 6);
      this.wakeOverlapping(row);
    }
  }

  /** Re-derives collider → body rows after bodies were removed (rows swap). */
  protected syncColliderBodyRows(): void {
    if (this.bodyVersion === this.bodies.version) return;
    this.bodyVersion = this.bodies.version;
    const c = this.colliders.columns;
    for (let row = 0; row < this.colliders.size; row++) {
      c.bodyRow[row] = this.bodies.rowOf(c.body[row]! as Entity);
    }
  }

  /**
   * Wakes the dynamic bodies on the other side of `collider`'s touching
   * contacts. Called before those contacts change outside the solver
   * (collider removed, body teleported), which the sleep test cannot see.
   */
  private wakeTouching(collider: Entity): void {
    const contacts = this.contacts.contacts;
    const cc = contacts.columns;
    const c = this.colliders.columns;
    const b = this.bodies.columns;
    for (let row = 0; row < contacts.size; row++) {
      if ((cc.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      const colliderA = cc.colliderA[row]! as Entity;
      const colliderB = cc.colliderB[row]! as Entity;
      if (colliderA !== collider && colliderB !== collider) continue;
      const other = colliderA === collider ? colliderB : colliderA;
      // Body rows are looked up directly: a body removal may have left the
      // cached collider → body rows stale.
      const body = this.bodies.rowOf(c.body[this.colliders.rowOf(other)]! as Entity);
      if (body >= 0 && b.type[body] === BODY_DYNAMIC) this.bodies.setAwake(body, true);
    }
  }

  /**
   * Wakes the dynamic bodies whose colliders overlap collider `row`'s
   * bounds. The narrow phase skips pairs whose bodies are both inactive, so
   * a static or teleported collider placed onto a sleeping body would
   * otherwise never collide with it.
   */
  private wakeOverlapping(row: number): void {
    this.broadPhase.query(this.colliders.columns.aabb, row * 6, this.wakeColliderBody);
  }

  private readonly wakeColliderBody = (user: unknown): boolean => {
    // Body rows are looked up directly: cached collider → body rows may be
    // stale after a body removal.
    const colliders = this.colliders;
    const body = this.bodies.rowOf(
      colliders.columns.body[colliders.rowOf(user as Entity)]! as Entity,
    );
    if (body >= 0 && this.bodies.columns.type[body] === BODY_DYNAMIC) {
      this.bodies.setAwake(body, true);
    }
    return true;
  };

  protected wake(row: number): void {
    if (this.bodies.columns.type[row] !== BODY_STATIC) this.bodies.setAwake(row, true);
  }

  protected requireBody(body: Entity): number {
    const row = this.bodies.rowOf(body);
    if (row < 0) throw new RangeError(`Unknown body ${body}`);
    return row;
  }

  protected requireMovable(body: Entity): number {
    const row = this.requireBody(body);
    if (this.bodies.columns.type[row] === BODY_STATIC) {
      throw new ValidationError("body", "static bodies cannot be given a velocity");
    }
    return row;
  }

  protected requireUsable(): void {
    if (this.disposed) throw new ContractError("The physics world has been disposed");
    if (this.stepping)
      throw new ContractError("Structural changes during a step must use world.ecs.commands");
  }

  /** Writes world-level configuration of the shared schemas (`world` without gravity). */
  protected setSharedConfiguration(
    patch: WorldConfigurationBase,
    gravity?: readonly number[],
  ): void {
    const { solver, collision, sleep, body, material, ...worldValues } = patch;
    this.configuration.transaction(() => {
      this.configuration.set(
        worldSchema,
        gravity === undefined ? worldValues : { ...worldValues, gravity },
      );
      if (solver) this.configuration.set(solverSchema, solver);
      if (collision) this.configuration.set(collisionSchema, collision);
      if (sleep) this.configuration.set(sleepSchema, sleep);
      if (body) this.configuration.set(bodySchema, body);
      if (material) this.configuration.set(materialSchema, material);
    });
  }

  /**
   * Applies presets and the initial configuration, then resolves settings.
   * Subclasses call it last in their constructor: dimension hooks such as
   * `onSettingsRefreshed` rely on subclass fields, which are initialized only
   * after the base constructor returns.
   */
  protected initialize(
    preset: string | readonly string[] | undefined,
    configure: () => void,
  ): void {
    this.configuration.transaction(() => {
      if (preset !== undefined) this.configuration.applyPreset(preset);
      configure();
    });
    this.tracker.take();
    this.refreshSettings();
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
      .add(stage(STAGE.forces, [STAGE.configuration], () => this.applyForceFields()))
      .add(stage(STAGE.integrateVelocities, [STAGE.forces], () => this.integrateVelocities()))
      .add(stage(STAGE.broadPhase, [STAGE.integrateVelocities], () => this.stageBroadPhase()))
      .add(stage(STAGE.narrowPhase, [STAGE.broadPhase], () => this.stageNarrowPhase()))
      .add(
        stage(STAGE.prepareConstraints, [STAGE.narrowPhase], () => {
          this.statistics.constraintCount = this.prepareConstraints();
        }),
      )
      .add(stage(STAGE.solveVelocities, [STAGE.prepareConstraints], () => this.solveVelocities()))
      .add(
        stage(STAGE.integratePositions, [STAGE.solveVelocities], () => this.integratePositions()),
      )
      .add(stage(STAGE.solvePositions, [STAGE.integratePositions], () => this.solvePositions()))
      .add(
        stage(STAGE.continuous, [STAGE.solvePositions], () => {
          this.statistics.continuousBodyCount = this.collision.continuous
            ? this.solveContinuous()
            : 0;
        }),
      )
      .add(stage(STAGE.collisionBounds, [STAGE.continuous], () => this.stageCollisionBounds()))
      .add(stage(STAGE.sleep, [STAGE.collisionBounds], () => this.stageSleep()))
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
    // Forces and torques applied through the API act for the whole fixed
    // step, i.e. on every substep.
    this.clearForces();
    this.statistics.stepCount++;
    this.statistics.stepTime = this.clock() - start;
  }

  private stageConfiguration(): void {
    // Settings first: applying changes (e.g. rebuilding the broad phase)
    // reads the new values.
    this.refreshSettings();
    if (this.tracker.hasPending) this.applyChanges(this.tracker.take());
    this.syncColliderBodyRows();
    this.syncJointBodyRows();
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
    const hasJoints = this.joints.size > 0;
    this.contacts.findNewPairs((a, b) => {
      const bodyA = c.bodyRow[a]!;
      const bodyB = c.bodyRow[b]!;
      if (bodyA === bodyB) return false;
      if (types[bodyA] !== BODY_DYNAMIC && types[bodyB] !== BODY_DYNAMIC) return false;
      if (
        !shouldCollide(c.layer[a]!, c.mask[a]!, c.group[a]!, c.layer[b]!, c.mask[b]!, c.group[b]!)
      ) {
        return false;
      }
      return !hasJoints || !this.isJointExcluded(c.body[a]! as Entity, c.body[b]! as Entity);
    });
  }

  private stageNarrowPhase(): void {
    const c = this.colliders.columns;
    const b = this.bodies.columns;
    // Kinematic bodies never sleep, so they disturb neighbours only while
    // they actually move.
    const isMoving = (body: number) => {
      const type = b.type[body];
      if (type === BODY_STATIC) return false;
      if (type === BODY_KINEMATIC) return !this.isResting(body, Number.MIN_VALUE, Number.MIN_VALUE);
      return (b.flags[body]! & BODY_AWAKE) !== 0;
    };
    this.contacts.collide({
      speculativeDistance: this.collision.speculativeDistance,
      edgeAxisTolerance: this.collision.edgeAxisTolerance,
      contactMatchDistance: this.collision.contactMatchDistance,
      frictionCombine: this.material.frictionCombine,
      restitutionCombine: this.material.restitutionCombine,
      isActive: (rowA, rowB) => isMoving(c.bodyRow[rowA]!) || isMoving(c.bodyRow[rowB]!),
    });
    // A moving body touching a sleeping one wakes it before the solver runs.
    this.forEachTouchingBodyPair((bodyA, bodyB) => {
      const awakeA = isMoving(bodyA);
      const awakeB = isMoving(bodyB);
      if (awakeA && !awakeB && b.type[bodyB] === BODY_DYNAMIC) this.bodies.setAwake(bodyB, true);
      if (awakeB && !awakeA && b.type[bodyA] === BODY_DYNAMIC) this.bodies.setAwake(bodyA, true);
    });
    // Likewise across joints; a sleeping chain wakes link by link within
    // the sweep when its rows are ordered, and fully in the sleep stage.
    const j = this.joints.columns;
    for (let row = 0; row < this.joints.size; row++) {
      const bodyA = j.rowA[row]!;
      const bodyB = j.rowB[row]!;
      const awakeA = isMoving(bodyA);
      const awakeB = isMoving(bodyB);
      if (awakeA && !awakeB && b.type[bodyB] === BODY_DYNAMIC) this.bodies.setAwake(bodyB, true);
      if (awakeB && !awakeA && b.type[bodyA] === BODY_DYNAMIC) this.bodies.setAwake(bodyA, true);
    }
    this.flushContactEvents();
  }

  /**
   * Groups dynamic bodies connected by touching contacts or joints into
   * islands (union-find) and puts an island to sleep when all its bodies have rested
   * for `timeToSleep`. An island containing any restless body is fully
   * awake, which also wakes sleeping bodies a moving body has reached.
   */
  private stageSleep(): void {
    const bodies = this.bodies;
    const b = bodies.columns;
    const n = bodies.size;
    const islands = this.islands;
    islands.reset(n);
    this.forEachTouchingBodyPair((bodyA, bodyB) => {
      if (b.type[bodyA] === BODY_DYNAMIC && b.type[bodyB] === BODY_DYNAMIC)
        islands.union(bodyA, bodyB);
    });
    const j = this.joints.columns;
    for (let row = 0; row < this.joints.size; row++) {
      const bodyA = j.rowA[row]!;
      const bodyB = j.rowB[row]!;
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
        const isResting =
          sleep.enabled &&
          (b.flags[row]! & BODY_ALLOW_SLEEP) !== 0 &&
          this.isResting(row, linear, angular);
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
      // `> 0` keeps a restless island awake when timeToSleep is 0.
      const shouldSleep =
        sleep.enabled && minSleep[root]! > 0 && minSleep[root]! >= sleep.timeToSleep;
      const isAwake = bodies.isAwake(row);
      if (shouldSleep && isAwake) bodies.setAwake(row, false);
      else if (!shouldSleep && !isAwake) bodies.setAwake(row, true);
      if (!shouldSleep) awake++;
    }
    this.statistics.islandCount = islandCount;
    this.statistics.awakeBodyCount = awake;
  }

  private stageFinalize(): void {
    const s = this.statistics;
    s.bodyCount = this.bodies.size;
    s.colliderCount = this.colliders.size;
    s.jointCount = this.joints.size;
    const contacts = this.contacts.contacts;
    s.contactCount = contacts.size;
    let touching = 0;
    for (let row = 0; row < contacts.size; row++) {
      if ((contacts.columns.flags[row]! & CONTACT_TOUCHING) !== 0) touching++;
    }
    s.touchingContactCount = touching;
  }

  /** Visits the body rows of every touching, non-sensor contact. */
  private forEachTouchingBodyPair(visit: (bodyA: number, bodyB: number) => void): void {
    const c = this.colliders.columns;
    const contacts = this.contacts.contacts;
    const cc = contacts.columns;
    for (let row = 0; row < contacts.size; row++) {
      if ((cc.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      visit(
        c.bodyRow[this.colliders.rowOf(cc.colliderA[row]! as Entity)]!,
        c.bodyRow[this.colliders.rowOf(cc.colliderB[row]! as Entity)]!,
      );
    }
  }

  /**
   * Collider filter of continuous collision: both colliders solid, their
   * layers, masks and groups accept each other, and no joint excludes the
   * pair. Arguments are collider rows.
   */
  protected readonly canCollideContinuous = (a: number, b: number): boolean => {
    const c = this.colliders.columns;
    if (this.colliders.isSensor(a) || this.colliders.isSensor(b)) return false;
    if (
      !shouldCollide(c.layer[a]!, c.mask[a]!, c.group[a]!, c.layer[b]!, c.mask[b]!, c.group[b]!)
    ) {
      return false;
    }
    return (
      this.joints.size === 0 || !this.isJointExcluded(c.body[a]! as Entity, c.body[b]! as Entity)
    );
  };

  /**
   * True when a joint without `collideConnected` connects the two bodies.
   * Scans the shorter of the two joint lists (Box2D's joint-edge test); only
   * runs for new broad-phase pairs.
   */
  private isJointExcluded(bodyA: Entity, bodyB: Entity): boolean {
    const listA = this.bodyJoints.get(bodyA);
    const listB = this.bodyJoints.get(bodyB);
    if (listA === undefined || listB === undefined) return false;
    const isAShorter = listA.length <= listB.length;
    const list = isAShorter ? listA : listB;
    const other = isAShorter ? bodyB : bodyA;
    const j = this.joints.columns;
    for (const joint of list) {
      const row = this.joints.rowOf(joint);
      if ((j.flags[row]! & JOINT_COLLIDE_CONNECTED) !== 0) continue;
      if (j.bodyA[row] === other || j.bodyB[row] === other) return true;
    }
    return false;
  }

  /** Wakes the bodies of a joint after its definition changed. */
  private wakeJoint(row: number): void {
    const j = this.joints.columns;
    for (const body of [j.bodyA[row]!, j.bodyB[row]!]) {
      const bodyRow = this.bodies.rowOf(body as Entity);
      if (bodyRow >= 0) this.wake(bodyRow);
    }
  }

  private requireJointFeature(joint: JointId, feature: number, path: string): number {
    this.requireUsable();
    const row = this.requireJoint(joint);
    if ((this.jointFeatures(this.joints.columns.type[row]!) & feature) === 0) {
      throw new ValidationError(path, "this joint type does not support it");
    }
    return row;
  }

  // ---------------------------------------------------------- internals

  private refreshSettings(): void {
    const store = this.configuration;
    this.world = store.resolve(worldSchema);
    this.solverSettings = store.resolve(solverSchema, { system: "solver" });
    this.collision = store.resolve(collisionSchema, { system: "collision" });
    this.sleep = store.resolve(sleepSchema, { system: "sleep" });
    this.material = store.resolve(materialSchema);
    // The only place the margin is set. Fat bounds must reach at least the
    // speculative distance, or the broad phase drops pairs the narrow phase
    // would keep as speculative contacts.
    this.broadPhase.margin = Math.max(
      this.collision.aabbMargin,
      this.collision.speculativeDistance,
    );
    this.onSettingsRefreshed();
  }

  /** Applies committed configuration changes to the stores and caches they affect. */
  private applyChanges(changes: readonly ParameterChange[]): void {
    let allBodies = false;
    let allColliders = false;
    let rebuildBroadPhase = false;
    let isGravityChanged = false;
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
      } else if (
        change.schema === collisionSchema.id &&
        (change.key === "aabbMargin" || change.key === "speculativeDistance")
      ) {
        rebuildBroadPhase = true;
      } else if (change.schema === worldSchema.id && change.key === "gravity") {
        isGravityChanged = true;
      }
    }
    for (let row = 0; row < this.bodies.size; row++) {
      // Sleeping bodies skip integration, so new gravity would never reach them.
      if (isGravityChanged) this.wake(row);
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
    if (b.gravityFactor[row] !== values.gravityFactor) this.wake(row);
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

  private rebuildBroadPhase(): void {
    const c = this.colliders.columns;
    for (let row = 0; row < this.colliders.size; row++) {
      this.broadPhase.destroyProxy(c.proxy[row]!);
      c.proxy[row] = this.broadPhase.createProxy(c.aabb, row * 6, this.colliders.entityAt(row));
    }
  }

  private releaseBody(body: Entity): void {
    this.destroyingBody = body;
    try {
      for (const joint of [...(this.bodyJoints.get(body) ?? [])]) {
        if (this.ecs.isAlive(joint)) this.ecs.despawn(joint);
      }
      for (const collider of [...(this.bodyColliders.get(body) ?? [])]) {
        if (this.ecs.isAlive(collider)) this.ecs.despawn(collider);
      }
    } finally {
      this.destroyingBody = undefined;
    }
    this.bodyJoints.delete(body);
    this.bodyColliders.delete(body);
    this.bodyGroups.delete(body);
    this.configuration.dropObject(body);
  }

  private releaseCollider(row: number, collider: Entity): void {
    const c = this.colliders.columns;
    this.broadPhase.destroyProxy(c.proxy[row]!);
    this.wakeTouching(collider);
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

  /**
   * Unlinks a joint from its bodies and wakes the survivors. A joint that
   * excluded collision re-queues one body's proxies so the broad phase can
   * pair the bodies again (pairs are otherwise only found for moved proxies).
   */
  private releaseJoint(row: number, joint: Entity): void {
    const j = this.joints.columns;
    const bodyA = j.bodyA[row]! as Entity;
    const bodyB = j.bodyB[row]! as Entity;
    for (const body of bodyA === bodyB ? [bodyA] : [bodyA, bodyB]) {
      const list = this.bodyJoints.get(body);
      if (list === undefined) continue;
      const index = list.indexOf(joint);
      if (index >= 0) list.splice(index, 1);
    }
    const survivors = [bodyA, bodyB].filter(
      (body) => body !== this.destroyingBody && this.bodies.has(body),
    );
    for (const body of survivors) this.wake(this.bodies.rowOf(body));
    if (
      bodyA !== bodyB &&
      survivors.length === 2 &&
      (j.flags[row]! & JOINT_COLLIDE_CONNECTED) === 0
    ) {
      const collidersA = this.bodyColliders.get(bodyA)!;
      const collidersB = this.bodyColliders.get(bodyB)!;
      const touched = collidersA.length <= collidersB.length ? collidersA : collidersB;
      for (const collider of touched) {
        this.broadPhase.touchProxy(this.colliders.columns.proxy[this.colliders.rowOf(collider)]!);
      }
    }
  }

  private flushContactEvents(): void {
    const c = this.colliders.columns;
    const bodyOf = (collider: Entity) => {
      const row = this.colliders.rowOf(collider);
      return (row >= 0 ? c.body[row]! : -1) as BodyId;
    };
    const send = (events: ContactEvent[], type: EventType<ContactEventData>) => {
      const queue = this.ecs.events(type);
      for (const event of events) {
        queue.send({
          colliderA: event.colliderA as ColliderId,
          colliderB: event.colliderB as ColliderId,
          bodyA: bodyOf(event.colliderA),
          bodyB: bodyOf(event.colliderB),
          isSensor: event.isSensor,
        });
      }
      events.length = 0;
    };
    send(this.contacts.beginEvents, this.setup.began);
    send(this.contacts.endEvents, this.setup.ended);
  }

  private clearEvents(): void {
    this.ecs.events(this.setup.began).clear();
    this.ecs.events(this.setup.ended).clear();
  }

  private eventList(type: EventType<ContactEventData>): ContactEventData[] {
    const list: ContactEventData[] = [];
    this.ecs.events(type).forEach((event) => list.push(event));
    return list;
  }
}

/** Extracts the per-body configuration parameters present in a descriptor. */
export function bodyParameters(descriptor: object): SchemaPatch<typeof bodySchema.parameters> {
  const result: Record<string, unknown> = {};
  for (const key of Object.keys(bodySchema.parameters)) {
    const value = (descriptor as Record<string, unknown>)[key];
    if (value !== undefined) result[key] = value;
  }
  return result as SchemaPatch<typeof bodySchema.parameters>;
}

/** Extracts material overrides present in a collider descriptor. */
export function materialParameters(descriptor: {
  readonly density?: number;
  readonly friction?: number;
  readonly restitution?: number;
}): SchemaPatch<typeof materialSchema.parameters> {
  const result: Record<string, number> = {};
  if (descriptor.density !== undefined) result.density = descriptor.density;
  if (descriptor.friction !== undefined) result.friction = descriptor.friction;
  if (descriptor.restitution !== undefined) result.restitution = descriptor.restitution;
  return result;
}

/** Validates collision filter values of a collider descriptor. */
export function filterParameters(descriptor: {
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
}): { layer?: number; mask?: number; group?: number } {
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

/** Validates a body type name from a descriptor. */
export function requireBodyType(type: unknown): BodyTypeName {
  const name = type ?? "dynamic";
  if (name !== "static" && name !== "kinematic" && name !== "dynamic") {
    throw new ValidationError("type", `unknown body type "${String(name)}"`);
  }
  return name;
}
