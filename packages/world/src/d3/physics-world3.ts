import { type Entity, ValidationError } from "@ningy/physics-core";
import {
  ColliderStore3,
  type ContactDispatcher3,
  ContactManager3,
  type RaycastHit3,
  type RaycastOptions,
  createDefaultDispatcher3,
  raycastColliders3,
} from "@ningy/physics-collision";
import {
  ContactConstraintStore3,
  JOINT3_DISTANCE,
  JOINT3_PRISMATIC,
  JOINT3_REVOLUTE,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  JointStore3,
  prepareContactConstraints3,
  storeContactImpulses3,
} from "@ningy/physics-constraints";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  type BodyId,
  type ForceField3,
  LOCK_ROTATION_X,
  LOCK_ROTATION_Y,
  LOCK_ROTATION_Z,
  RigidBodyStore3,
  bodyTypeCode,
  clearForces3,
  integratePositions3,
  integrateVelocities3,
  updateWorldInertias3,
} from "@ningy/physics-dynamics";
import { MassProperties3, accumulateMassProperties } from "@ningy/physics-geometry";
import { Matrix3, Quaternion, Vector3 } from "@ningy/physics-math";
import { type ContactSolver3, SequentialImpulseSolver3 } from "@ningy/physics-solver";
import {
  type ColliderId,
  type ConfigurableSystem,
  type ContactEventData,
  PhysicsWorldBase,
  type WorldConfigurationBase,
  type WorldOptionsBase,
  type WorldStatistics,
  bodyParameters,
  filterParameters,
  materialParameters,
  requireBodyType,
} from "../shared/physics-world-base.js";
import {
  type BodyDescriptor3,
  type ColliderDescriptor3,
  type QuaternionInput,
  type Vector3Input,
  toQuaternion,
  toVector3,
} from "./descriptors3.js";
import { ContactBegan3, ContactEnded3, Collider3, Joint3, RigidBody3 } from "./components3.js";

/** World-level configuration accepted by the constructor and `configure`. */
export interface WorldConfiguration3 extends WorldConfigurationBase {
  /** Gravitational acceleration in m/s² as `[x, y, z]`. */
  readonly gravity?: readonly [number, number, number];
}

export interface WorldOptions3 extends WorldConfiguration3, WorldOptionsBase {}

/** Statistics of a 3D world (shared layout). */
export type WorldStatistics3 = WorldStatistics;
export type ConfigurableSystem3 = ConfigurableSystem;
export type ContactEvent3 = ContactEventData;

/**
 * 3D physics world. Shared behaviour (lifecycle, configuration, pipeline,
 * islands and sleep, events) lives in {@link PhysicsWorldBase}; this class
 * adds 3D poses, quaternion rotations, inertia tensors and the 3D kernels.
 */
export class PhysicsWorld3D extends PhysicsWorldBase<
  RigidBodyStore3,
  ColliderStore3,
  ContactManager3,
  JointStore3
> {
  readonly forceFields: ForceField3[] = [];
  private readonly dispatcher: ContactDispatcher3;
  private readonly constraints = new ContactConstraintStore3();
  private readonly solver: ContactSolver3 = new SequentialImpulseSolver3();
  private readonly gravity = new Vector3();

  constructor(options: WorldOptions3 = {}) {
    const dispatcher = createDefaultDispatcher3();
    super(
      {
        dimension: 3,
        bodies: new RigidBodyStore3(),
        colliders: new ColliderStore3(),
        joints: new JointStore3(),
        bodyComponent: RigidBody3,
        colliderComponent: Collider3,
        jointComponent: Joint3,
        createContacts: (colliders, broadPhase) =>
          new ContactManager3(colliders, broadPhase, dispatcher),
        began: ContactBegan3,
        ended: ContactEnded3,
      },
      options,
    );
    this.dispatcher = dispatcher;
    const { preset, clock, ecs, ...configuration } = options;
    this.initialize(preset, () => this.configure(configuration));
  }

  /** Applies world-level configuration in one transaction. */
  configure(patch: WorldConfiguration3): void {
    const { gravity, ...rest } = patch;
    this.setSharedConfiguration(rest, gravity);
  }

  // ---------------------------------------------------------------- bodies

  createBody(descriptor: BodyDescriptor3 = {}): BodyId {
    this.requireUsable();
    const type = requireBodyType(descriptor.type);
    const position = toVector3(descriptor.position ?? ZERO, "position");
    const orientation = toQuaternion(descriptor.orientation ?? IDENTITY, "orientation");
    const entity = this.ecs.spawn();
    this.registerBody(entity, bodyParameters(descriptor), descriptor.group);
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
    const row = this.finishBody(entity);
    this.bodies.setMassProperties(row, EMPTY_MASS);
    return entity as BodyId;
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
    const material = this.registerColliderMaterial(entity, materialParameters(descriptor));
    this.ecs.add(entity, Collider3, {
      body,
      shape,
      localPosition,
      localOrientation,
      density: material.density,
      friction: material.friction,
      restitution: material.restitution,
      ...filterParameters(descriptor),
      isSensor: descriptor.isSensor === true,
    });
    this.finishCollider(entity, body);
    return entity as ColliderId;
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
    this.queryBounds(new Float64Array([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]), visit);
  }

  // ------------------------------------------------------ dimension hooks

  protected applyForceFields(): void {
    for (const field of this.forceFields) field.apply(this.bodies, this.dt);
  }

  protected integrateVelocities(): void {
    integrateVelocities3(this.bodies, this.gravity, this.dt);
  }

  protected prepareConstraints(): number {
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
    return this.constraints.size;
  }

  protected solveVelocities(): void {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    if (s.warmStarting) this.solver.warmStart(this.constraints, b);
    this.solver.solveVelocities(this.constraints, b, 1 / this.dt, s);
    this.solver.applyRestitution(this.constraints, b, s);
    storeContactImpulses3(this.constraints, this.contacts.contacts);
  }

  protected integratePositions(): void {
    integratePositions3(this.bodies, this.dt);
  }

  protected solvePositions(): void {
    if (this.solverSettings.positionIterations === 0 || this.constraints.size === 0) return;
    this.solver.solvePositions(this.constraints, this.bodies.columns, this.solverSettings);
    updateWorldInertias3(this.bodies);
  }

  protected clearForces(): void {
    clearForces3(this.bodies);
  }

  protected isResting(row: number, linear: number, angular: number): boolean {
    const v = this.bodies.columns.linearVelocity;
    const w = this.bodies.columns.angularVelocity;
    const i = row * 3;
    return (
      v[i]! * v[i]! + v[i + 1]! * v[i + 1]! + v[i + 2]! * v[i + 2]! < linear &&
      w[i]! * w[i]! + w[i + 1]! * w[i + 1]! + w[i + 2]! * w[i + 2]! < angular
    );
  }

  /** Combines the mass properties of a body's non-sensor colliders in its origin frame. */
  protected recomputeMass(body: Entity): void {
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

  protected onSettingsRefreshed(): void {
    const g = this.world.gravity;
    this.gravity.set(g[0]!, g[1]!, g[2]!);
  }

  protected jointFeatures(type: number): number {
    return type === JOINT3_DISTANCE || type === JOINT3_REVOLUTE || type === JOINT3_PRISMATIC
      ? JOINT_LIMIT | JOINT_MOTOR | JOINT_SPRING
      : 0;
  }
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
