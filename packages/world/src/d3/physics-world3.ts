import { type Entity, ValidationError, StrictMath } from "@ningy/physics-core";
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
  JOINT3_FIXED,
  JOINT3_MOUSE,
  JOINT3_PRISMATIC,
  JOINT3_REVOLUTE,
  JOINT3_SPHERICAL,
  JOINT_COLLIDE_CONNECTED,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  type JointInit3,
  JointStore3,
  jointFrames3,
  multiplyQuaternions,
  prepareContactConstraints3,
  prepareJoints3,
  rotateVector,
  storeContactImpulses3,
  twistAngle,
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
import {
  type ContactSolver3,
  SequentialImpulseSolver3,
  solveJointPositions3,
  solveJointVelocities3,
  warmStartJoints3,
} from "@ningy/physics-solver";
import { jointFeatureValues, validateSpring } from "../shared/joint-options.js";
import { requireFinite } from "../shared/validation.js";
import type { ContinuousSettings } from "../shared/continuous-settings.js";
import { ContinuousSolver3 } from "./continuous3.js";
import {
  type ColliderId,
  type ConfigurableSystem,
  type JointId,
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
  type JointDescriptor3,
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
 * adds 3D poses, quaternion rotations, inertia tensors, the 3D kernels and
 * spherical, revolute, prismatic, fixed, distance and mouse joints. As in
 * 2D, each velocity and position iteration sweeps the joints before the
 * contacts.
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
  /** Joint position tolerances, refreshed with the solver settings. */
  private readonly jointSettings = {
    linearSlop: 0,
    angularSlop: 0,
    maxLinearCorrection: 0,
    maxAngularCorrection: 0,
  };
  private readonly continuous = new ContinuousSolver3();
  private readonly continuousSettings: ContinuousSettings = { threshold: 0, target: 0 };
  /** Bodies the solver moves this step: awake dynamic bodies. */
  private readonly isSimulated = (row: number): boolean => {
    const b = this.bodies.columns;
    return b.type[row] === BODY_DYNAMIC && (b.flags[row]! & BODY_AWAKE) !== 0;
  };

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
    // Everything is validated before the entity exists.
    const init = {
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
    };
    const parameters = bodyParameters(descriptor);
    this.checkNewBody(parameters);
    const entity = this.ecs.spawn();
    this.registerBody(entity, parameters, descriptor.group);
    this.ecs.add(entity, RigidBody3, init);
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
    const filter = filterParameters(descriptor);
    const materialPatch = materialParameters(descriptor);
    this.checkNewCollider(materialPatch);
    const entity = this.ecs.spawn();
    const material = this.registerColliderMaterial(entity, materialPatch);
    this.ecs.add(entity, Collider3, {
      body,
      shape,
      localPosition,
      localOrientation,
      density: material.density,
      friction: material.friction,
      restitution: material.restitution,
      ...filter,
      isSensor: descriptor.isSensor === true,
    });
    this.finishCollider(entity, body);
    return entity as ColliderId;
  }

  // ---------------------------------------------------------------- joints

  /**
   * Connects two bodies (one for a mouse joint). Anchors and axes are world
   * values at creation; the joint stores them in the body frames. Unless
   * `collideConnected` is set, the bodies stop colliding with each other.
   */
  createJoint(descriptor: JointDescriptor3): JointId {
    this.requireUsable();
    const init = this.jointInit(descriptor);
    const entity = this.ecs.spawn();
    this.ecs.add(entity, Joint3, init);
    this.finishJoint(entity);
    return entity as JointId;
  }

  /** Moves the world target of a mouse joint. */
  setMouseTarget(joint: JointId, target: Vector3Input): void {
    this.requireUsable();
    const row = this.requireJointType(joint, JOINT3_MOUSE, "a mouse joint");
    const j = this.joints.columns;
    toVector3(target, "target", SCRATCH).toArray(j.target, row * 3);
    this.wake(this.bodies.rowOf(j.bodyB[row]! as Entity));
  }

  /** Rotation of a revolute joint about its axis since creation, in (−π, π]. */
  getJointAngle(joint: JointId): number {
    const row = this.requireJointType(joint, JOINT3_REVOLUTE, "a revolute joint");
    const j = this.joints.columns;
    const a = this.bodies.rowOf(j.bodyA[row]! as Entity);
    const b = this.bodies.rowOf(j.bodyB[row]! as Entity);
    jointFrames3(j, row, this.bodies.columns.orientation, a, b, FRAMES);
    return twistAngle(FRAMES);
  }

  /** Translation of a prismatic joint along its axis (zero at creation). */
  getJointTranslation(joint: JointId): number {
    const row = this.requireJointType(joint, JOINT3_PRISMATIC, "a prismatic joint");
    const j = this.joints.columns;
    const a = this.bodies.rowOf(j.bodyA[row]! as Entity);
    const b = this.bodies.rowOf(j.bodyB[row]! as Entity);
    const pa = this.anchorWorld(a, j.localAnchorA, row, SCRATCH);
    const pb = this.anchorWorld(b, j.localAnchorB, row, SCRATCH2);
    jointFrames3(j, row, this.bodies.columns.orientation, a, b, FRAMES);
    rotateVector(FRAMES, 0, 1, 0, 0, AXIS, 0);
    return (pb.x - pa.x) * AXIS[0]! + (pb.y - pa.y) * AXIS[1]! + (pb.z - pa.z) * AXIS[2]!;
  }

  /**
   * Constraint force the joint applied to body B during the last sub-step
   * (N); body A received the opposite. Zero before the first step.
   */
  getJointForce(joint: JointId, out = new Vector3()): Vector3 {
    const row = this.requireJoint(joint);
    if (this.dt === 0) return out.set(0, 0, 0);
    const j = this.joints.columns;
    const r3 = row * 3;
    const type = j.type[row]!;
    const axial =
      j.springImpulse[row]! + j.motorImpulse[row]! + j.lowerImpulse[row]! - j.upperImpulse[row]!;
    const inverseDt = 1 / this.dt;
    if (type === JOINT3_DISTANCE) {
      const total = (j.impulse[r3]! + axial) * inverseDt;
      return out.set(total * j.axis[r3]!, total * j.axis[r3 + 1]!, total * j.axis[r3 + 2]!);
    }
    const along = type === JOINT3_PRISMATIC ? axial : 0;
    return out.set(
      (j.impulse[r3]! + along * j.axis[r3]!) * inverseDt,
      (j.impulse[r3 + 1]! + along * j.axis[r3 + 1]!) * inverseDt,
      (j.impulse[r3 + 2]! + along * j.axis[r3 + 2]!) * inverseDt,
    );
  }

  /** Constraint torque the joint applied to body B during the last sub-step (N·m). */
  getJointTorque(joint: JointId, out = new Vector3()): Vector3 {
    const row = this.requireJoint(joint);
    if (this.dt === 0) return out.set(0, 0, 0);
    const j = this.joints.columns;
    const r3 = row * 3;
    const type = j.type[row]!;
    if (type !== JOINT3_REVOLUTE && type !== JOINT3_PRISMATIC && type !== JOINT3_FIXED) {
      return out.set(0, 0, 0);
    }
    const axial =
      type === JOINT3_REVOLUTE
        ? j.springImpulse[row]! + j.motorImpulse[row]! + j.lowerImpulse[row]! - j.upperImpulse[row]!
        : 0;
    const inverseDt = 1 / this.dt;
    return out.set(
      (j.angularImpulse[r3]! + axial * j.axis[r3]!) * inverseDt,
      (j.angularImpulse[r3 + 1]! + axial * j.axis[r3 + 1]!) * inverseDt,
      (j.angularImpulse[r3 + 2]! + axial * j.axis[r3 + 2]!) * inverseDt,
    );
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
    const warmStartFactor = s.warmStarting ? s.warmStartFactor : 0;
    prepareContactConstraints3(
      this.constraints,
      this.contacts.contacts,
      this.colliders,
      b,
      this.isSimulated,
      warmStartFactor,
    );
    if (this.joints.size > 0) {
      prepareJoints3(this.joints, b, this.isSimulated, this.dt, warmStartFactor);
    }
    return this.constraints.size + this.joints.size;
  }

  protected solveVelocities(): void {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    const joints = this.joints;
    const hasJoints = joints.size > 0;
    if (s.warmStarting) {
      if (hasJoints) warmStartJoints3(joints, b);
      this.solver.warmStart(this.constraints, b);
    }
    const inverseDt = 1 / this.dt;
    for (let iteration = 0; iteration < s.velocityIterations; iteration++) {
      if (hasJoints) solveJointVelocities3(joints, b, this.dt);
      this.solver.solveVelocityIteration(this.constraints, b, inverseDt, s, iteration);
    }
    this.solver.applyRestitution(this.constraints, b, s);
    storeContactImpulses3(this.constraints, this.contacts.contacts);
  }

  protected integratePositions(): void {
    if (this.collision.continuous) this.continuous.saveStartPoses(this.bodies);
    integratePositions3(this.bodies, this.dt);
  }

  protected solvePositions(): void {
    const s = this.solverSettings;
    const hasJoints = this.joints.size > 0;
    const hasContacts = this.constraints.size > 0;
    if (s.positionIterations === 0 || (!hasJoints && !hasContacts)) return;
    const b = this.bodies.columns;
    for (let iteration = 0; iteration < s.positionIterations; iteration++) {
      const areJointsSolved =
        !hasJoints || solveJointPositions3(this.joints, b, this.jointSettings);
      const minSeparation = hasContacts
        ? this.solver.solvePositionIteration(this.constraints, b, s)
        : 0;
      if (areJointsSolved && minSeparation >= -3 * s.penetrationSlop) break;
    }
    updateWorldInertias3(this.bodies);
  }

  protected solveContinuous(): number {
    return this.continuous.solve(
      this.bodies,
      this.colliders,
      this.bodyColliders,
      this.broadPhase,
      this.canCollideContinuous,
      this.continuousSettings,
    );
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
    const s = this.solverSettings;
    const joint = this.jointSettings;
    joint.linearSlop = s.penetrationSlop;
    joint.angularSlop = s.angularSlop;
    joint.maxLinearCorrection = s.maxCorrection;
    joint.maxAngularCorrection = s.maxAngularCorrection;
    this.continuousSettings.threshold = this.collision.continuousThreshold;
    this.continuousSettings.target = s.penetrationSlop;
  }

  protected jointFeatures(type: number): number {
    return type === JOINT3_DISTANCE || type === JOINT3_REVOLUTE || type === JOINT3_PRISMATIC
      ? JOINT_LIMIT | JOINT_MOTOR | JOINT_SPRING
      : 0;
  }

  // ------------------------------------------------------------ internals

  /** Validates a joint descriptor and converts world anchors and axes to body frames. */
  private jointInit(descriptor: JointDescriptor3): JointInit3 {
    if (!JOINT_TYPES.has(descriptor.type)) {
      throw new ValidationError("type", `unknown joint type "${String(descriptor.type)}"`);
    }
    if (descriptor.type === "mouse") {
      const row = this.requireBody(descriptor.body);
      const target = toVector3(descriptor.target, "target");
      const maxForce = requireFinite(descriptor.maxForce, "maxForce");
      if (maxForce < 0) throw new ValidationError("maxForce", "expected a non-negative number");
      const spring = validateSpring(descriptor.spring ?? MOUSE_SPRING, "spring");
      if (spring.hertz === 0) {
        throw new ValidationError("spring.hertz", "expected a positive frequency");
      }
      const anchor = this.toLocal(row, target);
      return {
        type: JOINT3_MOUSE,
        flags: 0,
        bodyA: descriptor.body,
        bodyB: descriptor.body,
        localAnchorA: anchor,
        localAnchorB: anchor,
        maxMotorForce: maxForce,
        hertz: spring.hertz,
        dampingRatio: spring.dampingRatio,
        target: [target.x, target.y, target.z],
      };
    }
    const rowA = this.requireBody(descriptor.bodyA);
    const rowB = this.requireBody(descriptor.bodyB);
    if (descriptor.bodyA === descriptor.bodyB) {
      throw new ValidationError("bodyB", "a joint needs two different bodies");
    }
    const bodies = { bodyA: descriptor.bodyA, bodyB: descriptor.bodyB };
    if (descriptor.type === "distance") {
      const worldA = toVector3(descriptor.anchorA, "anchorA", SCRATCH);
      const worldB = toVector3(descriptor.anchorB, "anchorB", SCRATCH2);
      const length = requireFinite(
        descriptor.length ??
          StrictMath.hypot(worldB.x - worldA.x, worldB.y - worldA.y, worldB.z - worldA.z),
        "length",
      );
      if (length < 0) throw new ValidationError("length", "expected a non-negative number");
      return {
        type: JOINT3_DISTANCE,
        ...bodies,
        ...jointFeatureValues(descriptor),
        localAnchorA: this.toLocal(rowA, worldA),
        localAnchorB: this.toLocal(rowB, worldB),
        length,
      };
    }
    const anchor = toVector3(descriptor.anchor, "anchor", SCRATCH);
    const localAnchorA = this.toLocal(rowA, anchor);
    const localAnchorB = this.toLocal(rowB, anchor);
    // World joint frame: x along the axis (identity for spherical and fixed joints).
    if (descriptor.type === "revolute" || descriptor.type === "prismatic") {
      const axis = toVector3(descriptor.axis, "axis", SCRATCH2);
      const length = axis.length();
      if (!(length > 1e-9)) throw new ValidationError("axis", "expected a non-zero direction");
      frameFromAxis(axis.x / length, axis.y / length, axis.z / length, FRAMES);
    } else {
      FRAMES.set(IDENTITY, 0);
    }
    const o = this.bodies.columns.orientation;
    // Body frames fA = qA⁻¹·F and fB = qB⁻¹·F, so qA·fA = qB·fB = F now.
    const localFrameA = conjugateTimes(o, rowA * 4, FRAMES);
    const localFrameB = conjugateTimes(o, rowB * 4, FRAMES);
    const frames = { localAnchorA, localAnchorB, localFrameA, localFrameB };
    switch (descriptor.type) {
      case "spherical":
        return {
          type: JOINT3_SPHERICAL,
          ...bodies,
          flags: descriptor.collideConnected === true ? JOINT_COLLIDE_CONNECTED : 0,
          ...frames,
        };
      case "fixed": {
        const linear = validateSpring(descriptor.linearSpring ?? RIGID, "linearSpring");
        const angular = validateSpring(descriptor.angularSpring ?? RIGID, "angularSpring");
        return {
          type: JOINT3_FIXED,
          ...bodies,
          flags: descriptor.collideConnected === true ? JOINT_COLLIDE_CONNECTED : 0,
          ...frames,
          hertz: linear.hertz,
          dampingRatio: linear.dampingRatio,
          angularHertz: angular.hertz,
          angularDampingRatio: angular.dampingRatio,
        };
      }
      default:
        return {
          type: descriptor.type === "revolute" ? JOINT3_REVOLUTE : JOINT3_PRISMATIC,
          ...bodies,
          ...jointFeatureValues(descriptor),
          ...frames,
        };
    }
  }

  /** World point → body origin frame: R(q)ᵀ·(p − origin). */
  private toLocal(row: number, point: Vector3): [number, number, number] {
    const origin = this.bodies.getOrigin(row, ORIGIN_SCRATCH);
    const o = this.bodies.columns.orientation;
    // Rotating by the conjugate quaternion applies Rᵀ.
    CONJUGATE[0] = -o[row * 4]!;
    CONJUGATE[1] = -o[row * 4 + 1]!;
    CONJUGATE[2] = -o[row * 4 + 2]!;
    CONJUGATE[3] = o[row * 4 + 3]!;
    rotateVector(CONJUGATE, 0, point.x - origin.x, point.y - origin.y, point.z - origin.z, AXIS, 0);
    return [AXIS[0]!, AXIS[1]!, AXIS[2]!];
  }

  /** Body origin frame anchor (column `local`, joint `row`) → world point. */
  private anchorWorld(body: number, local: Float64Array, row: number, out: Vector3): Vector3 {
    const origin = this.bodies.getOrigin(body, ORIGIN_SCRATCH);
    rotateVector(
      this.bodies.columns.orientation,
      body * 4,
      local[row * 3]!,
      local[row * 3 + 1]!,
      local[row * 3 + 2]!,
      AXIS,
      0,
    );
    return out.set(origin.x + AXIS[0]!, origin.y + AXIS[1]!, origin.z + AXIS[2]!);
  }

  private requireJointType(joint: JointId, type: number, name: string): number {
    const row = this.requireJoint(joint);
    if (this.joints.columns.type[row] !== type) {
      throw new ValidationError("joint", `expected ${name}`);
    }
    return row;
  }
}

/** Shortest-arc rotation taking the x axis to the unit vector (x, y, z), into out[0..3]. */
function frameFromAxis(x: number, y: number, z: number, out: Float64Array): void {
  if (x < -1 + 1e-12) {
    // Opposite to x: half a turn about z.
    out[0] = 0;
    out[1] = 0;
    out[2] = 1;
    out[3] = 0;
    return;
  }
  // q = normalize((x̂ × a, 1 + x̂·a)) with x̂ × a = (0, −z, y).
  const w = 1 + x;
  const inverseLength = 1 / Math.sqrt(z * z + y * y + w * w);
  out[0] = 0;
  out[1] = -z * inverseLength;
  out[2] = y * inverseLength;
  out[3] = w * inverseLength;
}

/** q⁻¹·frame for the unit quaternion at orientation[o..]. */
function conjugateTimes(
  orientation: Float64Array,
  o: number,
  frame: Float64Array,
): [number, number, number, number] {
  CONJUGATE[0] = -orientation[o]!;
  CONJUGATE[1] = -orientation[o + 1]!;
  CONJUGATE[2] = -orientation[o + 2]!;
  CONJUGATE[3] = orientation[o + 3]!;
  multiplyQuaternions(CONJUGATE, 0, frame, 0, PRODUCT, 0);
  return [PRODUCT[0]!, PRODUCT[1]!, PRODUCT[2]!, PRODUCT[3]!];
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
const ORIGIN_SCRATCH = new Vector3();
const FRAMES = new Float64Array(8);
const AXIS = new Float64Array(3);
const CONJUGATE = new Float64Array(4);
const PRODUCT = new Float64Array(4);
const RIGID = Object.freeze({ hertz: 0 });
const MOUSE_SPRING = Object.freeze({ hertz: 5, dampingRatio: 0.7 });
const JOINT_TYPES: ReadonlySet<string> = new Set([
  "spherical",
  "revolute",
  "prismatic",
  "fixed",
  "distance",
  "mouse",
]);
