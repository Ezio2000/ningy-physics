import { type Entity, ValidationError, StrictMath } from "@ningy/physics-core";
import {
  ColliderStore2,
  type ContactDispatcher2,
  ContactManager2,
  type RaycastHit2,
  type RaycastOptions,
  createDefaultDispatcher2,
  raycastColliders2,
} from "@ningy/physics-collision";
import {
  ContactConstraintStore2,
  JOINT2_DISTANCE,
  JOINT2_MOUSE,
  JOINT2_PRISMATIC,
  JOINT2_REVOLUTE,
  JOINT2_WELD,
  JOINT_COLLIDE_CONNECTED,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  type JointInit2,
  JointStore2,
  prepareContactConstraints2,
  prepareJoints2,
  relativeAngle2,
  storeContactImpulses2,
  wrapAngle,
} from "@ningy/physics-constraints";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  type BodyId,
  type ForceField2,
  LOCK_ROTATION_Z,
  RigidBodyStore2,
  bodyTypeCode,
  clearForces2,
  integratePositions2,
  integrateVelocities2,
} from "@ningy/physics-dynamics";
import { MassProperties2 } from "@ningy/physics-geometry";
import { Vector2 } from "@ningy/physics-math";
import {
  type ContactSolver2,
  SequentialImpulseSolver2,
  solveJointPositions2,
  solveJointVelocities2,
  warmStartJoints2,
} from "@ningy/physics-solver";
import { jointFeatureValues, validateSpring } from "../shared/joint-options.js";
import type { ContinuousSettings } from "../shared/continuous-settings.js";
import { ContinuousSolver2 } from "./continuous2.js";
import {
  type ColliderId,
  type JointId,
  PhysicsWorldBase,
  type WorldConfigurationBase,
  type WorldOptionsBase,
  bodyParameters,
  filterParameters,
  materialParameters,
  requireBodyType,
} from "../shared/physics-world-base.js";
import { Collider2, ContactBegan2, ContactEnded2, Joint2, RigidBody2 } from "./components2.js";
import {
  type BodyDescriptor2,
  type ColliderDescriptor2,
  type JointDescriptor2,
  type Vector2Input,
  requireFinite,
  toVector2,
} from "./descriptors2.js";

/** World-level configuration of a 2D world. */
export interface WorldConfiguration2 extends WorldConfigurationBase {
  /** Gravitational acceleration in m/s² as `[x, y]` (stored as the x, y components of `world.gravity`). */
  readonly gravity?: readonly [number, number];
}

export interface WorldOptions2 extends WorldConfiguration2, WorldOptionsBase {}

/**
 * 2D physics world on the shared {@link PhysicsWorldBase}: planar poses
 * (position and angle), scalar angular quantities, circles, polygons and
 * capsules, the planar block solver and distance, revolute, prismatic, weld
 * and mouse joints. Configuration, presets, lifecycle, islands, sleeping and
 * events behave exactly as in 3D.
 *
 * Each velocity iteration sweeps the joints, then the contacts, so both
 * converge together; each position iteration does the same and stops early
 * once joint errors are within the slops and no contact penetrates deeper
 * than three times the penetration slop.
 */
export class PhysicsWorld2D extends PhysicsWorldBase<
  RigidBodyStore2,
  ColliderStore2,
  ContactManager2,
  JointStore2
> {
  readonly forceFields: ForceField2[] = [];
  private readonly dispatcher: ContactDispatcher2;
  private readonly constraints = new ContactConstraintStore2();
  private readonly solver: ContactSolver2 = new SequentialImpulseSolver2();
  private readonly gravity = new Vector2();
  /** Joint position tolerances, refreshed with the solver settings. */
  private readonly jointSettings = {
    linearSlop: 0,
    angularSlop: 0,
    maxLinearCorrection: 0,
    maxAngularCorrection: 0,
  };
  private readonly continuous = new ContinuousSolver2();
  private readonly continuousSettings: ContinuousSettings = { threshold: 0, target: 0 };
  /** Bodies the solver moves this step: awake dynamic bodies. */
  private readonly isSimulated = (row: number): boolean => {
    const b = this.bodies.columns;
    return b.type[row] === BODY_DYNAMIC && (b.flags[row]! & BODY_AWAKE) !== 0;
  };

  constructor(options: WorldOptions2 = {}) {
    const dispatcher = createDefaultDispatcher2();
    super(
      {
        dimension: 2,
        bodies: new RigidBodyStore2(),
        colliders: new ColliderStore2(),
        joints: new JointStore2(),
        bodyComponent: RigidBody2,
        colliderComponent: Collider2,
        jointComponent: Joint2,
        createContacts: (colliders, broadPhase) =>
          new ContactManager2(colliders, broadPhase, dispatcher),
        began: ContactBegan2,
        ended: ContactEnded2,
      },
      options,
    );
    this.dispatcher = dispatcher;
    const { preset, clock, ecs, ...configuration } = options;
    this.initialize(preset, () => this.configure(configuration));
  }

  /** Applies world-level configuration in one transaction. */
  configure(patch: WorldConfiguration2): void {
    const { gravity, ...rest } = patch;
    if (gravity !== undefined) {
      if (!Array.isArray(gravity) || gravity.length !== 2)
        throw new ValidationError("gravity", "expected [x, y]");
    }
    this.setSharedConfiguration(
      rest,
      gravity === undefined ? undefined : [gravity[0], gravity[1], 0],
    );
  }

  // ---------------------------------------------------------------- bodies

  createBody(descriptor: BodyDescriptor2 = {}): BodyId {
    this.requireUsable();
    const type = requireBodyType(descriptor.type);
    const position = toVector2(descriptor.position ?? ZERO, "position");
    const angle = requireFinite(descriptor.angle ?? 0, "angle");
    // Everything is validated before the entity exists.
    const init = {
      type: bodyTypeCode(type),
      position,
      angle,
      ...(descriptor.linearVelocity && type !== "static"
        ? { linearVelocity: toVector2(descriptor.linearVelocity, "linearVelocity") }
        : {}),
      ...(descriptor.angularVelocity !== undefined && type !== "static"
        ? { angularVelocity: requireFinite(descriptor.angularVelocity, "angularVelocity") }
        : {}),
      locks: descriptor.fixedRotation === true ? LOCK_ROTATION_Z : 0,
    };
    const parameters = bodyParameters(descriptor);
    this.checkNewBody(parameters);
    const entity = this.ecs.spawn();
    this.registerBody(entity, parameters, descriptor.group);
    this.ecs.add(entity, RigidBody2, init);
    const row = this.finishBody(entity);
    this.bodies.setMassProperties(row, EMPTY_MASS);
    return entity as BodyId;
  }

  /** Body origin in world space. */
  getPosition(body: BodyId, out = new Vector2()): Vector2 {
    return this.bodies.getOrigin(this.requireBody(body), out);
  }

  /** Rotation in radians, in (−π, π]. */
  getAngle(body: BodyId): number {
    return this.bodies.getAngle(this.requireBody(body));
  }

  getCenterOfMass(body: BodyId, out = new Vector2()): Vector2 {
    return out.fromArray(this.bodies.columns.position, this.requireBody(body) * 2);
  }

  getLinearVelocity(body: BodyId, out = new Vector2()): Vector2 {
    return out.fromArray(this.bodies.columns.linearVelocity, this.requireBody(body) * 2);
  }

  getAngularVelocity(body: BodyId): number {
    return this.bodies.columns.angularVelocity[this.requireBody(body)]!;
  }

  setPosition(body: BodyId, position: Vector2Input): void {
    const row = this.requireBody(body);
    this.bodies.setOrigin(row, toVector2(position, "position", SCRATCH));
    this.wake(row);
    this.updateBodyColliders(body);
  }

  setAngle(body: BodyId, angle: number): void {
    const row = this.requireBody(body);
    this.bodies.setAngle(row, requireFinite(angle, "angle"));
    this.wake(row);
    this.updateBodyColliders(body);
  }

  setLinearVelocity(body: BodyId, velocity: Vector2Input): void {
    const row = this.requireMovable(body);
    toVector2(velocity, "velocity", SCRATCH).toArray(this.bodies.columns.linearVelocity, row * 2);
    this.wake(row);
  }

  setAngularVelocity(body: BodyId, velocity: number): void {
    const row = this.requireMovable(body);
    this.bodies.columns.angularVelocity[row] = requireFinite(velocity, "velocity");
    this.wake(row);
  }

  applyForce(body: BodyId, force: Vector2Input, point?: Vector2Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.bodies.applyForce(
      row,
      toVector2(force, "force", SCRATCH),
      point && toVector2(point, "point", SCRATCH2),
    );
    this.wake(row);
  }

  applyTorque(body: BodyId, torque: number): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.bodies.applyTorque(row, requireFinite(torque, "torque"));
    this.wake(row);
  }

  applyImpulse(body: BodyId, impulse: Vector2Input, point?: Vector2Input): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.wake(row);
    this.bodies.applyImpulse(
      row,
      toVector2(impulse, "impulse", SCRATCH),
      point && toVector2(point, "point", SCRATCH2),
    );
  }

  applyAngularImpulse(body: BodyId, impulse: number): void {
    const row = this.requireBody(body);
    if (!this.bodies.isDynamic(row)) return;
    this.wake(row);
    this.bodies.applyAngularImpulse(row, requireFinite(impulse, "impulse"));
  }

  // ------------------------------------------------------------- colliders

  createCollider(body: BodyId, descriptor: ColliderDescriptor2): ColliderId {
    this.requireUsable();
    this.requireBody(body);
    const shape = descriptor.shape;
    if (shape === undefined || typeof shape.computeAabb !== "function") {
      throw new ValidationError("shape", "expected a collision shape");
    }
    if (!this.dispatcher.supports(shape.type, shape.type)) {
      throw new ValidationError("shape", `shape type ${shape.type} has no contact generator`);
    }
    const localPosition = toVector2(descriptor.position ?? ZERO, "position");
    const localAngle = requireFinite(descriptor.angle ?? 0, "angle");
    const filter = filterParameters(descriptor);
    const materialPatch = materialParameters(descriptor);
    this.checkNewCollider(materialPatch);
    const entity = this.ecs.spawn();
    const material = this.registerColliderMaterial(entity, materialPatch);
    this.ecs.add(entity, Collider2, {
      body,
      shape,
      localPosition,
      localAngle,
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
  createJoint(descriptor: JointDescriptor2): JointId {
    this.requireUsable();
    const init = this.jointInit(descriptor);
    const entity = this.ecs.spawn();
    this.ecs.add(entity, Joint2, init);
    this.finishJoint(entity);
    return entity as JointId;
  }

  /** Moves the world target of a mouse joint. */
  setMouseTarget(joint: JointId, target: Vector2Input): void {
    this.requireUsable();
    const row = this.requireJointType(joint, JOINT2_MOUSE, "a mouse joint");
    const j = this.joints.columns;
    toVector2(target, "target", SCRATCH).toArray(j.target, row * 2);
    const body = this.bodies.rowOf(j.bodyB[row]! as Entity);
    this.wake(body);
  }

  /** Relative angle θB − θA minus the reference angle of a revolute, prismatic or weld joint, in (−π, π]. */
  getJointAngle(joint: JointId): number {
    const row = this.requireJoint(joint);
    const j = this.joints.columns;
    const type = j.type[row]!;
    if (type !== JOINT2_REVOLUTE && type !== JOINT2_PRISMATIC && type !== JOINT2_WELD) {
      throw new ValidationError("joint", "only revolute, prismatic and weld joints have an angle");
    }
    const a = this.bodies.rowOf(j.bodyA[row]! as Entity);
    const b = this.bodies.rowOf(j.bodyB[row]! as Entity);
    return wrapAngle(relativeAngle2(this.bodies.columns.rotation, a, b) - j.referenceAngle[row]!);
  }

  /** Translation of a prismatic joint along its axis (zero at creation). */
  getJointTranslation(joint: JointId): number {
    const row = this.requireJointType(joint, JOINT2_PRISMATIC, "a prismatic joint");
    const j = this.joints.columns;
    const a = this.bodies.rowOf(j.bodyA[row]! as Entity);
    const b = this.bodies.rowOf(j.bodyB[row]! as Entity);
    const pa = this.anchorWorld(a, j.localAnchorA, row, SCRATCH);
    const pb = this.anchorWorld(b, j.localAnchorB, row, SCRATCH2);
    const r = this.bodies.columns.rotation;
    const lx = j.localAxisA[row * 2]!;
    const ly = j.localAxisA[row * 2 + 1]!;
    const ax = r[a * 2]! * lx - r[a * 2 + 1]! * ly;
    const ay = r[a * 2 + 1]! * lx + r[a * 2]! * ly;
    return (pb.x - pa.x) * ax + (pb.y - pa.y) * ay;
  }

  /**
   * Constraint force the joint applied to body B during the last sub-step
   * (N); body A received the opposite. Zero before the first step.
   */
  getJointForce(joint: JointId, out = new Vector2()): Vector2 {
    const row = this.requireJoint(joint);
    if (this.dt === 0) return out.set(0, 0);
    const j = this.joints.columns;
    const i0 = j.impulse[row * 3]!;
    const i1 = j.impulse[row * 3 + 1]!;
    const axial =
      j.springImpulse[row]! + j.motorImpulse[row]! + j.lowerImpulse[row]! - j.upperImpulse[row]!;
    const ax = j.axis[row * 2]!;
    const ay = j.axis[row * 2 + 1]!;
    const inverseDt = 1 / this.dt;
    switch (j.type[row]) {
      case JOINT2_DISTANCE:
        return out.set((i0 + axial) * ax * inverseDt, (i0 + axial) * ay * inverseDt);
      case JOINT2_PRISMATIC:
        // Perpendicular impulse along (−ay, ax) plus the axial rows.
        return out.set((-ay * i0 + ax * axial) * inverseDt, (ax * i0 + ay * axial) * inverseDt);
      default:
        return out.set(i0 * inverseDt, i1 * inverseDt);
    }
  }

  /** Constraint torque the joint applied to body B during the last sub-step (N·m). */
  getJointTorque(joint: JointId): number {
    const row = this.requireJoint(joint);
    if (this.dt === 0) return 0;
    const j = this.joints.columns;
    switch (j.type[row]) {
      case JOINT2_REVOLUTE:
        return (
          (j.springImpulse[row]! +
            j.motorImpulse[row]! +
            j.lowerImpulse[row]! -
            j.upperImpulse[row]!) /
          this.dt
        );
      case JOINT2_PRISMATIC:
        return j.impulse[row * 3 + 1]! / this.dt;
      case JOINT2_WELD:
        return j.impulse[row * 3 + 2]! / this.dt;
      default:
        return 0;
    }
  }

  // --------------------------------------------------------------- queries

  raycast(
    origin: Vector2Input,
    direction: Vector2Input,
    maxDistance: number,
    options?: RaycastOptions,
  ): (RaycastHit2 & { readonly body: BodyId; readonly collider: ColliderId }) | undefined {
    this.syncColliderBodyRows();
    return raycastColliders2(
      this.broadPhase,
      this.colliders,
      toVector2(origin, "origin"),
      toVector2(direction, "direction"),
      maxDistance,
      options,
    ) as (RaycastHit2 & { readonly body: BodyId; readonly collider: ColliderId }) | undefined;
  }

  /** Visits colliders whose fat bounds overlap the rectangle `[min, max]`; return false to stop. */
  queryAabb(min: Vector2Input, max: Vector2Input, visit: (collider: ColliderId) => boolean): void {
    const lo = toVector2(min, "min");
    const hi = toVector2(max, "max");
    this.queryBounds(new Float64Array([lo.x, lo.y, 0, hi.x, hi.y, 0]), visit);
  }

  // ------------------------------------------------------ dimension hooks

  protected applyForceFields(): void {
    for (const field of this.forceFields) field.apply(this.bodies, this.dt);
  }

  protected integrateVelocities(): void {
    integrateVelocities2(this.bodies, this.gravity, this.dt);
  }

  protected prepareConstraints(): number {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    const warmStartFactor = s.warmStarting ? s.warmStartFactor : 0;
    prepareContactConstraints2(
      this.constraints,
      this.contacts.contacts,
      this.colliders,
      b,
      this.isSimulated,
      warmStartFactor,
    );
    if (this.joints.size > 0) {
      prepareJoints2(this.joints, b, this.isSimulated, this.dt, warmStartFactor);
    }
    return this.constraints.size + this.joints.size;
  }

  protected solveVelocities(): void {
    const b = this.bodies.columns;
    const s = this.solverSettings;
    const joints = this.joints;
    const hasJoints = joints.size > 0;
    if (s.warmStarting) {
      if (hasJoints) warmStartJoints2(joints, b);
      this.solver.warmStart(this.constraints, b);
    }
    const inverseDt = 1 / this.dt;
    for (let iteration = 0; iteration < s.velocityIterations; iteration++) {
      if (hasJoints) solveJointVelocities2(joints, b, this.dt);
      this.solver.solveVelocityIteration(this.constraints, b, inverseDt, s, iteration);
    }
    this.solver.applyRestitution(this.constraints, b, s);
    storeContactImpulses2(this.constraints, this.contacts.contacts);
  }

  protected integratePositions(): void {
    if (this.collision.continuous) this.continuous.saveStartPoses(this.bodies);
    integratePositions2(this.bodies, this.dt);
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

  protected solvePositions(): void {
    const s = this.solverSettings;
    const hasJoints = this.joints.size > 0;
    const hasContacts = this.constraints.size > 0;
    if (s.positionIterations === 0 || (!hasJoints && !hasContacts)) return;
    const b = this.bodies.columns;
    for (let iteration = 0; iteration < s.positionIterations; iteration++) {
      const areJointsSolved =
        !hasJoints || solveJointPositions2(this.joints, b, this.jointSettings);
      const minSeparation = hasContacts
        ? this.solver.solvePositionIteration(this.constraints, b, s)
        : 0;
      if (areJointsSolved && minSeparation >= -3 * s.penetrationSlop) break;
    }
  }

  protected clearForces(): void {
    clearForces2(this.bodies);
  }

  protected isResting(row: number, linear: number, angular: number): boolean {
    const v = this.bodies.columns.linearVelocity;
    const w = this.bodies.columns.angularVelocity[row]!;
    return (
      v[row * 2]! * v[row * 2]! + v[row * 2 + 1]! * v[row * 2 + 1]! < linear && w * w < angular
    );
  }

  /**
   * Combines non-sensor colliders in the body origin frame: centroid
   * c = Σ mᵢcᵢ / M and, by the parallel axis theorem, I = Σ (Iᵢ + mᵢ|cᵢ − c|²).
   */
  protected recomputeMass(body: Entity): void {
    const row = this.bodies.rowOf(body);
    if (row < 0) return;
    const c = this.colliders.columns;
    let mass = 0;
    let cx = 0;
    let cy = 0;
    let inertiaAtOrigin = 0;
    for (const collider of this.bodyColliders.get(body) ?? []) {
      const colliderRow = this.colliders.rowOf(collider);
      if (colliderRow < 0 || this.colliders.isSensor(colliderRow)) continue;
      this.colliders.shape(colliderRow).computeMassProperties(c.density[colliderRow]!, PART_MASS);
      const qc = c.localRotation[colliderRow * 2]!;
      const qs = c.localRotation[colliderRow * 2 + 1]!;
      const px =
        c.localPosition[colliderRow * 2]! + qc * PART_MASS.center.x - qs * PART_MASS.center.y;
      const py =
        c.localPosition[colliderRow * 2 + 1]! + qs * PART_MASS.center.x + qc * PART_MASS.center.y;
      mass += PART_MASS.mass;
      cx += PART_MASS.mass * px;
      cy += PART_MASS.mass * py;
      inertiaAtOrigin += PART_MASS.inertia + PART_MASS.mass * (px * px + py * py);
    }
    const total = TOTAL_MASS;
    total.mass = mass;
    if (mass > 0) {
      cx /= mass;
      cy /= mass;
    }
    total.center.set(cx, cy);
    total.inertia = inertiaAtOrigin - mass * (cx * cx + cy * cy);
    this.bodies.setMassProperties(row, total);
  }

  protected onSettingsRefreshed(): void {
    const g = this.world.gravity;
    this.gravity.set(g[0]!, g[1]!);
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
    return type === JOINT2_DISTANCE || type === JOINT2_REVOLUTE || type === JOINT2_PRISMATIC
      ? JOINT_LIMIT | JOINT_MOTOR | JOINT_SPRING
      : 0;
  }

  // ------------------------------------------------------------ internals

  /** Validates a joint descriptor and converts world anchors to body frames. */
  private jointInit(descriptor: JointDescriptor2): JointInit2 {
    if (!JOINT_TYPES.has(descriptor.type)) {
      throw new ValidationError("type", `unknown joint type "${String(descriptor.type)}"`);
    }
    if (descriptor.type === "mouse") {
      const row = this.requireBody(descriptor.body);
      const target = toVector2(descriptor.target, "target");
      const maxForce = requireFinite(descriptor.maxForce, "maxForce");
      if (maxForce < 0) throw new ValidationError("maxForce", "expected a non-negative number");
      const spring = validateSpring(descriptor.spring ?? MOUSE_SPRING, "spring");
      if (spring.hertz === 0)
        throw new ValidationError("spring.hertz", "expected a positive frequency");
      const anchor = this.toLocal(row, target, SCRATCH2);
      return {
        type: JOINT2_MOUSE,
        flags: 0,
        bodyA: descriptor.body,
        bodyB: descriptor.body,
        localAnchorA: [anchor.x, anchor.y],
        localAnchorB: [anchor.x, anchor.y],
        maxMotorForce: maxForce,
        hertz: spring.hertz,
        dampingRatio: spring.dampingRatio,
        target: [target.x, target.y],
      };
    }
    const rowA = this.requireBody(descriptor.bodyA);
    const rowB = this.requireBody(descriptor.bodyB);
    if (descriptor.bodyA === descriptor.bodyB) {
      throw new ValidationError("bodyB", "a joint needs two different bodies");
    }
    const bodies = { bodyA: descriptor.bodyA, bodyB: descriptor.bodyB };
    const currentAngle = relativeAngle2(this.bodies.columns.rotation, rowA, rowB);
    switch (descriptor.type) {
      case "distance": {
        const worldA = toVector2(descriptor.anchorA, "anchorA");
        const worldB = toVector2(descriptor.anchorB, "anchorB");
        const length = requireFinite(
          descriptor.length ?? StrictMath.hypot(worldB.x - worldA.x, worldB.y - worldA.y),
          "length",
        );
        if (length < 0) throw new ValidationError("length", "expected a non-negative number");
        const a = this.toLocal(rowA, worldA, SCRATCH);
        const b = this.toLocal(rowB, worldB, SCRATCH2);
        return {
          type: JOINT2_DISTANCE,
          ...bodies,
          ...jointFeatureValues(descriptor),
          localAnchorA: [a.x, a.y],
          localAnchorB: [b.x, b.y],
          length,
        };
      }
      case "revolute":
      case "prismatic":
      case "weld": {
        const anchor = toVector2(descriptor.anchor, "anchor");
        const referenceAngle = requireFinite(
          descriptor.referenceAngle ?? currentAngle,
          "referenceAngle",
        );
        const b = this.toLocal(rowB, anchor, SCRATCH2);
        const localAnchorB = [b.x, b.y] as const;
        const a = this.toLocal(rowA, anchor, SCRATCH);
        const localAnchorA = [a.x, a.y] as const;
        if (descriptor.type === "weld") {
          const linear = validateSpring(descriptor.linearSpring ?? RIGID, "linearSpring");
          const angular = validateSpring(descriptor.angularSpring ?? RIGID, "angularSpring");
          return {
            type: JOINT2_WELD,
            ...bodies,
            flags: descriptor.collideConnected === true ? JOINT_COLLIDE_CONNECTED : 0,
            localAnchorA,
            localAnchorB,
            referenceAngle,
            hertz: linear.hertz,
            dampingRatio: linear.dampingRatio,
            angularHertz: angular.hertz,
            angularDampingRatio: angular.dampingRatio,
          };
        }
        if (descriptor.type === "revolute") {
          return {
            type: JOINT2_REVOLUTE,
            ...bodies,
            ...jointFeatureValues(descriptor),
            localAnchorA,
            localAnchorB,
            referenceAngle,
          };
        }
        const axis = toVector2(descriptor.axis, "axis");
        const length = axis.length();
        if (!(length > 1e-9)) throw new ValidationError("axis", "expected a non-zero direction");
        // Axis in body A's frame: Rᵀ(θA)·axis / |axis|.
        const r = this.bodies.columns.rotation;
        const cos = r[rowA * 2]!;
        const sin = r[rowA * 2 + 1]!;
        return {
          type: JOINT2_PRISMATIC,
          ...bodies,
          ...jointFeatureValues(descriptor),
          localAnchorA,
          localAnchorB,
          localAxisA: [
            (cos * axis.x + sin * axis.y) / length,
            (-sin * axis.x + cos * axis.y) / length,
          ],
          referenceAngle,
        };
      }
    }
  }

  /** World point → body origin frame: Rᵀ(θ)·(p − origin). */
  private toLocal(row: number, point: Vector2, out: Vector2): Vector2 {
    const origin = this.bodies.getOrigin(row, ORIGIN_SCRATCH);
    const r = this.bodies.columns.rotation;
    const cos = r[row * 2]!;
    const sin = r[row * 2 + 1]!;
    const dx = point.x - origin.x;
    const dy = point.y - origin.y;
    return out.set(cos * dx + sin * dy, -sin * dx + cos * dy);
  }

  /** Body origin frame anchor (column `local`, joint `row`) → world point. */
  private anchorWorld(body: number, local: Float64Array, row: number, out: Vector2): Vector2 {
    const origin = this.bodies.getOrigin(body, ORIGIN_SCRATCH);
    const r = this.bodies.columns.rotation;
    const cos = r[body * 2]!;
    const sin = r[body * 2 + 1]!;
    const lx = local[row * 2]!;
    const ly = local[row * 2 + 1]!;
    return out.set(origin.x + cos * lx - sin * ly, origin.y + sin * lx + cos * ly);
  }

  private requireJointType(joint: JointId, type: number, name: string): number {
    const row = this.requireJoint(joint);
    if (this.joints.columns.type[row] !== type) {
      throw new ValidationError("joint", `expected ${name}`);
    }
    return row;
  }
}

/** Module-private temporaries; never escape a method call. */
const ZERO = Object.freeze([0, 0] as const);
const EMPTY_MASS = new MassProperties2();
const TOTAL_MASS = new MassProperties2();
const PART_MASS = new MassProperties2();
const SCRATCH = new Vector2();
const SCRATCH2 = new Vector2();
const ORIGIN_SCRATCH = new Vector2();
const RIGID = Object.freeze({ hertz: 0 });
const JOINT_TYPES: ReadonlySet<string> = new Set([
  "distance",
  "revolute",
  "prismatic",
  "weld",
  "mouse",
]);
const MOUSE_SPRING = Object.freeze({ hertz: 5, dampingRatio: 0.7 });
