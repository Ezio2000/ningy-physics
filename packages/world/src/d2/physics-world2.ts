import { type Entity, ValidationError } from "@ningy/physics-core";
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
  prepareContactConstraints2,
  storeContactImpulses2,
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
import { type ContactSolver2, SequentialImpulseSolver2 } from "@ningy/physics-solver";
import {
  type ColliderId,
  PhysicsWorldBase,
  type WorldConfigurationBase,
  type WorldOptionsBase,
  bodyParameters,
  filterParameters,
  materialParameters,
  requireBodyType,
} from "../shared/physics-world-base.js";
import { Collider2, ContactBegan2, ContactEnded2, RigidBody2 } from "./components2.js";
import {
  type BodyDescriptor2,
  type ColliderDescriptor2,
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
 * capsules, and the planar block solver. Configuration, presets, lifecycle,
 * islands, sleeping and events behave exactly as in 3D.
 */
export class PhysicsWorld2D extends PhysicsWorldBase<
  RigidBodyStore2,
  ColliderStore2,
  ContactManager2
> {
  readonly forceFields: ForceField2[] = [];
  private readonly dispatcher: ContactDispatcher2;
  private readonly constraints = new ContactConstraintStore2();
  private readonly solver: ContactSolver2 = new SequentialImpulseSolver2();
  private readonly gravity = new Vector2();

  constructor(options: WorldOptions2 = {}) {
    const dispatcher = createDefaultDispatcher2();
    super(
      {
        dimension: 2,
        bodies: new RigidBodyStore2(),
        colliders: new ColliderStore2(),
        bodyComponent: RigidBody2,
        colliderComponent: Collider2,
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
    const entity = this.ecs.spawn();
    this.registerBody(entity, bodyParameters(descriptor), descriptor.group);
    this.ecs.add(entity, RigidBody2, {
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
    });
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
    const entity = this.ecs.spawn();
    const material = this.registerColliderMaterial(entity, materialParameters(descriptor));
    this.ecs.add(entity, Collider2, {
      body,
      shape,
      localPosition,
      localAngle,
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
    prepareContactConstraints2(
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
    storeContactImpulses2(this.constraints, this.contacts.contacts);
  }

  protected integratePositions(): void {
    integratePositions2(this.bodies, this.dt);
  }

  protected solvePositions(): void {
    if (this.solverSettings.positionIterations === 0 || this.constraints.size === 0) return;
    this.solver.solvePositions(this.constraints, this.bodies.columns, this.solverSettings);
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
  }
}

/** Module-private temporaries; never escape a method call. */
const ZERO = Object.freeze([0, 0] as const);
const EMPTY_MASS = new MassProperties2();
const TOTAL_MASS = new MassProperties2();
const PART_MASS = new MassProperties2();
const SCRATCH = new Vector2();
const SCRATCH2 = new Vector2();
