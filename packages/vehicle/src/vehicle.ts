import { ContractError, ValidationError, StrictMath } from "@ningy/physics-core";
import { BODY_DYNAMIC, BODY_STATIC, type BodyId } from "@ningy/physics-dynamics";
import type { SystemContext } from "@ningy/physics-ecs";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  type ColliderId,
  type PhysicsWorld3D,
  STAGE,
  type Vector3Input,
  toVector3,
  worldSchema,
} from "@ningy/physics-world";

/** One wheel of a raycast vehicle. */
export interface WheelDescriptor {
  /** Suspension attachment in the chassis frame (body origin frame). */
  readonly position: Vector3Input;
  readonly radius: number;
  /** Suspension length (attachment to wheel centre) at which the spring is relaxed. */
  readonly restLength: number;
  /** Spring stiffness (N/m). */
  readonly stiffness: number;
  /** Damping of the suspension velocity (N·s/m). */
  readonly damping: number;
  /** Upper bound of the suspension force (N); default unbounded. */
  readonly maxSuspensionForce?: number;
  /** Tyre friction coefficient; the tyre force stays within μ·F_suspension. Default 1. */
  readonly friction?: number;
  /** Receives a share of the engine force. */
  readonly isDriven?: boolean;
  /** Turns with the steering angle. */
  readonly isSteered?: boolean;
  /**
   * Height (0–1) at which lateral tyre impulses act: 1 at the contact
   * point, 0 at the chassis centre of mass. Lower values reduce body roll
   * (Bullet's roll influence). Default 1.
   */
  readonly rollInfluence?: number;
}

export interface VehicleDescriptor {
  readonly chassis: BodyId;
  readonly wheels: readonly WheelDescriptor[];
  /** Chassis-frame up axis; suspensions extend along −up. Default +Y. */
  readonly up?: Vector3Input;
  /** Chassis-frame forward axis. Default +Z. */
  readonly forward?: Vector3Input;
}

/** Per-wheel state after the last sub-step. */
export interface WheelState {
  readonly isInContact: boolean;
  /** Current suspension length (rest length when airborne). */
  readonly suspensionLength: number;
  /** Suspension force along the contact normal (N). */
  readonly suspensionForce: number;
  /** Wheel spin angle (rad) and rate (rad/s) from rolling. */
  readonly spinAngle: number;
  readonly spinRate: number;
  /** Contact point and normal in world space (zero when airborne). */
  readonly contactPoint: Vector3;
  readonly contactNormal: Vector3;
  /** True when the tyre force hit the friction limit this sub-step (skidding). */
  readonly isSliding: boolean;
}

interface Wheel {
  readonly position: Vector3;
  readonly radius: number;
  readonly restLength: number;
  readonly stiffness: number;
  readonly damping: number;
  readonly maxSuspensionForce: number;
  readonly friction: number;
  readonly isDriven: boolean;
  readonly isSteered: boolean;
  readonly rollInfluence: number;
  /** Ground body under the wheel in the current sub-step. */
  ground: BodyId | undefined;
  isGroundDynamic: boolean;
  isGroundMoving: boolean;
  state: {
    isInContact: boolean;
    suspensionLength: number;
    suspensionForce: number;
    spinAngle: number;
    spinRate: number;
    contactPoint: Vector3;
    contactNormal: Vector3;
    isSliding: boolean;
  };
}

/** Plain copy of a {@link Vehicle}'s driver inputs and wheel states. */
export interface VehicleState {
  readonly engineForce: number;
  readonly brakeForce: number;
  readonly steering: number;
  readonly wheels: readonly {
    readonly isInContact: boolean;
    readonly suspensionLength: number;
    readonly suspensionForce: number;
    readonly spinAngle: number;
    readonly spinRate: number;
    readonly contactPoint: readonly number[];
    readonly contactNormal: readonly number[];
    readonly isSliding: boolean;
  }[];
}

function positive(value: number, path: string): number {
  if (!(value > 0) || !Number.isFinite(value)) {
    throw new ValidationError(path, "expected a positive finite number");
  }
  return value;
}

function nonNegative(value: number, path: string): number {
  if (!(value >= 0) || !Number.isFinite(value)) {
    throw new ValidationError(path, "expected a non-negative finite number");
  }
  return value;
}

const ORIGIN = new Vector3();
const ROTATION = new Quaternion();
const HARDPOINT = new Vector3();
const DOWN = new Vector3();
const UP_WORLD = new Vector3();
const FORWARD = new Vector3();
const SIDE = new Vector3();
const CENTER = new Vector3();
const VELOCITY = new Vector3();
const ANGULAR = new Vector3();
const ARM = new Vector3();
const IMPULSE = new Vector3();
const POINT = new Vector3();
const GROUND_VELOCITY = new Vector3();
const REACTION = new Vector3();
/** Sum of the impulses applied to the chassis this sub-step. */
const TOTAL = new Vector3();
/** Sum of the torques of those impulses about the centre of mass. */
const TOTAL_TORQUE = new Vector3();
const GROUND_CENTER = new Vector3();

/**
 * Raycast vehicle (after Bullet's btRaycastVehicle). The chassis is an
 * ordinary dynamic body; each wheel is a ray from its suspension
 * attachment along −up. Every sub-step, as a force stage between
 * `physics.forces` and velocity integration (so suspension and gravity
 * integrate together and a resting car sees no phantom damping):
 *
 * 1. suspension: F = k·compression + c·compression rate (≥ 0, ≤ max),
 *    applied as an impulse along the contact normal;
 * 2. tyre: the engine force (split over driven wheels) along the wheel's
 *    forward axis projected on the ground, braking that opposes the rolling
 *    velocity up to the brake force, and a lateral impulse cancelling
 *    sideways slip; together clamped to the friction circle μ·F·dt.
 *
 * Reactions go to dynamic ground bodies. Wheels have no rotational inertia:
 * the spin is kinematic (rolling speed / radius). The rays see collider
 * poses of the previous step: static ground is exact, moving ground lags
 * by one step.
 *
 * The chassis has no contacts while it drives, so the velocity-based sleep
 * test cannot see an unbalanced suspension; the vehicle keeps the chassis
 * awake while the net force of suspension, tyres and gravity exceeds 1 % of
 * its weight, or their net torque exceeds 1 % of the weight times the
 * longest wheel lever arm.
 */
export class Vehicle {
  readonly chassis: BodyId;
  private readonly world: PhysicsWorld3D;
  private readonly wheels: Wheel[];
  private readonly up: Vector3;
  private readonly forward: Vector3;
  private readonly stage: string;
  private engineForce = 0;
  private brakeForce = 0;
  private steering = 0;
  private isDisposed = false;
  /** Longest distance from the chassis origin to a wheel attachment (m), at least 1. */
  private readonly reach: number;
  /**
   * Raycast filter skipping the chassis' own colliders, decided by each
   * collider's current body so colliders attached later are skipped too.
   */
  private readonly isOtherCollider = (collider: unknown): boolean =>
    this.world.getColliderBody(collider as ColliderId) !== this.chassis;

  constructor(world: PhysicsWorld3D, descriptor: VehicleDescriptor) {
    if (!world.hasBody(descriptor.chassis)) throw new RangeError("Unknown chassis body");
    if (world.getBodyType(descriptor.chassis) !== "dynamic") {
      throw new ValidationError("chassis", "the chassis must be a dynamic body");
    }
    if (descriptor.wheels.length === 0) {
      throw new ValidationError("wheels", "a vehicle needs at least one wheel");
    }
    this.world = world;
    this.chassis = descriptor.chassis;
    this.up = toVector3(descriptor.up ?? [0, 1, 0], "up");
    this.forward = toVector3(descriptor.forward ?? [0, 0, 1], "forward");
    if (this.up.normalize() === 0) throw new ValidationError("up", "expected a direction");
    if (this.forward.normalize() === 0)
      throw new ValidationError("forward", "expected a direction");
    if (Math.abs(this.up.dot(this.forward)) > 1e-6) {
      throw new ValidationError("forward", "forward must be perpendicular to up");
    }
    this.wheels = descriptor.wheels.map((w, i) => ({
      position: toVector3(w.position, `wheels[${i}].position`),
      radius: positive(w.radius, `wheels[${i}].radius`),
      restLength: nonNegative(w.restLength, `wheels[${i}].restLength`),
      stiffness: nonNegative(w.stiffness, `wheels[${i}].stiffness`),
      damping: nonNegative(w.damping, `wheels[${i}].damping`),
      maxSuspensionForce:
        w.maxSuspensionForce === undefined
          ? Infinity
          : nonNegative(w.maxSuspensionForce, `wheels[${i}].maxSuspensionForce`),
      friction: nonNegative(w.friction ?? 1, `wheels[${i}].friction`),
      isDriven: w.isDriven === true,
      isSteered: w.isSteered === true,
      rollInfluence: nonNegative(w.rollInfluence ?? 1, `wheels[${i}].rollInfluence`),
      ground: undefined,
      isGroundDynamic: false,
      isGroundMoving: false,
      state: {
        isInContact: false,
        suspensionLength: w.restLength,
        suspensionForce: 0,
        spinAngle: 0,
        spinRate: 0,
        contactPoint: new Vector3(),
        contactNormal: new Vector3(),
        isSliding: false,
      },
    }));
    this.reach = Math.max(1, ...this.wheels.map((w) => w.position.length()));
    this.stage = `vehicle.${descriptor.chassis}`;
    world.registerStateExtension(this.stage, this);
    world.pipeline.add({
      name: this.stage,
      after: [STAGE.forces],
      before: [STAGE.integrateVelocities],
      run: (context: SystemContext) => this.update(context.deltaTime),
    });
  }

  get wheelCount(): number {
    return this.wheels.length;
  }

  /** Total engine force (N), split evenly over the driven wheels; negative reverses. */
  setEngineForce(force: number): void {
    this.engineForce = finite(force, "force");
    this.world.wakeUp(this.chassis);
  }

  /** Brake force per wheel (N, ≥ 0). */
  setBrake(force: number): void {
    this.brakeForce = nonNegative(force, "force");
    this.world.wakeUp(this.chassis);
  }

  /** Steering angle of the steered wheels (rad, positive turns left about up). */
  setSteering(angle: number): void {
    this.steering = finite(angle, "angle");
    this.world.wakeUp(this.chassis);
  }

  getWheel(index: number): WheelState {
    const wheel = this.wheels[index];
    if (wheel === undefined) throw new RangeError(`Unknown wheel ${index}`);
    return wheel.state;
  }

  /** Chassis velocity along its forward axis (m/s). */
  forwardSpeed(): number {
    const q = this.world.getOrientation(this.chassis, ROTATION);
    FORWARD.copy(this.forward).applyQuaternion(q);
    return this.world.getLinearVelocity(this.chassis, VELOCITY).dot(FORWARD);
  }

  /** Removes the vehicle's pipeline stage; the chassis body stays. */
  dispose(): void {
    if (this.isDisposed) return;
    this.isDisposed = true;
    this.world.pipeline.remove(this.stage);
    this.world.unregisterStateExtension(this.stage);
  }

  /**
   * Copies driver inputs and wheel states (memento). The vehicle is
   * registered as a world state extension under its stage name, so world
   * snapshots include it.
   */
  saveState(): VehicleState {
    return {
      engineForce: this.engineForce,
      brakeForce: this.brakeForce,
      steering: this.steering,
      wheels: this.wheels.map(({ state }) => ({
        isInContact: state.isInContact,
        suspensionLength: state.suspensionLength,
        suspensionForce: state.suspensionForce,
        spinAngle: state.spinAngle,
        spinRate: state.spinRate,
        contactPoint: [state.contactPoint.x, state.contactPoint.y, state.contactPoint.z],
        contactNormal: [state.contactNormal.x, state.contactNormal.y, state.contactNormal.z],
        isSliding: state.isSliding,
      })),
    };
  }

  /** Replaces inputs and wheel states with `state` from {@link saveState} (it may be untrusted). */
  loadState(state: unknown): void {
    const s = state as VehicleState;
    const isNumber = (v: unknown) => typeof v === "number" && Number.isFinite(v);
    const isVector = (v: unknown) => Array.isArray(v) && v.length === 3 && v.every(isNumber);
    const isValid =
      typeof state === "object" &&
      state !== null &&
      isNumber(s.engineForce) &&
      isNumber(s.brakeForce) &&
      isNumber(s.steering) &&
      Array.isArray(s.wheels) &&
      s.wheels.length === this.wheels.length &&
      s.wheels.every(
        (w) =>
          typeof w.isInContact === "boolean" &&
          typeof w.isSliding === "boolean" &&
          isNumber(w.suspensionLength) &&
          isNumber(w.suspensionForce) &&
          isNumber(w.spinAngle) &&
          isNumber(w.spinRate) &&
          isVector(w.contactPoint) &&
          isVector(w.contactNormal),
      );
    if (!isValid) throw new ValidationError("vehicle", "malformed vehicle state");
    this.engineForce = s.engineForce;
    this.brakeForce = s.brakeForce;
    this.steering = s.steering;
    s.wheels.forEach((saved, i) => {
      const state = this.wheels[i]!.state;
      state.isInContact = saved.isInContact;
      state.suspensionLength = saved.suspensionLength;
      state.suspensionForce = saved.suspensionForce;
      state.spinAngle = saved.spinAngle;
      state.spinRate = saved.spinRate;
      state.contactPoint.set(
        saved.contactPoint[0]!,
        saved.contactPoint[1]!,
        saved.contactPoint[2]!,
      );
      state.contactNormal.set(
        saved.contactNormal[0]!,
        saved.contactNormal[1]!,
        saved.contactNormal[2]!,
      );
      state.isSliding = saved.isSliding;
    });
  }

  /**
   * One sub-step: (1) rays and suspension forces of all wheels from the
   * same chassis state, (2) the suspension impulses, (3) the tyre impulses
   * wheel by wheel (Gauss–Seidel, each seeing the previous wheels' effect).
   * Evaluating all suspensions before applying any keeps one wheel's
   * impulse from creating slip at the next (Bullet does the same).
   */
  private update(dt: number): void {
    const world = this.world;
    if (!world.hasBody(this.chassis)) {
      throw new ContractError("The vehicle's chassis was destroyed");
    }
    const q = world.getOrientation(this.chassis, ROTATION);
    world.getPosition(this.chassis, ORIGIN);
    UP_WORLD.copy(this.up).applyQuaternion(q);
    DOWN.copy(UP_WORLD).negate();
    if (!world.isAwake(this.chassis)) {
      if (!this.hasSupportChanged(q)) return;
      world.wakeUp(this.chassis);
    }
    world.getCenterOfMass(this.chassis, CENTER);
    const row = world.bodies.rowOf(this.chassis);
    const types = world.bodies.columns.type;
    TOTAL.setZero();
    TOTAL_TORQUE.setZero();

    for (const wheel of this.wheels) {
      const state = wheel.state;
      HARDPOINT.copy(wheel.position).applyQuaternion(q).add(ORIGIN);
      const hit = world.raycast(HARDPOINT, DOWN, wheel.restLength + wheel.radius, {
        filter: this.isOtherCollider,
      });
      if (hit === undefined) {
        state.isInContact = false;
        state.suspensionLength = wheel.restLength;
        state.suspensionForce = 0;
        state.isSliding = false;
        state.contactPoint.setZero();
        state.contactNormal.setZero();
        state.spinRate *= 0.99;
        state.spinAngle += state.spinRate * dt;
        continue;
      }
      state.isInContact = true;
      state.contactPoint.copy(hit.point);
      // A ray starting inside the ground reports no normal: use the up axis.
      if (state.contactNormal.copy(hit.normal).lengthSquared() === 0) {
        state.contactNormal.copy(UP_WORLD);
      }
      state.suspensionLength = Math.max(0, hit.distance - wheel.radius);
      wheel.ground = hit.body as BodyId;
      const groundType = types[world.bodies.rowOf(wheel.ground)]!;
      wheel.isGroundDynamic = groundType === BODY_DYNAMIC;
      wheel.isGroundMoving = groundType !== BODY_STATIC;
      this.relativeVelocity(row, wheel, VELOCITY);
      // Compression rate: approach speed along the suspension.
      const compression = wheel.restLength - state.suspensionLength;
      state.suspensionForce = Math.min(
        wheel.maxSuspensionForce,
        Math.max(0, wheel.stiffness * compression + wheel.damping * VELOCITY.dot(DOWN)),
      );
    }
    for (const wheel of this.wheels) {
      const state = wheel.state;
      if (!state.isInContact) continue;
      IMPULSE.copy(state.contactNormal).scale(state.suspensionForce * dt);
      this.applyPair(wheel, IMPULSE, state.contactPoint);
    }

    const driven = this.wheels.filter((w) => w.isDriven).length;
    for (const wheel of this.wheels) {
      const state = wheel.state;
      if (!state.isInContact) continue;
      const n = state.contactNormal;
      const contact = state.contactPoint;
      // Tyre frame on the ground plane.
      FORWARD.copy(this.forward);
      if (wheel.isSteered && this.steering !== 0) {
        FORWARD.applyQuaternion(ANGULAR_Q.setFromAxisAngle(this.up, this.steering));
      }
      FORWARD.applyQuaternion(q).addScaled(n, -FORWARD.dot(n));
      if (FORWARD.normalize() === 0) continue;
      SIDE.crossVectors(n, FORWARD);
      this.relativeVelocity(row, wheel, VELOCITY);
      const rolling = VELOCITY.dot(FORWARD);
      const slip = VELOCITY.dot(SIDE);
      // Longitudinal: engine share plus brake opposing the rolling velocity.
      let longitudinal = wheel.isDriven && driven > 0 ? (this.engineForce / driven) * dt : 0;
      if (this.brakeForce > 0) {
        const stop = -rolling * this.effectiveMass(row, wheel, FORWARD);
        longitudinal += Math.max(-this.brakeForce * dt, Math.min(this.brakeForce * dt, stop));
      }
      // Lateral: cancel the sideways slip.
      let lateral = -slip * this.effectiveMass(row, wheel, SIDE);
      // Friction circle.
      const limit = wheel.friction * state.suspensionForce * dt;
      const magnitude = StrictMath.hypot(longitudinal, lateral);
      state.isSliding = magnitude > limit;
      if (state.isSliding) {
        const scale = limit / magnitude;
        longitudinal *= scale;
        lateral *= scale;
      }
      IMPULSE.copy(FORWARD).scale(longitudinal);
      this.applyPair(wheel, IMPULSE, contact);
      // Lateral impulse raised towards the centre of mass by (1 − roll influence).
      POINT.copy(contact).addScaled(
        UP_WORLD,
        (1 - wheel.rollInfluence) * ARM.subVectors(CENTER, contact).dot(UP_WORLD),
      );
      IMPULSE.copy(SIDE).scale(lateral);
      this.applyPair(wheel, IMPULSE, POINT);
      state.spinRate = rolling / wheel.radius;
      state.spinAngle += state.spinRate * dt;
    }

    // Keep the chassis awake while the forces on it are out of balance.
    const g = world.configuration.resolve(worldSchema).gravity;
    const b = world.bodies.columns;
    const mass = b.mass[row]! * b.gravityFactor[row]!;
    const weight = mass * StrictMath.hypot(g[0]!, g[1]!, g[2]!);
    const nx = TOTAL.x / dt + mass * g[0]!;
    const ny = TOTAL.y / dt + mass * g[1]!;
    const nz = TOTAL.z / dt + mass * g[2]!;
    const torque = TOTAL_TORQUE.length() / dt;
    if (StrictMath.hypot(nx, ny, nz) > 0.01 * weight || torque > 0.01 * weight * this.reach) {
      world.wakeUp(this.chassis);
    }
  }

  /**
   * Whether a sleeping chassis lost or swapped the ground under a wheel.
   * Suspension rays are not contacts, so removing the ground cannot wake
   * the chassis through the contact graph; the rays are recast instead.
   */
  private hasSupportChanged(q: Quaternion): boolean {
    for (const wheel of this.wheels) {
      HARDPOINT.copy(wheel.position).applyQuaternion(q).add(ORIGIN);
      const hit = this.world.raycast(HARDPOINT, DOWN, wheel.restLength + wheel.radius, {
        filter: this.isOtherCollider,
      });
      const isInContact = wheel.state.isInContact;
      if (hit === undefined ? isInContact : !isInContact || hit.body !== wheel.ground) return true;
    }
    return false;
  }

  /** Velocity of the chassis relative to the wheel's ground at its contact point. */
  private relativeVelocity(row: number, wheel: Wheel, out: Vector3): Vector3 {
    const contact = wheel.state.contactPoint;
    this.pointVelocity(row, contact, CENTER, out);
    if (wheel.isGroundMoving) {
      const ground = wheel.ground!;
      this.world.getCenterOfMass(ground, GROUND_CENTER);
      this.pointVelocity(this.world.bodies.rowOf(ground), contact, GROUND_CENTER, GROUND_VELOCITY);
      out.sub(GROUND_VELOCITY);
    }
    return out;
  }

  /** Velocity of body `row` at world point p: v + ω × (p − centre). */
  private pointVelocity(row: number, p: Vector3, center: Vector3, out: Vector3): Vector3 {
    const b = this.world.bodies.columns;
    out.fromArray(b.linearVelocity, row * 3);
    ANGULAR.fromArray(b.angularVelocity, row * 3);
    ARM.subVectors(p, center);
    return out.add(ANGULAR.crossVectors(ANGULAR, ARM));
  }

  /**
   * Effective mass of the tyre contact along unit direction d: the impulse
   * that cancels unit relative velocity, 1 / (K_chassis + K_ground). A
   * dynamic ground body receives the reaction (see {@link applyPair}), so
   * its inverse mass and inertia belong in the denominator; leaving them out
   * overshoots and injects energy when the ground is light.
   */
  private effectiveMass(row: number, wheel: Wheel, d: Vector3): number {
    const p = wheel.state.contactPoint;
    let inverse = this.inverseMassAlong(row, p, CENTER, d);
    if (wheel.isGroundDynamic) {
      const ground = wheel.ground!;
      this.world.getCenterOfMass(ground, GROUND_CENTER);
      inverse += this.inverseMassAlong(this.world.bodies.rowOf(ground), p, GROUND_CENTER, d);
    }
    return inverse > 0 ? 1 / inverse : 0;
  }

  /** Inverse mass of body `row` at point p along unit direction d: 1/m + (r×d)·I⁻¹(r×d). */
  private inverseMassAlong(row: number, p: Vector3, center: Vector3, d: Vector3): number {
    const b = this.world.bodies.columns;
    ARM.subVectors(p, center);
    const rx = ARM.y * d.z - ARM.z * d.y;
    const ry = ARM.z * d.x - ARM.x * d.z;
    const rz = ARM.x * d.y - ARM.y * d.x;
    const s = b.inverseInertiaWorld;
    const k = row * 6;
    const angular =
      (s[k]! * rx + s[k + 3]! * ry + s[k + 4]! * rz) * rx +
      (s[k + 3]! * rx + s[k + 1]! * ry + s[k + 5]! * rz) * ry +
      (s[k + 4]! * rx + s[k + 5]! * ry + s[k + 2]! * rz) * rz;
    return b.inverseMass[row]! + angular;
  }

  /**
   * Applies `impulse` at p to the chassis (directly to its velocity
   * columns: going through `applyImpulse` would wake it and reset its sleep
   * timer every sub-step) and the reaction to a dynamic ground body, which
   * `applyImpulse` wakes as it should.
   */
  private applyPair(wheel: Wheel, impulse: Vector3, p: Vector3): void {
    const b = this.world.bodies.columns;
    const row = this.world.bodies.rowOf(this.chassis);
    const m = b.inverseMass[row]!;
    const i = row * 3;
    b.linearVelocity[i] = b.linearVelocity[i]! + m * impulse.x;
    b.linearVelocity[i + 1] = b.linearVelocity[i + 1]! + m * impulse.y;
    b.linearVelocity[i + 2] = b.linearVelocity[i + 2]! + m * impulse.z;
    ARM.subVectors(p, CENTER);
    const tx = ARM.y * impulse.z - ARM.z * impulse.y;
    const ty = ARM.z * impulse.x - ARM.x * impulse.z;
    const tz = ARM.x * impulse.y - ARM.y * impulse.x;
    const s = b.inverseInertiaWorld;
    const k = row * 6;
    b.angularVelocity[i] = b.angularVelocity[i]! + s[k]! * tx + s[k + 3]! * ty + s[k + 4]! * tz;
    b.angularVelocity[i + 1] =
      b.angularVelocity[i + 1]! + s[k + 3]! * tx + s[k + 1]! * ty + s[k + 5]! * tz;
    b.angularVelocity[i + 2] =
      b.angularVelocity[i + 2]! + s[k + 4]! * tx + s[k + 5]! * ty + s[k + 2]! * tz;
    TOTAL.add(impulse);
    TOTAL_TORQUE.x += tx;
    TOTAL_TORQUE.y += ty;
    TOTAL_TORQUE.z += tz;
    if (wheel.isGroundDynamic) {
      this.world.applyImpulse(wheel.ground!, REACTION.copy(impulse).negate(), p);
    }
  }
}

const ANGULAR_Q = new Quaternion();

function finite(value: number, path: string): number {
  if (!Number.isFinite(value)) throw new ValidationError(path, "expected a finite number");
  return value;
}

/** Creates a vehicle on `descriptor.chassis` (Factory Method). */
export function createVehicle(world: PhysicsWorld3D, descriptor: VehicleDescriptor): Vehicle {
  return new Vehicle(world, descriptor);
}
