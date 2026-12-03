import type { Entity } from "@ningy/physics-core";
import { ValidationError, StrictMath } from "@ningy/physics-core";
import { CapsuleShape, shouldCollide } from "@ningy/physics-collision";
import { BODY_DYNAMIC, type BodyId } from "@ningy/physics-dynamics";
import {
  DistanceOutput3,
  PenetrationOutput3,
  TOI_HIT,
  TOI_OVERLAPPED,
  TimeOfImpactOutput,
  epaPenetration3,
  gjkDistance3,
  timeOfImpact3,
} from "@ningy/physics-geometry";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  type ColliderId,
  type PhysicsWorld3D,
  type Vector3Input,
  toVector3,
} from "@ningy/physics-world";

/** Collision flags of a move. */
export const COLLIDED_BELOW = 1;
export const COLLIDED_SIDES = 2;
export const COLLIDED_ABOVE = 4;

export interface CharacterDescriptor {
  /** Capsule centre in world space. */
  readonly position: Vector3Input;
  readonly radius: number;
  /** Total capsule height including the caps (> 2·radius). */
  readonly height: number;
  /** World up axis; the capsule stands along it. Default +Y. */
  readonly up?: Vector3Input;
  /** Steepest walkable slope (rad). Default 45°. */
  readonly maxSlope?: number;
  /** Highest step climbed without jumping. Default 0.3 m. */
  readonly stepHeight?: number;
  /** Gap kept to surfaces. Default 0.01 m. */
  readonly skinWidth?: number;
  /** Largest force the character pushes dynamic bodies with (N). Default 800. */
  readonly pushForce?: number;
  readonly layer?: number;
  readonly mask?: number;
}

/** Outcome of {@link CharacterController.move}. */
export interface MoveResult {
  /** Bit set of COLLIDED_BELOW, COLLIDED_SIDES, COLLIDED_ABOVE. */
  readonly collisions: number;
  readonly isGrounded: boolean;
  /** Normal of the ground under the character (zero when airborne). */
  readonly groundNormal: Vector3;
}

interface Hit {
  t: number;
  readonly normal: Vector3;
  /** Contact point on the obstacle at the hit pose. */
  readonly point: Vector3;
  collider: number;
}

const TA = new Float64Array(7);
const TB = new Float64Array(7);
const BOX = new Float64Array(6);
const DISTANCE = new DistanceOutput3();
const PENETRATION = new PenetrationOutput3();
const TOI = new TimeOfImpactOutput();
const REMAINING = new Vector3();
const STEP = new Vector3();
const SAVED = new Vector3();
const HORIZONTAL = new Vector3();
const PUSH = new Vector3();
const BEFORE_STEP = new Vector3();

/**
 * Kinematic capsule character controller (collide and slide). The capsule
 * is a kinematic body in the world, so dynamic bodies collide with it; its
 * motion comes only from {@link move}:
 *
 * 1. sweep the capsule along the remaining displacement against nearby
 *    solid colliders (time of impact by conservative advancement), stop
 *    `skinWidth` short of the first hit and slide the rest along the hit
 *    plane — while grounded, steeper-than-walkable surfaces act as vertical
 *    walls, so they cannot be climbed; walkable ground must also lie within
 *    the step height of the feet (PhysX's rule, which keeps the rounded
 *    capsule bottom from climbing step edges);
 * 2. when blocked sideways while grounded, try the move raised by
 *    `stepHeight` and keep it if it ends on walkable ground (stairs);
 * 3. snap down onto walkable ground within `stepHeight` after a grounded
 *    move that did not go up, so slopes and stairs are walked down;
 * 4. push out of any remaining overlap.
 *
 * Dynamic bodies in the way are pushed towards the character's speed along
 * the push direction, with at most `pushForce`, and block the move this
 * frame.
 *
 * Call `move` once per fixed step, before the world advances by that step:
 * the body keeps its start pose and gets the velocity (target − start)/dt,
 * so the step carries it to the target while contacts see its true
 * velocity. {@link getPosition} returns the target immediately.
 */
/** Plain copy of a {@link CharacterController}'s state. */
export interface CharacterState {
  readonly position: readonly [number, number, number];
  readonly groundNormal: readonly [number, number, number];
  readonly isGrounded: boolean;
}

export class CharacterController {
  readonly body: BodyId;
  readonly collider: ColliderId;
  private readonly world: PhysicsWorld3D;
  private readonly shape: CapsuleShape;
  private readonly up: Vector3;
  private readonly orientation: Quaternion;
  private readonly cosMaxSlope: number;
  private readonly stepHeight: number;
  private readonly skin: number;
  private readonly pushForce: number;
  private readonly position = new Vector3();
  private readonly groundNormal = new Vector3();
  private grounded = false;
  private readonly hit: Hit = { t: 1, normal: new Vector3(), point: new Vector3(), collider: -1 };
  /**
   * Hit scratch of the step attempt, separate from `hit` so that a failed
   * step leaves the slide's obstacle intact.
   */
  private readonly stepHit: Hit = {
    t: 1,
    normal: new Vector3(),
    point: new Vector3(),
    collider: -1,
  };
  /** Raycast filter skipping the character's own collider. */
  private readonly isOther = (collider: unknown): boolean => collider !== this.collider;
  /** Height (along up) of the feet at the start of the current move. */
  private startFeet = 0;
  private dt = 1 / 60;

  constructor(world: PhysicsWorld3D, descriptor: CharacterDescriptor) {
    const radius = positive(descriptor.radius, "radius");
    const height = positive(descriptor.height, "height");
    if (height <= 2 * radius) throw new ValidationError("height", "expected height > 2·radius");
    this.world = world;
    this.up = toVector3(descriptor.up ?? [0, 1, 0], "up");
    if (this.up.normalize() === 0) throw new ValidationError("up", "expected a direction");
    const maxSlope = descriptor.maxSlope ?? Math.PI / 4;
    if (!(maxSlope >= 0 && maxSlope < Math.PI / 2)) {
      throw new ValidationError("maxSlope", "expected an angle in [0, π/2)");
    }
    this.cosMaxSlope = StrictMath.cos(maxSlope);
    this.stepHeight = nonNegative(descriptor.stepHeight ?? 0.3, "stepHeight");
    this.skin = positive(descriptor.skinWidth ?? 0.01, "skinWidth");
    this.pushForce = nonNegative(descriptor.pushForce ?? 800, "pushForce");
    this.shape = new CapsuleShape(height / 2 - radius, radius);
    this.orientation = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), this.up);
    this.position.copy(toVector3(descriptor.position, "position"));
    this.body = world.createBody({
      type: "kinematic",
      position: this.position,
      orientation: this.orientation,
    });
    this.collider = world.createCollider(this.body, {
      shape: this.shape,
      ...(descriptor.layer === undefined ? {} : { layer: descriptor.layer }),
      ...(descriptor.mask === undefined ? {} : { mask: descriptor.mask }),
    });
  }

  /** Capsule centre. */
  getPosition(out = new Vector3()): Vector3 {
    return out.copy(this.position);
  }

  /**
   * Copies position and ground contact (memento). The controller is driven
   * by `move` calls rather than a pipeline stage; register it with
   * `world.registerStateExtension` to include it in world snapshots.
   */
  saveState(): CharacterState {
    const p = this.position;
    const n = this.groundNormal;
    return { position: [p.x, p.y, p.z], groundNormal: [n.x, n.y, n.z], isGrounded: this.grounded };
  }

  /** Replaces position and ground contact with `state` from {@link saveState} (it may be untrusted). */
  loadState(state: unknown): void {
    const s = state as CharacterState;
    const isVector = (v: unknown) =>
      Array.isArray(v) &&
      v.length === 3 &&
      v.every((x) => typeof x === "number" && Number.isFinite(x));
    if (
      typeof state !== "object" ||
      state === null ||
      !isVector(s.position) ||
      !isVector(s.groundNormal) ||
      typeof s.isGrounded !== "boolean"
    ) {
      throw new ValidationError("character", "malformed character state");
    }
    this.position.set(s.position[0], s.position[1], s.position[2]);
    this.groundNormal.set(s.groundNormal[0], s.groundNormal[1], s.groundNormal[2]);
    this.grounded = s.isGrounded;
  }

  get isGrounded(): boolean {
    return this.grounded;
  }

  /** Moves the capsule to `position` without collision. */
  teleport(position: Vector3Input): void {
    this.position.copy(toVector3(position, "position"));
    this.world.setPosition(this.body, this.position);
    this.world.setLinearVelocity(this.body, [0, 0, 0]);
  }

  /**
   * Moves by `displacement` (world units, e.g. velocity·dt including
   * gravity), colliding and sliding. `dt` sets the kinematic body velocity
   * that dynamic bodies see.
   */
  move(displacement: Vector3Input, dt: number): MoveResult {
    const delta = toVector3(displacement, "displacement");
    if (!(dt > 0)) throw new ValidationError("dt", "expected a positive time step");
    const start = SAVED.copy(this.position);
    const wasGrounded = this.grounded;
    this.startFeet = this.feet(start);
    this.dt = dt;
    this.depenetrate();
    let collisions = this.slide(delta, wasGrounded);
    const rise = STEP.subVectors(this.position, start).dot(this.up);
    // Stay on the ground when walking down slopes and stairs.
    this.grounded = false;
    this.groundNormal.setZero();
    if (wasGrounded && rise <= this.skin && delta.dot(this.up) <= 0) {
      this.snapDown(this.stepHeight, this.hit);
    }
    // Not while rising: the snap would cancel a jump smaller than the skin.
    if (!this.grounded && delta.dot(this.up) <= 0) this.snapDown(2 * this.skin, this.hit);
    if (this.grounded) collisions |= COLLIDED_BELOW;
    this.depenetrate();
    // The world step carries the kinematic body from `start` to the target.
    this.world.setPosition(this.body, start);
    const velocity = STEP.subVectors(this.position, start).scale(1 / dt);
    this.world.setLinearVelocity(this.body, velocity);
    return { collisions, isGrounded: this.grounded, groundNormal: this.groundNormal.clone() };
  }

  /** Feet height (along up) of a capsule centred at `center`. */
  private feet(center: Vector3): number {
    return center.dot(this.up) - this.shape.halfHeight - this.shape.radius;
  }

  /**
   * Walkable ground: the contact lies no higher than the step height above
   * the feet at the start of the move (PhysX's rule; without it the rounded
   * capsule bottom would treat any step edge as a slope and climb it), and
   * either its normal is gentle enough or it is the edge of a walkable top
   * face. The edge case is told from a steep slope by the surface itself: a
   * short ray down just inside the contact finds a gentle top face on a
   * step but the steep face on a slope.
   */
  private isWalkable(hit: Hit): boolean {
    const height = hit.point.dot(this.up) - this.startFeet;
    if (height > this.stepHeight + this.skin) return false;
    const n = hit.normal;
    if (n.dot(this.up) >= this.cosMaxSlope) return true;
    // Horizontal direction into the obstacle.
    const inward = PROBE_DIRECTION.copy(n).addScaled(this.up, -n.dot(this.up)).negate();
    if (inward.normalize() === 0) return false;
    const origin = PROBE_ORIGIN.copy(hit.point)
      .addScaled(inward, 2 * this.skin)
      .addScaled(this.up, this.stepHeight);
    const down = PROBE_DOWN.copy(this.up).negate();
    const top = this.world.raycast(origin, down, 2 * this.stepHeight, {
      filter: this.isOther,
    });
    return (
      top !== undefined &&
      top.normal.dot(this.up) >= this.cosMaxSlope &&
      top.point.dot(this.up) - this.startFeet <= this.stepHeight + this.skin
    );
  }

  /** Collide and slide; returns the collision flags. */
  private slide(delta: Vector3, wasGrounded: boolean): number {
    let collisions = 0;
    const remaining = REMAINING.copy(delta);
    for (let iteration = 0; iteration < 5 && remaining.lengthSquared() > 1e-12; iteration++) {
      if (!this.sweep(remaining, this.hit)) {
        this.position.add(remaining);
        break;
      }
      const n = this.hit.normal;
      const along = n.dot(this.up);
      const isWalkable = this.isWalkable(this.hit);
      const isCeiling = along <= -this.cosMaxSlope;
      if (isWalkable) collisions |= COLLIDED_BELOW;
      else if (isCeiling) collisions |= COLLIDED_ABOVE;
      else collisions |= COLLIDED_SIDES;
      this.pushDynamic(remaining, n);
      if (!isWalkable && !isCeiling && wasGrounded && this.tryStep(remaining)) break;
      this.position.addScaled(remaining, this.hit.t);
      remaining.scale(1 - this.hit.t);
      // While grounded, steep slopes and walls block horizontally: slide
      // along their horizontal normal so they cannot be climbed. Airborne,
      // slide along the real surface so the character falls off edges.
      const plane = HORIZONTAL.copy(n);
      if (!isWalkable && !isCeiling && wasGrounded) {
        plane.addScaled(this.up, -along);
        if (plane.normalize() === 0) plane.copy(n);
      }
      const into = remaining.dot(plane);
      if (into < 0) remaining.addScaled(plane, -into);
      // Walkable ground or a ceiling also stops the motion along the normal.
      if (isWalkable || isCeiling) {
        const intoNormal = remaining.dot(n);
        if (intoNormal < 0) remaining.addScaled(n, -intoNormal);
      }
    }
    return collisions;
  }

  /**
   * Raises the capsule by the step height, moves, then lowers it back; keeps
   * the result when it lands on walkable ground. `remaining` is consumed on
   * success.
   */
  private tryStep(remaining: Vector3): boolean {
    if (this.stepHeight === 0) return false;
    const saved = BEFORE_STEP.copy(this.position);
    const lift = STEP.copy(this.up).scale(this.stepHeight);
    const hit = this.stepHit;
    if (this.sweep(lift, hit)) return this.restore(saved);
    this.position.add(lift);
    const horizontal = HORIZONTAL.copy(remaining).addScaled(this.up, -remaining.dot(this.up));
    if (horizontal.lengthSquared() < 1e-12) return this.restore(saved);
    if (this.sweep(horizontal, hit)) {
      // Must make real progress over the step, not just touch its riser.
      if (hit.t < 0.5) return this.restore(saved);
      this.position.addScaled(horizontal, hit.t);
    } else {
      this.position.add(horizontal);
    }
    // `grounded` still holds the previous move's state: reset it so only
    // this landing counts.
    this.grounded = false;
    this.snapDown(this.stepHeight + 2 * this.skin, hit);
    if (!this.grounded) return this.restore(saved);
    remaining.setZero();
    return true;
  }

  private restore(saved: Vector3): boolean {
    this.position.copy(saved);
    this.grounded = false;
    return false;
  }

  /**
   * Moves down by up to `distance` onto walkable ground, setting the grounded
   * state; `hit` is the scratch the sweep writes.
   */
  private snapDown(distance: number, hit: Hit): void {
    const down = STEP.copy(this.up).scale(-distance);
    if (!this.sweep(down, hit) || !this.isWalkable(hit)) return;
    this.position.addScaled(down, hit.t);
    this.grounded = true;
    this.groundNormal.copy(hit.normal);
  }

  /**
   * Earliest hit of the capsule moving by `motion` from the current
   * position; fills `hit` (t ∈ [0, 1], normal pointing towards the
   * capsule). Contacts at t = 0 that the motion leaves are ignored.
   */
  private sweep(motion: Vector3, hit: Hit): boolean {
    const world = this.world;
    const colliders = world.colliders;
    const c = colliders.columns;
    const own = colliders.rowOf(this.collider);
    const r = this.shape.boundingRadius + this.skin;
    for (let i = 0; i < 3; i++) {
      const p = this.position.getComponent(i);
      const m = motion.getComponent(i);
      BOX[i] = Math.min(p, p + m) - r;
      BOX[3 + i] = Math.max(p, p + m) + r;
    }
    const sweepA = SWEEP_A;
    sweepA.c0.set([this.position.x, this.position.y, this.position.z]);
    sweepA.c1.set([
      this.position.x + motion.x,
      this.position.y + motion.y,
      this.position.z + motion.z,
    ]);
    this.orientation.toArray(sweepA.q0, 0);
    this.orientation.toArray(sweepA.q1, 0);
    hit.t = Infinity;
    world.queryAabb(
      { x: BOX[0]!, y: BOX[1]!, z: BOX[2]! },
      { x: BOX[3]!, y: BOX[4]!, z: BOX[5]! },
      (collider) => {
        const row = colliders.rowOf(collider as Entity);
        if (row === own || !this.isSolid(row, own)) return true;
        SWEEP_B.c0.set(c.position.subarray(row * 3, row * 3 + 3));
        SWEEP_B.c1.set(SWEEP_B.c0);
        SWEEP_B.q0.set(c.orientation.subarray(row * 4, row * 4 + 4));
        SWEEP_B.q1.set(SWEEP_B.q0);
        const proxy = colliders.shape(row).proxy;
        timeOfImpact3(this.shape.proxy, sweepA, proxy, SWEEP_B, this.skin, 0.25 * this.skin, TOI);
        if (TOI.state !== TOI_HIT && TOI.state !== TOI_OVERLAPPED) return true;
        const t = TOI.state === TOI_OVERLAPPED ? 0 : TOI.t;
        if (t >= hit.t) return true;
        // Normal at the hit pose, from the obstacle towards the capsule.
        this.transformAt(sweepA, t, TA);
        TB.set(SWEEP_B.c0, 0);
        TB.set(SWEEP_B.q0, 3);
        const n = NORMAL;
        if (!this.contactNormal(proxy, n)) return true;
        // Already touching and moving away or along it (up to round-off in
        // the GJK normal): not an obstacle.
        if (t === 0 && n.dot(motion) >= -1e-6 * motion.length()) return true;
        hit.t = t;
        hit.normal.copy(n);
        hit.collider = row;
        hit.point.copy(CONTACT);
        return true;
      },
    );
    return hit.t <= 1;
  }

  /** Normal from the obstacle (pose TB) to the capsule (pose TA) into `out`. */
  private contactNormal(
    proxy: { points: Float64Array; count: number; radius: number },
    out: Vector3,
  ): boolean {
    gjkDistance3(this.shape.proxy, TA, proxy, TB, DISTANCE);
    if (DISTANCE.distance > 1e-9) {
      CONTACT.fromArray(DISTANCE.pointB);
      out.set(
        DISTANCE.pointA[0]! - DISTANCE.pointB[0]!,
        DISTANCE.pointA[1]! - DISTANCE.pointB[1]!,
        DISTANCE.pointA[2]! - DISTANCE.pointB[2]!,
      );
      return out.normalize() > 0;
    }
    if (!epaPenetration3(this.shape.proxy, TA, proxy, TB, PENETRATION)) return false;
    CONTACT.fromArray(PENETRATION.pointB);
    // EPA's normal points from A (capsule) to B (obstacle).
    out.set(-PENETRATION.normal[0]!, -PENETRATION.normal[1]!, -PENETRATION.normal[2]!);
    return true;
  }

  private transformAt(sweep: typeof SWEEP_A, t: number, out: Float64Array): void {
    for (let i = 0; i < 3; i++) out[i] = sweep.c0[i]! + t * (sweep.c1[i]! - sweep.c0[i]!);
    out.set(sweep.q0, 3);
  }

  /** Solid colliders the character collides with (layer, mask, group; no sensors). */
  private isSolid(row: number, own: number): boolean {
    const colliders = this.world.colliders;
    if (colliders.isSensor(row)) return false;
    const c = colliders.columns;
    return shouldCollide(
      c.layer[own]!,
      c.mask[own]!,
      c.group[own]!,
      c.layer[row]!,
      c.mask[row]!,
      c.group[row]!,
    );
  }

  /** Pushes the capsule out of overlapping solid colliders (a few passes). */
  private depenetrate(): void {
    const colliders = this.world.colliders;
    const c = colliders.columns;
    const own = colliders.rowOf(this.collider);
    const r = this.shape.boundingRadius;
    for (let pass = 0; pass < 4; pass++) {
      let isClear = true;
      TA.set([this.position.x, this.position.y, this.position.z], 0);
      this.orientation.toArray(TA, 3);
      this.world.queryAabb(
        { x: this.position.x - r, y: this.position.y - r, z: this.position.z - r },
        { x: this.position.x + r, y: this.position.y + r, z: this.position.z + r },
        (collider) => {
          const row = colliders.rowOf(collider as Entity);
          if (row === own || !this.isSolid(row, own)) return true;
          TB.set(c.position.subarray(row * 3, row * 3 + 3), 0);
          TB.set(c.orientation.subarray(row * 4, row * 4 + 4), 3);
          const proxy = colliders.shape(row).proxy;
          const radii = this.shape.radius + proxy.radius;
          gjkDistance3(this.shape.proxy, TA, proxy, TB, DISTANCE);
          let depth: number;
          if (DISTANCE.distance > 1e-9) {
            depth = radii - DISTANCE.distance;
            if (depth <= 0) return true;
          } else {
            if (!epaPenetration3(this.shape.proxy, TA, proxy, TB, PENETRATION)) return true;
            depth = PENETRATION.depth + radii;
          }
          if (!this.contactNormal(proxy, NORMAL)) return true;
          this.position.addScaled(NORMAL, depth + 0.5 * this.skin);
          TA.set([this.position.x, this.position.y, this.position.z], 0);
          isClear = false;
          return true;
        },
      );
      if (isClear) return;
    }
  }

  /**
   * Pushes a dynamic body in the way: the impulse brings its velocity along
   * the push direction up to the character's approach speed, bounded by
   * `pushForce`·dt (friction and heavier bodies resist accordingly).
   */
  private pushDynamic(remaining: Vector3, n: Vector3): void {
    const colliders = this.world.colliders;
    const body = colliders.columns.body[this.hit.collider]! as BodyId;
    const row = this.world.bodies.rowOf(body);
    const b = this.world.bodies.columns;
    if (b.type[row] !== BODY_DYNAMIC) return;
    const speed = -remaining.dot(n) / this.dt;
    if (speed <= 0) return;
    // Body velocity along the push direction (−n).
    const current = -(
      b.linearVelocity[row * 3]! * n.x +
      b.linearVelocity[row * 3 + 1]! * n.y +
      b.linearVelocity[row * 3 + 2]! * n.z
    );
    const needed = (speed - current) * b.mass[row]!;
    if (needed <= 0) return;
    PUSH.copy(n).scale(-Math.min(needed, this.pushForce * this.dt));
    this.world.applyImpulse(body, PUSH);
  }
}

const NORMAL = new Vector3();
const CONTACT = new Vector3();
const PROBE_DIRECTION = new Vector3();
const PROBE_ORIGIN = new Vector3();
const PROBE_DOWN = new Vector3();
const SWEEP_A = {
  localCenter: new Float64Array(3),
  c0: new Float64Array(3),
  c1: new Float64Array(3),
  q0: new Float64Array(4),
  q1: new Float64Array(4),
};
const SWEEP_B = {
  localCenter: new Float64Array(3),
  c0: new Float64Array(3),
  c1: new Float64Array(3),
  q0: new Float64Array(4),
  q1: new Float64Array(4),
};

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

/** Creates a character controller (Factory Method). */
export function createCharacter(
  world: PhysicsWorld3D,
  descriptor: CharacterDescriptor,
): CharacterController {
  return new CharacterController(world, descriptor);
}
