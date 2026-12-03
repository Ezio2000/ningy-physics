import { ValidationError, StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import type { SolverBodyColumns2 } from "../../shared/solver-bodies.js";
import {
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  writeSoftness,
} from "../../shared/joint/joint-common.js";

/** Keeps the anchor distance fixed, or within [lower, upper] with an optional spring. */
export const JOINT2_DISTANCE = 0;
/** Pins the anchors together; free relative rotation with optional limit, motor and spring. */
export const JOINT2_REVOLUTE = 1;
/** Translation along an axis fixed in body A only; no relative rotation. */
export const JOINT2_PRISMATIC = 2;
/** Locks relative position and rotation, rigidly or through springs. */
export const JOINT2_WELD = 3;
/** Pulls body B's anchor to a world target with a soft, force-limited spring. */
export const JOINT2_MOUSE = 4;

/**
 * Joints are few compared with contacts and heterogeneous, so one SoA table
 * holds every type; a column's meaning per type is documented below and
 * unused columns stay zero. Definition columns are written by `insert` and
 * setters; impulses persist across steps for warm starting; per-step columns
 * are rewritten by {@link prepareJoints2}.
 *
 * Column use by type (impulse slots):
 * - distance: impulse[0] rigid axial (no spring, no limit); lower/upper limit; motor; spring along the axis.
 * - revolute: impulse[0..1] point; lower/upper/motor/spring angular.
 * - prismatic: impulse[0] perpendicular, impulse[1] angular; lower/upper/motor/spring axial.
 * - weld: impulse[0..1] point, impulse[2] angular.
 * - mouse: impulse[0..1] point on body B only, impulse[2] its rotation damping.
 */
export const JOINT_SCHEMA2 = {
  type: "u8",
  flags: "u8",
  bodyA: "f64",
  bodyB: "f64",
  /** Body rows, refreshed by the world before preparation. */
  rowA: "i32",
  rowB: "i32",
  /** Anchors in the body origin frames. */
  localAnchorA: { type: "f64", components: 2 },
  localAnchorB: { type: "f64", components: 2 },
  /** Prismatic axis (unit) in body A's frame. */
  localAxisA: { type: "f64", components: 2 },
  /** Rest relative angle θB − θA. */
  referenceAngle: "f64",
  /** Distance rest length. */
  length: "f64",
  /** Limits: angle (revolute), translation (prismatic) or length (distance). */
  lower: "f64",
  upper: "f64",
  motorSpeed: "f64",
  /** Force (N) or torque (N·m) bound of the motor; force bound of the mouse joint. */
  maxMotorForce: "f64",
  /** Spring of the joint coordinate; weld: linear spring (0 = rigid). */
  hertz: "f64",
  dampingRatio: "f64",
  /** Weld angular spring (0 = rigid). */
  angularHertz: "f64",
  angularDampingRatio: "f64",
  /** Mouse target in world space. */
  target: { type: "f64", components: 2 },
  impulse: { type: "f64", components: 3 },
  springImpulse: "f64",
  motorImpulse: "f64",
  lowerImpulse: "f64",
  upperImpulse: "f64",
  // ---- per step
  massScaleA: "f64",
  massScaleB: "f64",
  /** Anchors relative to the centres of mass, in the body frames (for position iterations). */
  frameA: { type: "f64", components: 2 },
  frameB: { type: "f64", components: 2 },
  /** World anchor offsets from the centres of mass at the start of the step. */
  rA: { type: "f64", components: 2 },
  rB: { type: "f64", components: 2 },
  /** Unit axis in world space (distance, prismatic). */
  axis: { type: "f64", components: 2 },
  /** Prismatic: (d + rA) × axis, rB × axis, (d + rA) × perp, rB × perp. */
  cross: { type: "f64", components: 4 },
  /** 1 / effective mass of the axial (or angular) row; 0 when it cannot move. */
  axialMass: "f64",
  /** Symmetric inverse of the 2×2 point (or prismatic perpendicular/angle) block: i11, i12, i22. */
  blockInverse: { type: "f64", components: 3 },
  /** Joint coordinate at the start of the step: length, angle or translation. */
  coordinate: "f64",
  /** Linear error at the start of the step (soft weld and mouse joints). */
  linearError: { type: "f64", components: 2 },
  /** Softness of the primary spring and of the weld angular spring (biasRate, massScale, impulseScale). */
  springSoftness: { type: "f64", components: 3 },
  angularSoftness: { type: "f64", components: 3 },
} as const;

export type JointColumns2 = SoaColumns<typeof JOINT_SCHEMA2>;

/** Validated definition of a 2D joint (the world converts user descriptors). */
export interface JointInit2 {
  readonly type: number;
  readonly flags: number;
  readonly bodyA: Entity;
  readonly bodyB: Entity;
  readonly localAnchorA: readonly [number, number];
  readonly localAnchorB: readonly [number, number];
  readonly localAxisA?: readonly [number, number];
  readonly referenceAngle?: number;
  readonly length?: number;
  readonly lower?: number;
  readonly upper?: number;
  readonly motorSpeed?: number;
  readonly maxMotorForce?: number;
  readonly hertz?: number;
  readonly dampingRatio?: number;
  readonly angularHertz?: number;
  readonly angularDampingRatio?: number;
  readonly target?: readonly [number, number];
}

/** Body columns read by joint preparation; `RigidBodyStore2` columns satisfy it. */
export interface JointBodyColumns2 extends SolverBodyColumns2 {
  readonly localCenter: Float64Array;
}

/** Owner of all 2D joints, keyed by joint entity; satisfies the ECS storage contract. */
export class JointStore2 {
  /** Called with the row and entity before a joint is removed. */
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof JOINT_SCHEMA2>;

  constructor(initialCapacity = 16) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(JOINT_SCHEMA2, { initialCapacity });
  }

  get columns(): JointColumns2 {
    return this.store.columns;
  }

  get size(): number {
    return this.rows.size;
  }

  get version(): number {
    return this.rows.version;
  }

  has(entity: Entity): boolean {
    return this.rows.has(entity);
  }

  rowOf(entity: Entity): number {
    return this.rows.rowOf(entity);
  }

  entityAt(row: number): Entity {
    return this.rows.entityAt(row);
  }

  changedTick(row: number): number {
    return this.rows.changedTick(row);
  }

  markChanged(row: number, tick: number): void {
    this.rows.markChanged(row, tick);
  }

  insert(entity: Entity, init: JointInit2, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    const c = this.store.columns;
    c.type[row] = init.type;
    c.flags[row] = init.flags;
    c.bodyA[row] = init.bodyA;
    c.bodyB[row] = init.bodyB;
    c.rowA[row] = -1;
    c.rowB[row] = -1;
    c.localAnchorA[row * 2] = init.localAnchorA[0];
    c.localAnchorA[row * 2 + 1] = init.localAnchorA[1];
    c.localAnchorB[row * 2] = init.localAnchorB[0];
    c.localAnchorB[row * 2 + 1] = init.localAnchorB[1];
    const axis = init.localAxisA ?? [1, 0];
    c.localAxisA[row * 2] = axis[0];
    c.localAxisA[row * 2 + 1] = axis[1];
    c.referenceAngle[row] = init.referenceAngle ?? 0;
    c.length[row] = init.length ?? 0;
    c.lower[row] = init.lower ?? 0;
    c.upper[row] = init.upper ?? 0;
    c.motorSpeed[row] = init.motorSpeed ?? 0;
    c.maxMotorForce[row] = init.maxMotorForce ?? 0;
    c.hertz[row] = init.hertz ?? 0;
    c.dampingRatio[row] = init.dampingRatio ?? 0;
    c.angularHertz[row] = init.angularHertz ?? 0;
    c.angularDampingRatio[row] = init.angularDampingRatio ?? 0;
    const target = init.target ?? [0, 0];
    c.target[row * 2] = target[0];
    c.target[row * 2 + 1] = target[1];
  }

  /** Copies the joints (memento). */
  saveState(): KeyedStoreState {
    return { rows: this.rows.saveState(), store: this.store.saveState() };
  }

  /**
   * Replaces all joints with `state` from {@link saveState}, without calling
   * `onRemove`. Versions advance so caches keyed on them refresh.
   */
  loadState(state: KeyedStoreState): void {
    if (state.rows.entities.length !== state.store.size) {
      throw new ValidationError("joints", "entity and row counts differ");
    }
    this.store.loadState(state.store);
    this.rows.loadState(state.rows);
  }

  remove(entity: Entity): boolean {
    const row = this.rows.rowOf(entity);
    if (row < 0) return false;
    this.onRemove?.(row, entity);
    this.rows.remove(entity);
    this.store.swapRemove(row);
    return true;
  }

  dispose(): void {
    this.store.dispose();
  }
}

const cross = (ax: number, ay: number, bx: number, by: number) => ax * by - ay * bx;

/** Relative angle θB − θA from (cos, sin) rotations, in (−π, π]. */
export function relativeAngle2(rotation: Float64Array, a: number, b: number): number {
  const ca = rotation[a * 2]!;
  const sa = rotation[a * 2 + 1]!;
  const cb = rotation[b * 2]!;
  const sb = rotation[b * 2 + 1]!;
  return StrictMath.atan2(ca * sb - sa * cb, ca * cb + sa * sb);
}

/** Wraps an angle into (−π, π]. */
export function wrapAngle(angle: number): number {
  if (angle > Math.PI) return angle - 2 * Math.PI * Math.floor((angle + Math.PI) / (2 * Math.PI));
  if (angle <= -Math.PI) return angle + 2 * Math.PI * Math.floor((Math.PI - angle) / (2 * Math.PI));
  return angle;
}

/**
 * Per-step joint data: anchors relative to the centres of mass, axes,
 * effective masses, start-of-step coordinates and spring softness for step
 * `h`. Bodies that cannot move this step (static, kinematic, asleep) get a
 * mass scale of 0. Warm-start impulses are scaled by `warmStartFactor`.
 * Precondition: `rowA` / `rowB` are current.
 */
export function prepareJoints2(
  joints: JointStore2,
  bodies: JointBodyColumns2,
  isSimulated: (bodyRow: number) => boolean,
  h: number,
  warmStartFactor: number,
): void {
  const j = joints.columns;
  const { position, rotation, inverseMass, inverseInertia, localCenter } = bodies;
  for (let row = 0; row < joints.size; row++) {
    const a = j.rowA[row]!;
    const b = j.rowB[row]!;
    const sA = isSimulated(a) ? 1 : 0;
    const sB = isSimulated(b) ? 1 : 0;
    j.massScaleA[row] = sA;
    j.massScaleB[row] = sB;
    const mA = inverseMass[a]! * sA;
    const mB = inverseMass[b]! * sB;
    const iA = inverseInertia[a]! * sA;
    const iB = inverseInertia[b]! * sB;
    const fax = j.localAnchorA[row * 2]! - localCenter[a * 2]!;
    const fay = j.localAnchorA[row * 2 + 1]! - localCenter[a * 2 + 1]!;
    const fbx = j.localAnchorB[row * 2]! - localCenter[b * 2]!;
    const fby = j.localAnchorB[row * 2 + 1]! - localCenter[b * 2 + 1]!;
    j.frameA[row * 2] = fax;
    j.frameA[row * 2 + 1] = fay;
    j.frameB[row * 2] = fbx;
    j.frameB[row * 2 + 1] = fby;
    const cA = rotation[a * 2]!;
    const snA = rotation[a * 2 + 1]!;
    const cB = rotation[b * 2]!;
    const snB = rotation[b * 2 + 1]!;
    const rax = cA * fax - snA * fay;
    const ray = snA * fax + cA * fay;
    const rbx = cB * fbx - snB * fby;
    const rby = snB * fbx + cB * fby;
    j.rA[row * 2] = rax;
    j.rA[row * 2 + 1] = ray;
    j.rB[row * 2] = rbx;
    j.rB[row * 2 + 1] = rby;
    // Separation of the anchors: d = (cB + rB) − (cA + rA).
    const dx = position[b * 2]! + rbx - position[a * 2]! - rax;
    const dy = position[b * 2 + 1]! + rby - position[a * 2 + 1]! - ray;
    const flags = j.flags[row]!;
    const type = j.type[row]!;
    const angularSum = iA + iB;

    if (type === JOINT2_DISTANCE) {
      const length = Math.sqrt(dx * dx + dy * dy);
      // Coincident anchors have no direction; any axis keeps the row well defined.
      const ux = length > 1e-12 ? dx / length : 1;
      const uy = length > 1e-12 ? dy / length : 0;
      j.axis[row * 2] = ux;
      j.axis[row * 2 + 1] = uy;
      const crA = cross(rax, ray, ux, uy);
      const crB = cross(rbx, rby, ux, uy);
      const k = mA + mB + iA * crA * crA + iB * crB * crB;
      j.axialMass[row] = k > 0 ? 1 / k : 0;
      j.coordinate[row] = length;
      writeSoftness(j.hertz[row]!, j.dampingRatio[row]!, h, j.springSoftness, row * 3);
    } else if (type === JOINT2_REVOLUTE || type === JOINT2_WELD) {
      writePointBlock(j, row, mA, mB, iA, iB, rax, ray, rbx, rby);
      j.axialMass[row] = angularSum > 0 ? 1 / angularSum : 0;
      j.coordinate[row] = wrapAngle(relativeAngle2(rotation, a, b) - j.referenceAngle[row]!);
      j.linearError[row * 2] = dx;
      j.linearError[row * 2 + 1] = dy;
      writeSoftness(j.hertz[row]!, j.dampingRatio[row]!, h, j.springSoftness, row * 3);
      writeSoftness(
        j.angularHertz[row]!,
        j.angularDampingRatio[row]!,
        h,
        j.angularSoftness,
        row * 3,
      );
    } else if (type === JOINT2_PRISMATIC) {
      const lx = j.localAxisA[row * 2]!;
      const ly = j.localAxisA[row * 2 + 1]!;
      const ax = cA * lx - snA * ly;
      const ay = snA * lx + cA * ly;
      j.axis[row * 2] = ax;
      j.axis[row * 2 + 1] = ay;
      // (d + rA) is the vector from A's centre to B's anchor.
      const pax = dx + rax;
      const pay = dy + ray;
      const a1 = cross(pax, pay, ax, ay);
      const a2 = cross(rbx, rby, ax, ay);
      const s1 = cross(pax, pay, -ay, ax);
      const s2 = cross(rbx, rby, -ay, ax);
      j.cross[row * 4] = a1;
      j.cross[row * 4 + 1] = a2;
      j.cross[row * 4 + 2] = s1;
      j.cross[row * 4 + 3] = s2;
      const k = mA + mB + iA * a1 * a1 + iB * a2 * a2;
      j.axialMass[row] = k > 0 ? 1 / k : 0;
      // Perpendicular/angle block; a body pair without rotational freedom
      // uses 1 on the angular diagonal so the block stays invertible.
      const k11 = mA + mB + iA * s1 * s1 + iB * s2 * s2;
      const k12 = iA * s1 + iB * s2;
      const k22 = angularSum > 0 ? angularSum : 1;
      writeInverse2(j.blockInverse, row * 3, k11, k12, k22);
      j.coordinate[row] = dx * ax + dy * ay;
      writeSoftness(j.hertz[row]!, j.dampingRatio[row]!, h, j.springSoftness, row * 3);
    } else {
      // Mouse joint: body B only; the angular row damps B's rotation.
      writePointBlock(j, row, 0, mB, 0, iB, 0, 0, rbx, rby);
      j.axialMass[row] = iB > 0 ? 1 / iB : 0;
      j.linearError[row * 2] = position[b * 2]! + rbx - j.target[row * 2]!;
      j.linearError[row * 2 + 1] = position[b * 2 + 1]! + rby - j.target[row * 2 + 1]!;
      writeSoftness(j.hertz[row]!, j.dampingRatio[row]!, h, j.springSoftness, row * 3);
    }

    const scale = warmStartFactor;
    j.impulse[row * 3] = j.impulse[row * 3]! * scale;
    j.impulse[row * 3 + 1] = j.impulse[row * 3 + 1]! * scale;
    j.impulse[row * 3 + 2] = j.impulse[row * 3 + 2]! * scale;
    // A distance joint given limits or a spring no longer solves its rigid
    // row, so that row's impulse would otherwise be warm-started forever.
    if (type === JOINT2_DISTANCE && (flags & (JOINT_SPRING | JOINT_LIMIT)) !== 0) {
      j.impulse[row * 3] = 0;
    }
    j.springImpulse[row] = (flags & JOINT_SPRING) !== 0 ? j.springImpulse[row]! * scale : 0;
    j.motorImpulse[row] = (flags & JOINT_MOTOR) !== 0 ? j.motorImpulse[row]! * scale : 0;
    const hasLimit = (flags & JOINT_LIMIT) !== 0;
    j.lowerImpulse[row] = hasLimit ? j.lowerImpulse[row]! * scale : 0;
    j.upperImpulse[row] = hasLimit ? j.upperImpulse[row]! * scale : 0;
  }
}

/**
 * Point constraint block K = (mA + mB)·E + iA·[−rAy, rAx]ᵀ[−rAy, rAx] + iB·(…),
 * stored as its symmetric inverse.
 */
function writePointBlock(
  j: JointColumns2,
  row: number,
  mA: number,
  mB: number,
  iA: number,
  iB: number,
  rax: number,
  ray: number,
  rbx: number,
  rby: number,
): void {
  const k11 = mA + mB + iA * ray * ray + iB * rby * rby;
  const k12 = -iA * rax * ray - iB * rbx * rby;
  const k22 = mA + mB + iA * rax * rax + iB * rbx * rbx;
  writeInverse2(j.blockInverse, row * 3, k11, k12, k22);
}

/** Inverse of the symmetric 2×2 matrix [[k11, k12], [k12, k22]]; zero when singular. */
export function writeInverse2(
  out: Float64Array,
  offset: number,
  k11: number,
  k12: number,
  k22: number,
): void {
  const det = k11 * k22 - k12 * k12;
  const inv = det !== 0 ? 1 / det : 0;
  out[offset] = k22 * inv;
  out[offset + 1] = -k12 * inv;
  out[offset + 2] = k11 * inv;
}
