import { ValidationError, StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import type { SolverBodyColumns3 } from "../../shared/solver-bodies.js";
import {
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  writeSoftness,
} from "../../shared/joint/joint-common.js";

/** Pins the anchors together; free relative rotation. */
export const JOINT3_SPHERICAL = 0;
/** Pins the anchors and aligns the hinge axes; limit, motor and spring about the axis. */
export const JOINT3_REVOLUTE = 1;
/** Translation along the frame axis only; limit, motor and spring along it. */
export const JOINT3_PRISMATIC = 2;
/** Locks relative position and orientation, rigidly or through springs. */
export const JOINT3_FIXED = 3;
/** Keeps the anchor distance fixed, or within [lower, upper] with an optional spring. */
export const JOINT3_DISTANCE = 4;
/** Pulls body B's anchor to a world target with a soft, force-limited spring. */
export const JOINT3_MOUSE = 5;

/**
 * Columns of 3D joints, one SoA table for every type (joints are few and
 * heterogeneous). Each body carries a joint frame: an anchor and a rotation
 * whose x axis is the hinge / slider axis; the frames coincide when the
 * joint is at rest. Definition columns are written by `insert` and setters;
 * impulses persist across steps for warm starting; per-step columns are
 * rewritten by {@link prepareJoints3}.
 *
 * Impulses are world vectors, so warm starting does not depend on the
 * per-step basis: `impulse` is the linear (point or perpendicular) impulse
 * on body B, `angularImpulse` the angular one (fixed and prismatic locks,
 * the two hinge rows of a revolute joint). Axial rows (spring, motor,
 * limits, and the rigid row of a distance joint in `impulse[0]`) are
 * scalars along `axis`. A mouse joint keeps the rotation damping of body B
 * in `angularImpulse`.
 */
export const JOINT_SCHEMA3 = {
  type: "u8",
  flags: "u8",
  bodyA: "f64",
  bodyB: "f64",
  /** Body rows, refreshed by the world before preparation. */
  rowA: "i32",
  rowB: "i32",
  /** Anchors in the body origin frames. */
  localAnchorA: { type: "f64", components: 3 },
  localAnchorB: { type: "f64", components: 3 },
  /** Joint frame rotations relative to the bodies (quaternions x, y, z, w). */
  localFrameA: { type: "f64", components: 4 },
  localFrameB: { type: "f64", components: 4 },
  /** Distance rest length. */
  length: "f64",
  /** Limits: angle (revolute), translation (prismatic) or length (distance). */
  lower: "f64",
  upper: "f64",
  motorSpeed: "f64",
  /** Force (N) or torque (N·m) bound of the motor; force bound of the mouse joint. */
  maxMotorForce: "f64",
  /** Spring of the joint coordinate; fixed joint: linear spring (0 = rigid). */
  hertz: "f64",
  dampingRatio: "f64",
  /** Fixed joint angular spring (0 = rigid). */
  angularHertz: "f64",
  angularDampingRatio: "f64",
  /** Mouse target in world space. */
  target: { type: "f64", components: 3 },
  /** Accumulated linear (point / perpendicular) and angular impulses. */
  impulse: { type: "f64", components: 3 },
  angularImpulse: { type: "f64", components: 3 },
  springImpulse: "f64",
  motorImpulse: "f64",
  lowerImpulse: "f64",
  upperImpulse: "f64",
  // ---- per step
  massScaleA: "f64",
  massScaleB: "f64",
  /** Anchors relative to the centres of mass, in the body frames (for position iterations). */
  frameA: { type: "f64", components: 3 },
  frameB: { type: "f64", components: 3 },
  /**
   * World lever arms from the centres of mass: rA to A's anchor (prismatic:
   * to B's anchor, rA + d, so the axis turns with A) and rB to B's anchor.
   */
  rA: { type: "f64", components: 3 },
  rB: { type: "f64", components: 3 },
  /** Unit world axis (hinge, slider, distance direction) and two perpendiculars. */
  axis: { type: "f64", components: 3 },
  perpendicular: { type: "f64", components: 6 },
  /** Inverse of the linear block: 3×3 point (packed xx, yy, zz, xy, xz, yz) or 2×2 perpendicular (11, 12, 22). */
  linearInverse: { type: "f64", components: 6 },
  /** Inverse of the angular block: 3×3 lock (packed) or 2×2 hinge (11, 12, 22). */
  angularInverse: { type: "f64", components: 6 },
  /** 1 / effective mass of the axial row; 0 when it cannot move. */
  axialMass: "f64",
  /** Joint coordinate at the start of the step: angle, translation or length. */
  coordinate: "f64",
  /** Errors at the start of the step for soft rows: separation (fixed, mouse) and rotation vector (fixed). */
  linearError: { type: "f64", components: 3 },
  angularError: { type: "f64", components: 3 },
  /** Softness (biasRate, massScale, impulseScale) of the primary and the fixed-joint angular spring. */
  springSoftness: { type: "f64", components: 3 },
  angularSoftness: { type: "f64", components: 3 },
} as const;

export type JointColumns3 = SoaColumns<typeof JOINT_SCHEMA3>;

/** Body columns read by joint preparation; `RigidBodyStore3` columns satisfy it. */
export interface JointBodyColumns3 extends SolverBodyColumns3 {
  readonly localCenter: Float64Array;
}

/** Validated definition of a 3D joint (the world converts user descriptors). */
export interface JointInit3 {
  readonly type: number;
  readonly flags: number;
  readonly bodyA: Entity;
  readonly bodyB: Entity;
  readonly localAnchorA: readonly [number, number, number];
  readonly localAnchorB: readonly [number, number, number];
  readonly localFrameA?: readonly [number, number, number, number];
  readonly localFrameB?: readonly [number, number, number, number];
  readonly length?: number;
  readonly lower?: number;
  readonly upper?: number;
  readonly motorSpeed?: number;
  readonly maxMotorForce?: number;
  readonly hertz?: number;
  readonly dampingRatio?: number;
  readonly angularHertz?: number;
  readonly angularDampingRatio?: number;
  readonly target?: readonly [number, number, number];
}

const IDENTITY = [0, 0, 0, 1] as const;
const ORIGIN = [0, 0, 0] as const;

/** Owner of all 3D joints, keyed by joint entity; satisfies the ECS storage contract. */
export class JointStore3 {
  /** Called with the row and entity before a joint is removed. */
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof JOINT_SCHEMA3>;

  constructor(initialCapacity = 16) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(JOINT_SCHEMA3, { initialCapacity });
  }

  get columns(): JointColumns3 {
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

  insert(entity: Entity, init: JointInit3, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    const c = this.store.columns;
    c.type[row] = init.type;
    c.flags[row] = init.flags;
    c.bodyA[row] = init.bodyA;
    c.bodyB[row] = init.bodyB;
    c.rowA[row] = -1;
    c.rowB[row] = -1;
    c.localAnchorA.set(init.localAnchorA, row * 3);
    c.localAnchorB.set(init.localAnchorB, row * 3);
    c.localFrameA.set(init.localFrameA ?? IDENTITY, row * 4);
    c.localFrameB.set(init.localFrameB ?? IDENTITY, row * 4);
    c.length[row] = init.length ?? 0;
    c.lower[row] = init.lower ?? 0;
    c.upper[row] = init.upper ?? 0;
    c.motorSpeed[row] = init.motorSpeed ?? 0;
    c.maxMotorForce[row] = init.maxMotorForce ?? 0;
    c.hertz[row] = init.hertz ?? 0;
    c.dampingRatio[row] = init.dampingRatio ?? 0;
    c.angularHertz[row] = init.angularHertz ?? 0;
    c.angularDampingRatio[row] = init.angularDampingRatio ?? 0;
    c.target.set(init.target ?? ORIGIN, row * 3);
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

// ------------------------------------------------------------ preparation

/** Scratch for quaternion and vector temporaries of preparation; not re-entrant. */
const Q = new Float64Array(8);
const V = new Float64Array(9);
const M = new Float64Array(12);

/** out[o..o+3] = a[ia..] · b[ib..] (quaternions x, y, z, w). */
export function multiplyQuaternions(
  a: Float64Array,
  ia: number,
  b: Float64Array,
  ib: number,
  out: Float64Array,
  o: number,
): void {
  const ax = a[ia]!;
  const ay = a[ia + 1]!;
  const az = a[ia + 2]!;
  const aw = a[ia + 3]!;
  const bx = b[ib]!;
  const by = b[ib + 1]!;
  const bz = b[ib + 2]!;
  const bw = b[ib + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out[o..o+2] = R(q[iq..])·(x, y, z). */
export function rotateVector(
  q: Float64Array,
  iq: number,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
  o: number,
): void {
  const qx = q[iq]!;
  const qy = q[iq + 1]!;
  const qz = q[iq + 2]!;
  const qw = q[iq + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[o] = x + qw * tx + qy * tz - qz * ty;
  out[o + 1] = y + qw * ty + qz * tx - qx * tz;
  out[o + 2] = z + qw * tz + qx * ty - qy * tx;
}

/**
 * World joint frames FA = qA·fA and FB = qB·fB of joint `row` into
 * out[0..3] and out[4..7].
 */
export function jointFrames3(
  j: JointColumns3,
  row: number,
  orientation: Float64Array,
  a: number,
  b: number,
  out: Float64Array,
): void {
  multiplyQuaternions(orientation, a * 4, j.localFrameA, row * 4, out, 0);
  multiplyQuaternions(orientation, b * 4, j.localFrameB, row * 4, out, 4);
}

/**
 * Rotation of frame B relative to frame A, FA⁻¹·FB, as a rotation vector in
 * world space (axis · angle, |angle| ≤ π) written to out[o..o+2]; `frames`
 * holds FA and FB as written by {@link jointFrames3}.
 */
export function relativeRotationVector(frames: Float64Array, out: Float64Array, o: number): void {
  // q = conj(FA)·FB
  const ax = -frames[0]!;
  const ay = -frames[1]!;
  const az = -frames[2]!;
  const aw = frames[3]!;
  const bx = frames[4]!;
  const by = frames[5]!;
  const bz = frames[6]!;
  const bw = frames[7]!;
  let x = aw * bx + ax * bw + ay * bz - az * by;
  let y = aw * by - ax * bz + ay * bw + az * bx;
  let z = aw * bz + ax * by - ay * bx + az * bw;
  let w = aw * bw - ax * bx - ay * by - az * bz;
  // q and −q are the same rotation; the shorter one has w ≥ 0.
  if (w < 0) {
    x = -x;
    y = -y;
    z = -z;
    w = -w;
  }
  const s = Math.sqrt(x * x + y * y + z * z);
  const scale = s < 1e-12 ? 2 : (2 * StrictMath.atan2(s, w)) / s;
  // Local (frame A) rotation vector → world.
  rotateVector(frames, 0, x * scale, y * scale, z * scale, out, o);
}

/** Twist angle of FA⁻¹·FB about the frame x axis, in (−π, π]. */
export function twistAngle(frames: Float64Array): number {
  const ax = -frames[0]!;
  const ay = -frames[1]!;
  const az = -frames[2]!;
  const aw = frames[3]!;
  const bx = frames[4]!;
  const by = frames[5]!;
  const bz = frames[6]!;
  const bw = frames[7]!;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  let angle = 2 * StrictMath.atan2(x, w);
  if (angle > Math.PI) angle -= 2 * Math.PI;
  else if (angle <= -Math.PI) angle += 2 * Math.PI;
  return angle;
}

/**
 * Adds −[r]×·I·[r]× (the angular part of a point constraint's effective
 * mass, symmetric, packed xx, yy, zz, xy, xz, yz) scaled by `scale` to
 * out[o..o+5]; `inertia` is a packed inverse inertia at `k`.
 */
export function addPointAngularTerm(
  inertia: Float64Array,
  k: number,
  scale: number,
  rx: number,
  ry: number,
  rz: number,
  out: Float64Array,
  o: number,
): void {
  if (scale === 0) return;
  const xx = inertia[k]! * scale;
  const yy = inertia[k + 1]! * scale;
  const zz = inertia[k + 2]! * scale;
  const xy = inertia[k + 3]! * scale;
  const xz = inertia[k + 4]! * scale;
  const yz = inertia[k + 5]! * scale;
  // Column c of −[r]×·I·[r]× is −r × (I·(r × e_c)).
  for (let c = 0; c < 3; c++) {
    const ex = c === 0 ? 1 : 0;
    const ey = c === 1 ? 1 : 0;
    const ez = c === 2 ? 1 : 0;
    const ux = ry * ez - rz * ey;
    const uy = rz * ex - rx * ez;
    const uz = rx * ey - ry * ex;
    const ix = xx * ux + xy * uy + xz * uz;
    const iy = xy * ux + yy * uy + yz * uz;
    const iz = xz * ux + yz * uy + zz * uz;
    M[c * 3] = -(ry * iz - rz * iy);
    M[c * 3 + 1] = -(rz * ix - rx * iz);
    M[c * 3 + 2] = -(rx * iy - ry * ix);
  }
  out[o] = out[o]! + M[0]!;
  out[o + 1] = out[o + 1]! + M[4]!;
  out[o + 2] = out[o + 2]! + M[8]!;
  out[o + 3] = out[o + 3]! + M[1]!;
  out[o + 4] = out[o + 4]! + M[2]!;
  out[o + 5] = out[o + 5]! + M[5]!;
}

/** Relative rank tolerance of {@link invertSymmetric3}. */
const SINGULAR_TOLERANCE = 1e-12;

/**
 * Pseudo-inverse of a packed symmetric positive semi-definite 3×3 matrix
 * (an effective-mass block K) in place: the inverse on K's range, zero on
 * its null space.
 *
 * K is singular when a body cannot rotate about some axis (rotation locks,
 * static partner). Zeroing the whole inverse would also disable the rows on
 * the axes that can still move, so only the null space is removed. Locked
 * axes are body-local and rotated in world space, and the null spaces of two
 * bodies intersect, so it is found from K itself:
 * - rank 3: the ordinary inverse.
 * - rank 2: adj(K) = λ₁λ₂·n·nᵀ with n the unit null vector and
 *   λ₁λ₂ = tr adj(K) > 0, so with P = n·nᵀ and s > 0,
 *   K⁺ = (K + s·P)⁻¹ − P / s.
 * - rank ≤ 1: K = tr(K)·u·uᵀ, so K⁺ = K / tr(K)².
 * Ranks are decided relative to s, the largest diagonal entry, which
 * bounds every entry of a positive semi-definite matrix.
 */
export function invertSymmetric3(m: Float64Array, o: number): void {
  const xx = m[o]!;
  const yy = m[o + 1]!;
  const zz = m[o + 2]!;
  const xy = m[o + 3]!;
  const xz = m[o + 4]!;
  const yz = m[o + 5]!;
  const s = Math.max(xx, yy, zz);
  const cxx = yy * zz - yz * yz;
  const cyy = xx * zz - xz * xz;
  const czz = xx * yy - xy * xy;
  const cxy = xz * yz - xy * zz;
  const cxz = xy * yz - xz * yy;
  const cyz = xy * xz - xx * yz;
  const det = xx * cxx + xy * cxy + xz * cxz;
  if (det > SINGULAR_TOLERANCE * s * s * s) {
    writeSymmetricInverse(m, o, xx, yy, zz, xy, xz, yz);
    return;
  }
  const adjTrace = cxx + cyy + czz;
  if (adjTrace > SINGULAR_TOLERANCE * s * s) {
    const p = 1 / adjTrace;
    const pxx = cxx * p;
    const pyy = cyy * p;
    const pzz = czz * p;
    const pxy = cxy * p;
    const pxz = cxz * p;
    const pyz = cyz * p;
    writeSymmetricInverse(
      m,
      o,
      xx + s * pxx,
      yy + s * pyy,
      zz + s * pzz,
      xy + s * pxy,
      xz + s * pxz,
      yz + s * pyz,
    );
    const q = 1 / s;
    m[o] = m[o]! - pxx * q;
    m[o + 1] = m[o + 1]! - pyy * q;
    m[o + 2] = m[o + 2]! - pzz * q;
    m[o + 3] = m[o + 3]! - pxy * q;
    m[o + 4] = m[o + 4]! - pxz * q;
    m[o + 5] = m[o + 5]! - pyz * q;
    return;
  }
  const trace = xx + yy + zz;
  const inv = trace > 0 ? 1 / (trace * trace) : 0;
  m[o] = xx * inv;
  m[o + 1] = yy * inv;
  m[o + 2] = zz * inv;
  m[o + 3] = xy * inv;
  m[o + 4] = xz * inv;
  m[o + 5] = yz * inv;
}

/** Inverse of the non-singular packed symmetric matrix (xx … yz) into m[o..o+5]. */
function writeSymmetricInverse(
  m: Float64Array,
  o: number,
  xx: number,
  yy: number,
  zz: number,
  xy: number,
  xz: number,
  yz: number,
): void {
  const cxx = yy * zz - yz * yz;
  const cxy = xz * yz - xy * zz;
  const cxz = xy * yz - xz * yy;
  const inv = 1 / (xx * cxx + xy * cxy + xz * cxz);
  m[o] = cxx * inv;
  m[o + 1] = (xx * zz - xz * xz) * inv;
  m[o + 2] = (xx * yy - xy * xy) * inv;
  m[o + 3] = cxy * inv;
  m[o + 4] = cxz * inv;
  m[o + 5] = (xy * xz - xx * yz) * inv;
}

/** u·S·v for a packed symmetric S at `k` scaled by `scale`. */
export function symmetricForm(
  s: Float64Array,
  k: number,
  scale: number,
  ux: number,
  uy: number,
  uz: number,
  vx: number,
  vy: number,
  vz: number,
): number {
  if (scale === 0) return 0;
  return (
    scale *
    ((s[k]! * vx + s[k + 3]! * vy + s[k + 4]! * vz) * ux +
      (s[k + 3]! * vx + s[k + 1]! * vy + s[k + 5]! * vz) * uy +
      (s[k + 4]! * vx + s[k + 5]! * vy + s[k + 2]! * vz) * uz)
  );
}

/** Inverse of the symmetric 2×2 matrix [[k11, k12], [k12, k22]] into out[o..o+2]; zero when singular. */
function writeInverse2x2(
  out: Float64Array,
  o: number,
  k11: number,
  k12: number,
  k22: number,
): void {
  const det = k11 * k22 - k12 * k12;
  const inv = det !== 0 ? 1 / det : 0;
  out[o] = k22 * inv;
  out[o + 1] = -k12 * inv;
  out[o + 2] = k11 * inv;
}

/** Angular 3×3 lock block (IA + IB)⁻¹ into out[o..o+5]. */
function writeAngularLock(
  inertia: Float64Array,
  a: number,
  sA: number,
  b: number,
  sB: number,
  out: Float64Array,
  o: number,
): void {
  for (let i = 0; i < 6; i++) out[o + i] = inertia[a * 6 + i]! * sA + inertia[b * 6 + i]! * sB;
  invertSymmetric3(out, o);
}

/**
 * Per-step 3D joint data: lever arms, world axes, block inverses, joint
 * coordinates, start-of-step errors for soft rows and spring softness for
 * step `h`. Bodies that cannot move this step get a mass scale of 0.
 * Warm-start impulses are scaled by `warmStartFactor`; those of disabled
 * limits, motors and springs are dropped. Precondition: `rowA` / `rowB`
 * are current and the bodies' world inverse inertias are up to date.
 */
export function prepareJoints3(
  joints: JointStore3,
  bodies: JointBodyColumns3,
  isSimulated: (bodyRow: number) => boolean,
  h: number,
  warmStartFactor: number,
): void {
  const j = joints.columns;
  const { position, orientation, inverseMass, inverseInertiaWorld: I, localCenter } = bodies;
  for (let row = 0; row < joints.size; row++) {
    const a = j.rowA[row]!;
    const b = j.rowB[row]!;
    const type = j.type[row]!;
    const flags = j.flags[row]!;
    const sA = isSimulated(a) ? 1 : 0;
    const sB = isSimulated(b) ? 1 : 0;
    j.massScaleA[row] = sA;
    j.massScaleB[row] = sB;
    const mA = inverseMass[a]! * sA;
    const mB = inverseMass[b]! * sB;
    const r3 = row * 3;
    for (let i = 0; i < 3; i++) {
      j.frameA[r3 + i] = j.localAnchorA[r3 + i]! - localCenter[a * 3 + i]!;
      j.frameB[r3 + i] = j.localAnchorB[r3 + i]! - localCenter[b * 3 + i]!;
    }
    rotateVector(orientation, a * 4, j.frameA[r3]!, j.frameA[r3 + 1]!, j.frameA[r3 + 2]!, V, 0);
    rotateVector(orientation, b * 4, j.frameB[r3]!, j.frameB[r3 + 1]!, j.frameB[r3 + 2]!, V, 3);
    let rax = V[0]!;
    let ray = V[1]!;
    let raz = V[2]!;
    const rbx = V[3]!;
    const rby = V[4]!;
    const rbz = V[5]!;
    // Separation of the anchors d = (cB + rB) − (cA + rA).
    const dx = position[b * 3]! + rbx - position[a * 3]! - rax;
    const dy = position[b * 3 + 1]! + rby - position[a * 3 + 1]! - ray;
    const dz = position[b * 3 + 2]! + rbz - position[a * 3 + 2]! - raz;
    jointFrames3(j, row, orientation, a, b, Q);
    // Frame A axes in world space: x is the joint axis.
    rotateVector(Q, 0, 1, 0, 0, V, 0);
    rotateVector(Q, 0, 0, 1, 0, V, 3);
    rotateVector(Q, 0, 0, 0, 1, V, 6);
    const r6 = row * 6;
    for (let i = 0; i < 6; i++) j.perpendicular[r6 + i] = V[3 + i]!;
    let ax = V[0]!;
    let ay = V[1]!;
    let az = V[2]!;

    if (type === JOINT3_DISTANCE) {
      const length = Math.sqrt(dx * dx + dy * dy + dz * dz);
      // Coincident anchors have no direction; any axis keeps the row defined.
      ax = length > 1e-12 ? dx / length : 1;
      ay = length > 1e-12 ? dy / length : 0;
      az = length > 1e-12 ? dz / length : 0;
      j.coordinate[row] = length;
    } else if (type === JOINT3_PRISMATIC) {
      // The slider rows use the arm to B's anchor so the axis turns with A.
      rax += dx;
      ray += dy;
      raz += dz;
      j.coordinate[row] = dx * ax + dy * ay + dz * az;
    } else if (type === JOINT3_REVOLUTE) {
      j.coordinate[row] = twistAngle(Q);
    }
    j.rA[r3] = rax;
    j.rA[r3 + 1] = ray;
    j.rA[r3 + 2] = raz;
    j.rB[r3] = rbx;
    j.rB[r3 + 1] = rby;
    j.rB[r3 + 2] = rbz;
    j.axis[r3] = ax;
    j.axis[r3 + 1] = ay;
    j.axis[r3 + 2] = az;

    // Axial row: k = mA + mB + (rA×a)·IA·(rA×a) + (rB×a)·IB·(rB×a), or the
    // pure angular (IA + IB) form about the hinge axis.
    if (type === JOINT3_REVOLUTE) {
      const k =
        symmetricForm(I, a * 6, sA, ax, ay, az, ax, ay, az) +
        symmetricForm(I, b * 6, sB, ax, ay, az, ax, ay, az);
      j.axialMass[row] = k > 0 ? 1 / k : 0;
    } else {
      const cax = ray * az - raz * ay;
      const cay = raz * ax - rax * az;
      const caz = rax * ay - ray * ax;
      const cbx = rby * az - rbz * ay;
      const cby = rbz * ax - rbx * az;
      const cbz = rbx * ay - rby * ax;
      const k =
        mA +
        mB +
        symmetricForm(I, a * 6, sA, cax, cay, caz, cax, cay, caz) +
        symmetricForm(I, b * 6, sB, cbx, cby, cbz, cbx, cby, cbz);
      j.axialMass[row] = k > 0 ? 1 / k : 0;
    }

    if (
      type === JOINT3_SPHERICAL ||
      type === JOINT3_REVOLUTE ||
      type === JOINT3_FIXED ||
      type === JOINT3_MOUSE
    ) {
      // Point block K = (mA + mB)·E − [rA]×IA[rA]× − [rB]×IB[rB]×.
      const isMouse = type === JOINT3_MOUSE;
      const o = r6;
      const lin = j.linearInverse;
      const m = (isMouse ? 0 : mA) + mB;
      lin[o] = m;
      lin[o + 1] = m;
      lin[o + 2] = m;
      lin[o + 3] = 0;
      lin[o + 4] = 0;
      lin[o + 5] = 0;
      if (!isMouse) addPointAngularTerm(I, a * 6, sA, rax, ray, raz, lin, o);
      addPointAngularTerm(I, b * 6, sB, rbx, rby, rbz, lin, o);
      invertSymmetric3(lin, o);
    }
    if (type === JOINT3_REVOLUTE) {
      // Hinge rows: relative angular velocity along both perpendiculars.
      const p = j.perpendicular;
      const k11 =
        symmetricForm(
          I,
          a * 6,
          sA,
          p[r6]!,
          p[r6 + 1]!,
          p[r6 + 2]!,
          p[r6]!,
          p[r6 + 1]!,
          p[r6 + 2]!,
        ) +
        symmetricForm(I, b * 6, sB, p[r6]!, p[r6 + 1]!, p[r6 + 2]!, p[r6]!, p[r6 + 1]!, p[r6 + 2]!);
      const k12 =
        symmetricForm(
          I,
          a * 6,
          sA,
          p[r6]!,
          p[r6 + 1]!,
          p[r6 + 2]!,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
        ) +
        symmetricForm(
          I,
          b * 6,
          sB,
          p[r6]!,
          p[r6 + 1]!,
          p[r6 + 2]!,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
        );
      const k22 =
        symmetricForm(
          I,
          a * 6,
          sA,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
        ) +
        symmetricForm(
          I,
          b * 6,
          sB,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
          p[r6 + 3]!,
          p[r6 + 4]!,
          p[r6 + 5]!,
        );
      writeInverse2x2(j.angularInverse, r6, k11, k12, k22);
    }
    if (type === JOINT3_FIXED || type === JOINT3_PRISMATIC) {
      writeAngularLock(I, a, sA, b, sB, j.angularInverse, r6);
    } else if (type === JOINT3_MOUSE) {
      // Rotation damping of B: angular mass I_B = (I_B⁻¹)⁻¹.
      writeAngularLock(I, a, 0, b, sB, j.angularInverse, r6);
    }
    if (type === JOINT3_PRISMATIC) {
      // Perpendicular rows with arms (rA + d) and rB.
      const p = j.perpendicular;
      for (let i = 0; i < 2; i++) {
        const px = p[r6 + i * 3]!;
        const py = p[r6 + i * 3 + 1]!;
        const pz = p[r6 + i * 3 + 2]!;
        V[i * 3] = ray * pz - raz * py;
        V[i * 3 + 1] = raz * px - rax * pz;
        V[i * 3 + 2] = rax * py - ray * px;
        M[i * 3] = rby * pz - rbz * py;
        M[i * 3 + 1] = rbz * px - rbx * pz;
        M[i * 3 + 2] = rbx * py - rby * px;
      }
      const form = (u: number, v: number) =>
        symmetricForm(I, a * 6, sA, V[u]!, V[u + 1]!, V[u + 2]!, V[v]!, V[v + 1]!, V[v + 2]!) +
        symmetricForm(I, b * 6, sB, M[u]!, M[u + 1]!, M[u + 2]!, M[v]!, M[v + 1]!, M[v + 2]!);
      writeInverse2x2(j.linearInverse, r6, mA + mB + form(0, 0), form(0, 3), mA + mB + form(3, 3));
    }
    if (type === JOINT3_FIXED) {
      j.linearError[r3] = dx;
      j.linearError[r3 + 1] = dy;
      j.linearError[r3 + 2] = dz;
      relativeRotationVector(Q, j.angularError, r3);
      writeSoftness(j.angularHertz[row]!, j.angularDampingRatio[row]!, h, j.angularSoftness, r3);
    } else if (type === JOINT3_MOUSE) {
      j.linearError[r3] = position[b * 3]! + rbx - j.target[r3]!;
      j.linearError[r3 + 1] = position[b * 3 + 1]! + rby - j.target[r3 + 1]!;
      j.linearError[r3 + 2] = position[b * 3 + 2]! + rbz - j.target[r3 + 2]!;
    }
    writeSoftness(j.hertz[row]!, j.dampingRatio[row]!, h, j.springSoftness, r3);

    const scale = warmStartFactor;
    for (let i = 0; i < 3; i++) {
      j.impulse[r3 + i] = j.impulse[r3 + i]! * scale;
      j.angularImpulse[r3 + i] = j.angularImpulse[r3 + i]! * scale;
    }
    // A distance joint given limits or a spring no longer solves its rigid
    // row, so that row's impulse would otherwise be warm-started forever.
    if (type === JOINT3_DISTANCE && (flags & (JOINT_SPRING | JOINT_LIMIT)) !== 0) {
      j.impulse[r3] = 0;
    }
    j.springImpulse[row] = (flags & JOINT_SPRING) !== 0 ? j.springImpulse[row]! * scale : 0;
    j.motorImpulse[row] = (flags & JOINT_MOTOR) !== 0 ? j.motorImpulse[row]! * scale : 0;
    const hasLimit = (flags & JOINT_LIMIT) !== 0;
    j.lowerImpulse[row] = hasLimit ? j.lowerImpulse[row]! * scale : 0;
    j.upperImpulse[row] = hasLimit ? j.upperImpulse[row]! * scale : 0;
  }
}
