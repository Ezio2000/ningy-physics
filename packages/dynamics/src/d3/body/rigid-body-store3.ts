import { ValidationError } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import type { MassProperties3 } from "@ningy/physics-geometry";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import { Matrix3, type QuaternionLike, Vector3, type Vector3Like } from "@ningy/physics-math";
import {
  BODY_ALLOW_SLEEP,
  BODY_AWAKE,
  BODY_DYNAMIC,
  LOCK_ROTATION_X,
  LOCK_ROTATION_Y,
  LOCK_ROTATION_Z,
} from "../../shared/body-type.js";

/**
 * Column layout of 3D rigid bodies.
 *
 * Positions are centres of mass in world space; the body origin (the frame
 * colliders are attached to) is `position − R·localCenter`. Symmetric 3×3
 * tensors are packed as `xx, yy, zz, xy, xz, yz`.
 */
export const RIGID_BODY_SCHEMA3 = {
  position: { type: "f64", components: 3 },
  orientation: { type: "f64", components: 4 },
  linearVelocity: { type: "f64", components: 3 },
  angularVelocity: { type: "f64", components: 3 },
  force: { type: "f64", components: 3 },
  torque: { type: "f64", components: 3 },
  localCenter: { type: "f64", components: 3 },
  inverseInertiaLocal: { type: "f64", components: 6 },
  inverseInertiaWorld: { type: "f64", components: 6 },
  mass: "f64",
  inverseMass: "f64",
  linearDamping: "f64",
  angularDamping: "f64",
  gravityFactor: "f64",
  maxLinearSpeed: "f64",
  maxAngularSpeed: "f64",
  sleepTime: "f64",
  type: "u8",
  flags: "u8",
  locks: "u8",
} as const;

export type RigidBodyColumns3 = SoaColumns<typeof RIGID_BODY_SCHEMA3>;

/** Values a new body starts with; omitted members take neutral defaults. */
export interface RigidBodyInit3 {
  readonly type: number;
  /** Body origin in world space. */
  readonly position?: Vector3Like;
  readonly orientation?: QuaternionLike;
  readonly linearVelocity?: Vector3Like;
  readonly angularVelocity?: Vector3Like;
  readonly linearDamping?: number;
  readonly angularDamping?: number;
  readonly gravityFactor?: number;
  readonly maxLinearSpeed?: number;
  readonly maxAngularSpeed?: number;
  readonly allowSleep?: boolean;
  readonly locks?: number;
}

/**
 * Sole owner of rigid body state. Rows are dense and keyed by entity; the
 * store satisfies the ECS storage contract structurally so a world can
 * register it as the storage of its body component.
 *
 * Invariants:
 * - Static and kinematic bodies have zero inverse mass and inertia.
 * - Orientations are unit quaternions.
 * - `inverseInertiaWorld` equals R·I⁻¹·Rᵀ after {@link updateWorldInertia}
 *   or the integration kernels have run.
 */
export class RigidBodyStore3 {
  /**
   * Runs before a body's row is removed, whichever path removed it (physics
   * API or ECS despawn), so the owner can release dependent state such as
   * the body's colliders.
   */
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private massRevision = 0;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof RIGID_BODY_SCHEMA3>;

  constructor(initialCapacity = 256) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(RIGID_BODY_SCHEMA3, { initialCapacity });
  }

  /** Current columns; re-read after creating bodies, which may grow them. */
  get columns(): RigidBodyColumns3 {
    return this.store.columns;
  }

  get size(): number {
    return this.rows.size;
  }

  get version(): number {
    return this.rows.version;
  }

  /** Incremented whenever mass properties (and so the centre of mass) of any body change. */
  get massVersion(): number {
    return this.massRevision;
  }

  get byteLength(): number {
    return this.store.byteLength;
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

  insert(entity: Entity, init: RigidBodyInit3, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    const c = this.store.columns;
    const p = init.position;
    const q = init.orientation;
    const v = init.linearVelocity;
    const w = init.angularVelocity;
    if (p !== undefined) setVec3(c.position, row, p.x, p.y, p.z);
    if (q !== undefined) setQuat(c.orientation, row, q.x, q.y, q.z, q.w);
    else c.orientation[row * 4 + 3] = 1;
    if (v !== undefined) setVec3(c.linearVelocity, row, v.x, v.y, v.z);
    if (w !== undefined) setVec3(c.angularVelocity, row, w.x, w.y, w.z);
    c.type[row] = init.type;
    c.linearDamping[row] = init.linearDamping ?? 0;
    c.angularDamping[row] = init.angularDamping ?? 0;
    c.gravityFactor[row] = init.gravityFactor ?? 1;
    c.maxLinearSpeed[row] = init.maxLinearSpeed ?? Infinity;
    c.maxAngularSpeed[row] = init.maxAngularSpeed ?? Infinity;
    c.locks[row] = init.locks ?? 0;
    c.flags[row] = BODY_AWAKE | (init.allowSleep === false ? 0 : BODY_ALLOW_SLEEP);
    // Until colliders provide mass, dynamic bodies follow the massless rule of setMassProperties.
    this.applyMass(row, init.type === BODY_DYNAMIC ? 1 : 0, ZERO_INERTIA, 0, 0, 0);
  }

  /** Copies the bodies (memento). */
  saveState(): KeyedStoreState {
    return { rows: this.rows.saveState(), store: this.store.saveState() };
  }

  /**
   * Replaces all bodies with `state` from {@link saveState}, without calling
   * `onRemove`. Versions advance so caches keyed on them refresh.
   */
  loadState(state: KeyedStoreState): void {
    if (state.rows.entities.length !== state.store.size) {
      throw new ValidationError("bodies", "entity and row counts differ");
    }
    this.store.loadState(state.store);
    this.rows.loadState(state.rows);
    this.massRevision++;
  }

  remove(entity: Entity): boolean {
    const existing = this.rows.rowOf(entity);
    if (existing < 0) return false;
    this.onRemove?.(existing, entity);
    // The hook may have changed other rows; look the entity up again.
    const row = this.rows.remove(entity);
    this.store.swapRemove(row);
    return true;
  }

  isDynamic(row: number): boolean {
    return this.store.columns.type[row] === BODY_DYNAMIC;
  }

  isAwake(row: number): boolean {
    return (this.store.columns.flags[row]! & BODY_AWAKE) !== 0;
  }

  /** Wakes or puts a body to sleep. Sleeping clears velocities and the sleep timer restarts on wake. */
  setAwake(row: number, isAwake: boolean): void {
    const c = this.store.columns;
    if (isAwake) {
      c.flags[row] = c.flags[row]! | BODY_AWAKE;
      c.sleepTime[row] = 0;
    } else {
      c.flags[row] = c.flags[row]! & ~BODY_AWAKE;
      setVec3(c.linearVelocity, row, 0, 0, 0);
      setVec3(c.angularVelocity, row, 0, 0, 0);
      setVec3(c.force, row, 0, 0, 0);
      setVec3(c.torque, row, 0, 0, 0);
    }
  }

  /** Body origin (the collider attachment frame) in world space. */
  getOrigin(row: number, out: Vector3): Vector3 {
    const c = this.store.columns;
    rotate(
      c.orientation,
      row,
      c.localCenter[row * 3]!,
      c.localCenter[row * 3 + 1]!,
      c.localCenter[row * 3 + 2]!,
      out,
    );
    return out.set(
      c.position[row * 3]! - out.x,
      c.position[row * 3 + 1]! - out.y,
      c.position[row * 3 + 2]! - out.z,
    );
  }

  /** Moves the body so its origin is at `origin`, keeping its orientation. */
  setOrigin(row: number, origin: Vector3Like): void {
    const c = this.store.columns;
    rotate(
      c.orientation,
      row,
      c.localCenter[row * 3]!,
      c.localCenter[row * 3 + 1]!,
      c.localCenter[row * 3 + 2]!,
      SCRATCH,
    );
    setVec3(c.position, row, origin.x + SCRATCH.x, origin.y + SCRATCH.y, origin.z + SCRATCH.z);
  }

  /** Rotates the body about its origin. `q` must be a unit quaternion. */
  setOrientation(row: number, q: QuaternionLike): void {
    const origin = this.getOrigin(row, ORIGIN);
    setQuat(this.store.columns.orientation, row, q.x, q.y, q.z, q.w);
    this.setOrigin(row, origin);
    this.updateWorldInertia(row);
  }

  /**
   * Installs mass properties computed from the body's colliders (centre and
   * inertia in the body frame). The origin stays fixed while the centre of
   * mass moves. Dynamic bodies without mass get unit mass and no rotation,
   * so they still fall and collide predictably.
   */
  setMassProperties(row: number, properties: MassProperties3): void {
    this.massRevision++;
    const c = this.store.columns;
    const isDynamic = c.type[row] === BODY_DYNAMIC;
    const origin = this.getOrigin(row, ORIGIN);
    const mass = isDynamic ? (properties.mass > 0 ? properties.mass : 1) : 0;
    const hasInertia = isDynamic && properties.mass > 0;
    this.applyMass(
      row,
      mass,
      hasInertia ? properties.inertia : ZERO_INERTIA,
      properties.center.x,
      properties.center.y,
      properties.center.z,
    );
    this.setOrigin(row, origin);
    this.updateWorldInertia(row);
  }

  /** Changes rotation locks and re-derives the inverse inertia. */
  setLocks(row: number, locks: number, properties: MassProperties3): void {
    this.store.columns.locks[row] = locks;
    this.setMassProperties(row, properties);
  }

  /** Recomputes `inverseInertiaWorld = R·I⁻¹·Rᵀ` for one body. */
  updateWorldInertia(row: number): void {
    const c = this.store.columns;
    rotateSymmetric(c.orientation, c.inverseInertiaLocal, c.inverseInertiaWorld, row);
  }

  /** Accumulates a force at world point `point` (centre of mass when omitted). */
  applyForce(row: number, force: Vector3Like, point?: Vector3Like): void {
    const c = this.store.columns;
    const i = row * 3;
    c.force[i] = c.force[i]! + force.x;
    c.force[i + 1] = c.force[i + 1]! + force.y;
    c.force[i + 2] = c.force[i + 2]! + force.z;
    if (point === undefined) return;
    const rx = point.x - c.position[i]!;
    const ry = point.y - c.position[i + 1]!;
    const rz = point.z - c.position[i + 2]!;
    c.torque[i] = c.torque[i]! + ry * force.z - rz * force.y;
    c.torque[i + 1] = c.torque[i + 1]! + rz * force.x - rx * force.z;
    c.torque[i + 2] = c.torque[i + 2]! + rx * force.y - ry * force.x;
  }

  applyTorque(row: number, torque: Vector3Like): void {
    const c = this.store.columns;
    const i = row * 3;
    c.torque[i] = c.torque[i]! + torque.x;
    c.torque[i + 1] = c.torque[i + 1]! + torque.y;
    c.torque[i + 2] = c.torque[i + 2]! + torque.z;
  }

  /** Applies an instantaneous impulse at world point `point` (centre of mass when omitted). */
  applyImpulse(row: number, impulse: Vector3Like, point?: Vector3Like): void {
    const c = this.store.columns;
    const i = row * 3;
    const inverseMass = c.inverseMass[row]!;
    c.linearVelocity[i] = c.linearVelocity[i]! + inverseMass * impulse.x;
    c.linearVelocity[i + 1] = c.linearVelocity[i + 1]! + inverseMass * impulse.y;
    c.linearVelocity[i + 2] = c.linearVelocity[i + 2]! + inverseMass * impulse.z;
    if (point === undefined) return;
    const rx = point.x - c.position[i]!;
    const ry = point.y - c.position[i + 1]!;
    const rz = point.z - c.position[i + 2]!;
    this.applyAngularImpulse(
      row,
      ANGULAR.set(
        ry * impulse.z - rz * impulse.y,
        rz * impulse.x - rx * impulse.z,
        rx * impulse.y - ry * impulse.x,
      ),
    );
  }

  applyAngularImpulse(row: number, impulse: Vector3Like): void {
    const c = this.store.columns;
    const s = c.inverseInertiaWorld;
    const k = row * 6;
    const i = row * 3;
    const xx = s[k]!;
    const yy = s[k + 1]!;
    const zz = s[k + 2]!;
    const xy = s[k + 3]!;
    const xz = s[k + 4]!;
    const yz = s[k + 5]!;
    c.angularVelocity[i] = c.angularVelocity[i]! + xx * impulse.x + xy * impulse.y + xz * impulse.z;
    c.angularVelocity[i + 1] =
      c.angularVelocity[i + 1]! + xy * impulse.x + yy * impulse.y + yz * impulse.z;
    c.angularVelocity[i + 2] =
      c.angularVelocity[i + 2]! + xz * impulse.x + yz * impulse.y + zz * impulse.z;
  }

  dispose(): void {
    this.store.dispose();
  }

  private applyMass(
    row: number,
    mass: number,
    inertia: Matrix3,
    cx: number,
    cy: number,
    cz: number,
  ): void {
    const c = this.store.columns;
    c.mass[row] = mass;
    c.inverseMass[row] = mass > 0 ? 1 / mass : 0;
    setVec3(c.localCenter, row, cx, cy, cz);
    invertWithLocks(inertia, c.locks[row]!, INVERSE);
    const k = row * 6;
    const s = c.inverseInertiaLocal;
    s[k] = INVERSE.m00;
    s[k + 1] = INVERSE.m11;
    s[k + 2] = INVERSE.m22;
    s[k + 3] = INVERSE.m01;
    s[k + 4] = INVERSE.m02;
    s[k + 5] = INVERSE.m12;
  }
}

/** Module-private temporaries; never escape a method call. */
const ZERO_INERTIA = new Matrix3().setZero();
const INVERSE = new Matrix3();
const SCRATCH = new Vector3();
const ORIGIN = new Vector3();
const ANGULAR = new Vector3();

/** Relative determinant tolerance of {@link invertWithLocks}. */
const SINGULAR_TOLERANCE = 1e-12;

/**
 * Inverse of the inertia restricted to the unlocked rotation axes: locked
 * rows and columns are removed (replaced by a scaled identity), the block
 * inverted, and the locked entries zeroed again. A singular tensor (zero
 * inertia) yields a zero inverse, i.e. no rotation.
 *
 * Inertia scales with mass·length², so an absolute determinant tolerance
 * would call a 1 cm sphere (det ≈ 5e-21) singular. The tolerance is relative
 * to s³, where s is the largest diagonal entry; for a symmetric positive
 * semi-definite tensor that bounds every entry. Locked axes are filled with s
 * rather than 1 so they do not distort the determinant's scale.
 */
function invertWithLocks(inertia: Matrix3, locks: number, out: Matrix3): void {
  out.copy(inertia);
  const s = Math.max(Math.abs(out.m00), Math.abs(out.m11), Math.abs(out.m22));
  const lockX = (locks & LOCK_ROTATION_X) !== 0;
  const lockY = (locks & LOCK_ROTATION_Y) !== 0;
  const lockZ = (locks & LOCK_ROTATION_Z) !== 0;
  if (lockX) out.set(s, 0, 0, 0, out.m11, out.m12, 0, out.m21, out.m22);
  if (lockY) out.set(out.m00, 0, out.m02, 0, s, 0, out.m20, 0, out.m22);
  if (lockZ) out.set(out.m00, out.m01, 0, out.m10, out.m11, 0, 0, 0, s);
  if (!out.invert(SINGULAR_TOLERANCE * s * s * s)) {
    out.setZero();
    return;
  }
  if (lockX) out.set(0, 0, 0, 0, out.m11, out.m12, 0, out.m21, out.m22);
  if (lockY) out.set(out.m00, 0, out.m02, 0, 0, 0, out.m20, 0, out.m22);
  if (lockZ) out.set(out.m00, out.m01, 0, out.m10, out.m11, 0, 0, 0, 0);
}

function setVec3(column: Float64Array, row: number, x: number, y: number, z: number): void {
  column[row * 3] = x;
  column[row * 3 + 1] = y;
  column[row * 3 + 2] = z;
}

function setQuat(
  column: Float64Array,
  row: number,
  x: number,
  y: number,
  z: number,
  w: number,
): void {
  column[row * 4] = x;
  column[row * 4 + 1] = y;
  column[row * 4 + 2] = z;
  column[row * 4 + 3] = w;
}

/** Rotates (x, y, z) by the quaternion in `orientation[row]`. */
function rotate(
  orientation: Float64Array,
  row: number,
  x: number,
  y: number,
  z: number,
  out: Vector3,
): void {
  const qx = orientation[row * 4]!;
  const qy = orientation[row * 4 + 1]!;
  const qz = orientation[row * 4 + 2]!;
  const qw = orientation[row * 4 + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out.set(
    x + qw * tx + qy * tz - qz * ty,
    y + qw * ty + qz * tx - qx * tz,
    z + qw * tz + qx * ty - qy * tx,
  );
}

/**
 * `out[row] = R · S[row] · Rᵀ` for packed symmetric `S`, with R from the
 * body's quaternion. Shared by single-body updates and the batch kernel.
 */
export function rotateSymmetric(
  orientation: Float64Array,
  local: Float64Array,
  out: Float64Array,
  row: number,
): void {
  const qx = orientation[row * 4]!;
  const qy = orientation[row * 4 + 1]!;
  const qz = orientation[row * 4 + 2]!;
  const qw = orientation[row * 4 + 3]!;
  const x2 = qx + qx;
  const y2 = qy + qy;
  const z2 = qz + qz;
  const xx = qx * x2;
  const xy = qx * y2;
  const xz = qx * z2;
  const yy = qy * y2;
  const yz = qy * z2;
  const zz = qz * z2;
  const wx = qw * x2;
  const wy = qw * y2;
  const wz = qw * z2;
  const r00 = 1 - (yy + zz);
  const r01 = xy - wz;
  const r02 = xz + wy;
  const r10 = xy + wz;
  const r11 = 1 - (xx + zz);
  const r12 = yz - wx;
  const r20 = xz - wy;
  const r21 = yz + wx;
  const r22 = 1 - (xx + yy);
  const k = row * 6;
  const s00 = local[k]!;
  const s11 = local[k + 1]!;
  const s22 = local[k + 2]!;
  const s01 = local[k + 3]!;
  const s02 = local[k + 4]!;
  const s12 = local[k + 5]!;
  // M = R·S
  const m00 = r00 * s00 + r01 * s01 + r02 * s02;
  const m01 = r00 * s01 + r01 * s11 + r02 * s12;
  const m02 = r00 * s02 + r01 * s12 + r02 * s22;
  const m10 = r10 * s00 + r11 * s01 + r12 * s02;
  const m11 = r10 * s01 + r11 * s11 + r12 * s12;
  const m12 = r10 * s02 + r11 * s12 + r12 * s22;
  const m20 = r20 * s00 + r21 * s01 + r22 * s02;
  const m21 = r20 * s01 + r21 * s11 + r22 * s12;
  const m22 = r20 * s02 + r21 * s12 + r22 * s22;
  // M·Rᵀ, symmetric result.
  out[k] = m00 * r00 + m01 * r01 + m02 * r02;
  out[k + 1] = m10 * r10 + m11 * r11 + m12 * r12;
  out[k + 2] = m20 * r20 + m21 * r21 + m22 * r22;
  out[k + 3] = m00 * r10 + m01 * r11 + m02 * r12;
  out[k + 4] = m00 * r20 + m01 * r21 + m02 * r22;
  out[k + 5] = m10 * r20 + m11 * r21 + m12 * r22;
}
