import { ValidationError, StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import type { MassProperties2 } from "@ningy/physics-geometry";
import { Vector2, type Vector2Like } from "@ningy/physics-math";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import {
  BODY_ALLOW_SLEEP,
  BODY_AWAKE,
  BODY_DYNAMIC,
  LOCK_ROTATION_Z,
} from "../../shared/body-type.js";

/**
 * Column layout of 2D rigid bodies. Positions are centres of mass; the
 * body origin (the collider frame) is `position − R·localCenter`. Rotations
 * are stored as `(cos θ, sin θ)` so composing and applying them needs no
 * trigonometry. `inertia` is about the centre of mass.
 */
export const RIGID_BODY_SCHEMA2 = {
  position: { type: "f64", components: 2 },
  rotation: { type: "f64", components: 2 },
  linearVelocity: { type: "f64", components: 2 },
  angularVelocity: "f64",
  force: { type: "f64", components: 2 },
  torque: "f64",
  localCenter: { type: "f64", components: 2 },
  mass: "f64",
  inverseMass: "f64",
  inertia: "f64",
  inverseInertia: "f64",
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

export type RigidBodyColumns2 = SoaColumns<typeof RIGID_BODY_SCHEMA2>;

export interface RigidBodyInit2 {
  readonly type: number;
  /** Body origin in world space. */
  readonly position?: Vector2Like;
  /** Rotation angle in radians. */
  readonly angle?: number;
  readonly linearVelocity?: Vector2Like;
  readonly angularVelocity?: number;
  readonly linearDamping?: number;
  readonly angularDamping?: number;
  readonly gravityFactor?: number;
  readonly maxLinearSpeed?: number;
  readonly maxAngularSpeed?: number;
  readonly allowSleep?: boolean;
  /** `LOCK_ROTATION_Z` freezes rotation (fixed-rotation body). */
  readonly locks?: number;
}

/**
 * Sole owner of 2D rigid body state, keyed by entity; the planar
 * counterpart of `RigidBodyStore3` with the same contracts: static and
 * kinematic bodies have zero inverse mass and inertia, rotations are unit
 * `(cos, sin)` pairs, and `onRemove` runs before a row disappears.
 */
export class RigidBodyStore2 {
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private massRevision = 0;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof RIGID_BODY_SCHEMA2>;

  constructor(initialCapacity = 256) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(RIGID_BODY_SCHEMA2, { initialCapacity });
  }

  get columns(): RigidBodyColumns2 {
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

  insert(entity: Entity, init: RigidBodyInit2, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    const c = this.store.columns;
    if (init.position !== undefined) {
      c.position[row * 2] = init.position.x;
      c.position[row * 2 + 1] = init.position.y;
    }
    const angle = init.angle ?? 0;
    c.rotation[row * 2] = StrictMath.cos(angle);
    c.rotation[row * 2 + 1] = StrictMath.sin(angle);
    if (init.linearVelocity !== undefined) {
      c.linearVelocity[row * 2] = init.linearVelocity.x;
      c.linearVelocity[row * 2 + 1] = init.linearVelocity.y;
    }
    c.angularVelocity[row] = init.angularVelocity ?? 0;
    c.type[row] = init.type;
    c.linearDamping[row] = init.linearDamping ?? 0;
    c.angularDamping[row] = init.angularDamping ?? 0;
    c.gravityFactor[row] = init.gravityFactor ?? 1;
    c.maxLinearSpeed[row] = init.maxLinearSpeed ?? Infinity;
    c.maxAngularSpeed[row] = init.maxAngularSpeed ?? Infinity;
    c.locks[row] = init.locks ?? 0;
    c.flags[row] = BODY_AWAKE | (init.allowSleep === false ? 0 : BODY_ALLOW_SLEEP);
    // Until colliders provide mass, dynamic bodies follow the massless rule of setMassProperties.
    this.applyMass(row, init.type === BODY_DYNAMIC ? 1 : 0, 0, 0, 0);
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

  setAwake(row: number, isAwake: boolean): void {
    const c = this.store.columns;
    if (isAwake) {
      c.flags[row] = c.flags[row]! | BODY_AWAKE;
      c.sleepTime[row] = 0;
    } else {
      c.flags[row] = c.flags[row]! & ~BODY_AWAKE;
      c.linearVelocity.fill(0, row * 2, row * 2 + 2);
      c.angularVelocity[row] = 0;
      c.force.fill(0, row * 2, row * 2 + 2);
      c.torque[row] = 0;
    }
  }

  getAngle(row: number): number {
    const r = this.store.columns.rotation;
    return StrictMath.atan2(r[row * 2 + 1]!, r[row * 2]!);
  }

  /** Body origin in world space. */
  getOrigin(row: number, out: Vector2): Vector2 {
    const c = this.store.columns;
    const cos = c.rotation[row * 2]!;
    const sin = c.rotation[row * 2 + 1]!;
    const lx = c.localCenter[row * 2]!;
    const ly = c.localCenter[row * 2 + 1]!;
    return out.set(
      c.position[row * 2]! - (cos * lx - sin * ly),
      c.position[row * 2 + 1]! - (sin * lx + cos * ly),
    );
  }

  /** Moves the body so its origin is at `origin`, keeping its rotation. */
  setOrigin(row: number, origin: Vector2Like): void {
    const c = this.store.columns;
    const cos = c.rotation[row * 2]!;
    const sin = c.rotation[row * 2 + 1]!;
    const lx = c.localCenter[row * 2]!;
    const ly = c.localCenter[row * 2 + 1]!;
    c.position[row * 2] = origin.x + cos * lx - sin * ly;
    c.position[row * 2 + 1] = origin.y + sin * lx + cos * ly;
  }

  /** Rotates the body about its origin to `angle` radians. */
  setAngle(row: number, angle: number): void {
    const origin = this.getOrigin(row, ORIGIN);
    const c = this.store.columns;
    c.rotation[row * 2] = StrictMath.cos(angle);
    c.rotation[row * 2 + 1] = StrictMath.sin(angle);
    this.setOrigin(row, origin);
  }

  /**
   * Installs mass properties computed from the body's colliders (centroid
   * and inertia about it, body frame). The origin stays fixed. Dynamic
   * bodies without mass get unit mass and no rotation.
   */
  setMassProperties(row: number, properties: MassProperties2): void {
    this.massRevision++;
    const c = this.store.columns;
    const isDynamic = c.type[row] === BODY_DYNAMIC;
    const origin = this.getOrigin(row, ORIGIN);
    const mass = isDynamic ? (properties.mass > 0 ? properties.mass : 1) : 0;
    const inertia = isDynamic && properties.mass > 0 ? properties.inertia : 0;
    this.applyMass(row, mass, inertia, properties.center.x, properties.center.y);
    this.setOrigin(row, origin);
  }

  setLocks(row: number, locks: number, properties: MassProperties2): void {
    this.store.columns.locks[row] = locks;
    this.setMassProperties(row, properties);
  }

  applyForce(row: number, force: Vector2Like, point?: Vector2Like): void {
    const c = this.store.columns;
    c.force[row * 2] = c.force[row * 2]! + force.x;
    c.force[row * 2 + 1] = c.force[row * 2 + 1]! + force.y;
    if (point === undefined) return;
    const rx = point.x - c.position[row * 2]!;
    const ry = point.y - c.position[row * 2 + 1]!;
    c.torque[row] = c.torque[row]! + rx * force.y - ry * force.x;
  }

  applyTorque(row: number, torque: number): void {
    const c = this.store.columns;
    c.torque[row] = c.torque[row]! + torque;
  }

  applyImpulse(row: number, impulse: Vector2Like, point?: Vector2Like): void {
    const c = this.store.columns;
    const inverseMass = c.inverseMass[row]!;
    c.linearVelocity[row * 2] = c.linearVelocity[row * 2]! + inverseMass * impulse.x;
    c.linearVelocity[row * 2 + 1] = c.linearVelocity[row * 2 + 1]! + inverseMass * impulse.y;
    if (point === undefined) return;
    const rx = point.x - c.position[row * 2]!;
    const ry = point.y - c.position[row * 2 + 1]!;
    this.applyAngularImpulse(row, rx * impulse.y - ry * impulse.x);
  }

  applyAngularImpulse(row: number, impulse: number): void {
    const c = this.store.columns;
    c.angularVelocity[row] = c.angularVelocity[row]! + c.inverseInertia[row]! * impulse;
  }

  dispose(): void {
    this.store.dispose();
  }

  private applyMass(row: number, mass: number, inertia: number, cx: number, cy: number): void {
    const c = this.store.columns;
    c.mass[row] = mass;
    c.inverseMass[row] = mass > 0 ? 1 / mass : 0;
    const isRotationLocked = (c.locks[row]! & LOCK_ROTATION_Z) !== 0;
    c.inertia[row] = isRotationLocked ? 0 : inertia;
    c.inverseInertia[row] = !isRotationLocked && inertia > 0 ? 1 / inertia : 0;
    c.localCenter[row * 2] = cx;
    c.localCenter[row * 2 + 1] = cy;
  }
}

/** Module-private temporary; never escapes a method call. */
const ORIGIN = new Vector2();
