import type { Entity } from "@ningy/physics-core";
import { EntityRows, type SoaColumns, SoaStore } from "@ningy/physics-memory";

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
 * Definition and accumulated-impulse columns of 3D joints, one SoA table for
 * every type (joints are few and heterogeneous). Each body carries a joint
 * frame: an anchor and a rotation whose x axis is the hinge / slider axis
 * and whose y axis is the zero-angle reference. The frames coincide when the
 * joint is at rest.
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
} as const;

export type JointColumns3 = SoaColumns<typeof JOINT_SCHEMA3>;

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
