import { ValidationError } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import {
  Matrix3,
  Quaternion,
  Vector3,
  type QuaternionLike,
  type Vector3Like,
} from "@ningy/physics-math";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import { DEFAULT_LAYER, DEFAULT_MASK } from "../../shared/filter/collision-filter.js";
import type { Shape3 } from "../shape/shapes3.js";

export const COLLIDER_SENSOR = 1;

/**
 * Column layout of 3D colliders. `localPosition` / `localOrientation` place
 * the shape in its body's origin frame; `position` / `orientation` / `aabb`
 * are the derived world pose and tight bounds.
 */
export const COLLIDER_SCHEMA3 = {
  body: "f64",
  bodyRow: "i32",
  localPosition: { type: "f64", components: 3 },
  localOrientation: { type: "f64", components: 4 },
  position: { type: "f64", components: 3 },
  orientation: { type: "f64", components: 4 },
  aabb: { type: "f64", components: 6 },
  density: "f64",
  friction: "f64",
  restitution: "f64",
  layer: "u32",
  mask: "u32",
  group: "i32",
  flags: "u8",
  proxy: "i32",
} as const;

export type ColliderColumns3 = SoaColumns<typeof COLLIDER_SCHEMA3>;

export interface ColliderInit3 {
  readonly body: Entity;
  readonly shape: Shape3;
  readonly localPosition?: Vector3Like;
  readonly localOrientation?: QuaternionLike;
  readonly density: number;
  readonly friction: number;
  readonly restitution: number;
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
  readonly isSensor?: boolean;
}

/** Body pose columns the collider pose kernel reads (see `RigidBodyStore3`). */
export interface BodyPoses3 {
  readonly position: Float64Array;
  readonly orientation: Float64Array;
  readonly localCenter: Float64Array;
}

/**
 * Sole owner of collider state: SoA columns plus a parallel array of shared
 * shape flyweights, both swap-removed together. Satisfies the ECS storage
 * contract structurally. `onRemove` runs before a row disappears so the
 * owner can release broad-phase proxies and contacts, whichever path
 * (physics API or ECS despawn) removed the collider.
 */
export class ColliderStore3 {
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof COLLIDER_SCHEMA3>;
  private readonly shapeList: Shape3[] = [];

  constructor(initialCapacity = 256) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(COLLIDER_SCHEMA3, { initialCapacity });
  }

  get columns(): ColliderColumns3 {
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

  shape(row: number): Shape3 {
    return this.shapeList[row]!;
  }

  insert(entity: Entity, init: ColliderInit3, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    this.shapeList.push(init.shape);
    const c = this.store.columns;
    c.body[row] = init.body;
    c.bodyRow[row] = -1;
    const p = init.localPosition;
    if (p !== undefined) {
      c.localPosition[row * 3] = p.x;
      c.localPosition[row * 3 + 1] = p.y;
      c.localPosition[row * 3 + 2] = p.z;
    }
    const q = init.localOrientation ?? IDENTITY;
    c.localOrientation[row * 4] = q.x;
    c.localOrientation[row * 4 + 1] = q.y;
    c.localOrientation[row * 4 + 2] = q.z;
    c.localOrientation[row * 4 + 3] = q.w;
    c.orientation[row * 4 + 3] = 1;
    c.density[row] = init.density;
    c.friction[row] = init.friction;
    c.restitution[row] = init.restitution;
    c.layer[row] = init.layer ?? DEFAULT_LAYER;
    c.mask[row] = init.mask ?? DEFAULT_MASK;
    c.group[row] = init.group ?? 0;
    c.flags[row] = init.isSensor === true ? COLLIDER_SENSOR : 0;
    c.proxy[row] = -1;
  }

  /** Copies the colliders (memento). */
  saveState(): KeyedStoreState & { readonly shapes: readonly Shape3[] } {
    return {
      rows: this.rows.saveState(),
      store: this.store.saveState(),
      shapes: [...this.shapeList],
    };
  }

  /**
   * Replaces all colliders with `state` from {@link saveState}, without calling
   * `onRemove`. Versions advance so caches keyed on them refresh.
   */
  loadState(state: KeyedStoreState & { readonly shapes: readonly Shape3[] }): void {
    if (
      state.rows.entities.length !== state.store.size ||
      state.shapes.length !== state.store.size
    ) {
      throw new ValidationError("colliders", "entity and row counts differ");
    }
    this.store.loadState(state.store);
    this.rows.loadState(state.rows);
    this.shapeList.length = 0;
    for (const item of state.shapes) this.shapeList.push(item);
  }

  remove(entity: Entity): boolean {
    const row = this.rows.rowOf(entity);
    if (row < 0) return false;
    this.onRemove?.(row, entity);
    this.rows.remove(entity);
    const last = this.store.swapRemove(row);
    this.shapeList[row] = this.shapeList[last]!;
    this.shapeList.pop();
    return true;
  }

  isSensor(row: number): boolean {
    return (this.store.columns.flags[row]! & COLLIDER_SENSOR) !== 0;
  }

  /**
   * Recomputes the world pose and tight AABB of collider `row` from its
   * body's pose. Body origin = centre − R·localCenter; collider position =
   * origin + R·localPosition; orientation = q_body · q_local.
   */
  updatePose(row: number, bodies: BodyPoses3): void {
    const c = this.store.columns;
    const b = c.bodyRow[row]!;
    const bq = BODY_Q.fromArray(bodies.orientation, b * 4);
    const origin = SCRATCH_A.fromArray(bodies.localCenter, b * 3).applyQuaternion(bq);
    origin.set(
      bodies.position[b * 3]! - origin.x,
      bodies.position[b * 3 + 1]! - origin.y,
      bodies.position[b * 3 + 2]! - origin.z,
    );
    const offset = SCRATCH_B.fromArray(c.localPosition, row * 3)
      .applyQuaternion(bq)
      .add(origin);
    offset.toArray(c.position, row * 3);
    const q = LOCAL_Q.fromArray(c.localOrientation, row * 4)
      .premultiply(bq)
      .normalize();
    q.toArray(c.orientation, row * 4);
    this.shapeList[row]!.computeAabb(offset, ROTATION.setFromQuaternion(q), c.aabb, row * 6);
  }

  dispose(): void {
    this.store.dispose();
  }
}

const IDENTITY: QuaternionLike = Object.freeze({ x: 0, y: 0, z: 0, w: 1 });
const BODY_Q = new Quaternion();
const LOCAL_Q = new Quaternion();
const SCRATCH_A = new Vector3();
const SCRATCH_B = new Vector3();
const ROTATION = new Matrix3();
