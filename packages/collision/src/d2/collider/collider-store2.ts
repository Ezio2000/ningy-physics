import { ValidationError, StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import { EntityRows, type SoaColumns, SoaStore, type KeyedStoreState } from "@ningy/physics-memory";
import { DEFAULT_LAYER, DEFAULT_MASK } from "../../shared/filter/collision-filter.js";
import { COLLIDER_SENSOR } from "../../d3/collider/collider-store3.js";
import type { Shape2 } from "../shape/shapes2.js";

/**
 * Column layout of 2D colliders: placement in the body origin frame
 * (`localPosition`, `localRotation` as cos/sin), derived world pose and
 * tight bounds (`aabb`, 6 floats with z = 0, as the shared broad phase expects).
 */
export const COLLIDER_SCHEMA2 = {
  body: "f64",
  bodyRow: "i32",
  localPosition: { type: "f64", components: 2 },
  localRotation: { type: "f64", components: 2 },
  position: { type: "f64", components: 2 },
  rotation: { type: "f64", components: 2 },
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

export type ColliderColumns2 = SoaColumns<typeof COLLIDER_SCHEMA2>;

export interface ColliderInit2 {
  readonly body: Entity;
  readonly shape: Shape2;
  readonly localPosition?: { readonly x: number; readonly y: number };
  /** Local rotation in radians. */
  readonly localAngle?: number;
  readonly density: number;
  readonly friction: number;
  readonly restitution: number;
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
  readonly isSensor?: boolean;
}

/** Body pose columns the 2D collider pose update reads (see `RigidBodyStore2`). */
export interface BodyPoses2 {
  readonly position: Float64Array;
  readonly rotation: Float64Array;
  readonly localCenter: Float64Array;
}

/** Sole owner of 2D collider state; the planar counterpart of `ColliderStore3`. */
export class ColliderStore2 {
  onRemove: ((row: number, entity: Entity) => void) | undefined;
  private readonly rows: EntityRows;
  private readonly store: SoaStore<typeof COLLIDER_SCHEMA2>;
  private readonly shapeList: Shape2[] = [];

  constructor(initialCapacity = 256) {
    this.rows = new EntityRows(initialCapacity);
    this.store = new SoaStore(COLLIDER_SCHEMA2, { initialCapacity });
  }

  get columns(): ColliderColumns2 {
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

  shape(row: number): Shape2 {
    return this.shapeList[row]!;
  }

  insert(entity: Entity, init: ColliderInit2, tick: number): void {
    this.rows.insert(entity, tick);
    const row = this.store.push();
    this.shapeList.push(init.shape);
    const c = this.store.columns;
    c.body[row] = init.body;
    c.bodyRow[row] = -1;
    if (init.localPosition !== undefined) {
      c.localPosition[row * 2] = init.localPosition.x;
      c.localPosition[row * 2 + 1] = init.localPosition.y;
    }
    const angle = init.localAngle ?? 0;
    c.localRotation[row * 2] = StrictMath.cos(angle);
    c.localRotation[row * 2 + 1] = StrictMath.sin(angle);
    c.rotation[row * 2] = 1;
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
  saveState(): KeyedStoreState & { readonly shapes: readonly Shape2[] } {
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
  loadState(state: KeyedStoreState & { readonly shapes: readonly Shape2[] }): void {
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

  /** Recomputes world pose and tight AABB from the body pose (origin = centre − R·localCenter). */
  updatePose(row: number, bodies: BodyPoses2): void {
    const c = this.store.columns;
    const b = c.bodyRow[row]!;
    const bc = bodies.rotation[b * 2]!;
    const bs = bodies.rotation[b * 2 + 1]!;
    const lcx = bodies.localCenter[b * 2]!;
    const lcy = bodies.localCenter[b * 2 + 1]!;
    const ox = bodies.position[b * 2]! - (bc * lcx - bs * lcy);
    const oy = bodies.position[b * 2 + 1]! - (bs * lcx + bc * lcy);
    const lx = c.localPosition[row * 2]!;
    const ly = c.localPosition[row * 2 + 1]!;
    const px = ox + bc * lx - bs * ly;
    const py = oy + bs * lx + bc * ly;
    const qc = c.localRotation[row * 2]!;
    const qs = c.localRotation[row * 2 + 1]!;
    const cos = bc * qc - bs * qs;
    const sin = bs * qc + bc * qs;
    c.position[row * 2] = px;
    c.position[row * 2 + 1] = py;
    c.rotation[row * 2] = cos;
    c.rotation[row * 2 + 1] = sin;
    this.shapeList[row]!.computeAabb(px, py, cos, sin, c.aabb, row * 6);
  }

  dispose(): void {
    this.store.dispose();
  }
}
