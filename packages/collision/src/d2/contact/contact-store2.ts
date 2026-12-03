import type { ContactStoreState } from "../../shared/contact/contact-manager.js";
import {
  type Entity,
  HandleTable,
  SparseSet,
  ValidationError,
  StrictMath,
} from "@ningy/physics-core";
import { type SoaColumns, SoaStore } from "@ningy/physics-memory";
import { CONTACT_SENSOR, type ContactId } from "../../shared/contact/contact-flags.js";
import { MAX_MANIFOLD_POINTS2, type ManifoldBuilder2 } from "../narrowphase/manifold-builder2.js";

const P = MAX_MANIFOLD_POINTS2;

/**
 * Persistent 2D contact of one collider pair. Friction is solved per point
 * in 2D (the tangent is unique), so tangent impulses are stored per point.
 */
export const CONTACT_SCHEMA2 = {
  colliderA: "f64",
  colliderB: "f64",
  pairKey: "f64",
  flags: "u8",
  pointCount: "u8",
  normal: { type: "f64", components: 2 },
  friction: "f64",
  restitution: "f64",
  pointA: { type: "f64", components: 2 * P },
  pointB: { type: "f64", components: 2 * P },
  separation: { type: "f64", components: P },
  normalImpulse: { type: "f64", components: P },
  tangentImpulse: { type: "f64", components: P },
  featureId: { type: "u32", components: P },
} as const;

export type ContactColumns2 = SoaColumns<typeof CONTACT_SCHEMA2>;

/** Dense 2D contact table keyed by generational contact ids. */
export class ContactStore2 {
  private readonly ids = new HandleTable<"contact">(256);
  private readonly rows = new SparseSet(256);
  private readonly store = new SoaStore(CONTACT_SCHEMA2, { initialCapacity: 256 });

  get columns(): ContactColumns2 {
    return this.store.columns;
  }

  get size(): number {
    return this.rows.size;
  }

  idAt(row: number): ContactId {
    return this.rows.keyAt(row) as ContactId;
  }

  create(colliderA: Entity, colliderB: Entity, pairKey: number, isSensor: boolean): ContactId {
    const id = this.ids.allocate();
    this.rows.insert(id);
    const row = this.store.push();
    const c = this.store.columns;
    c.colliderA[row] = colliderA;
    c.colliderB[row] = colliderB;
    c.pairKey[row] = pairKey;
    c.flags[row] = isSensor ? CONTACT_SENSOR : 0;
    return id;
  }

  destroy(id: ContactId): void {
    const row = this.rows.remove(id);
    this.store.swapRemove(row);
    this.ids.release(id);
  }

  /**
   * Replaces the manifold and carries impulses over: by feature id, else
   * from the nearest unused old point within `matchDistance`.
   */
  /** Copies ids, rows and manifolds (memento). */
  saveState(): ContactStoreState {
    return {
      ids: this.ids.saveState(),
      rows: this.rows.saveState(),
      store: this.store.saveState(),
    };
  }

  /** Replaces all contacts with `state` from {@link saveState}; contact ids are preserved. */
  loadState(state: ContactStoreState): void {
    if (state.rows.length !== state.store.size) {
      throw new ValidationError("contacts", "id and row counts differ");
    }
    this.ids.loadState(state.ids);
    for (const id of state.rows) {
      if (!this.ids.isAlive(id))
        throw new ValidationError("contacts", "row of a released contact id");
    }
    this.rows.loadState(state.rows);
    this.store.loadState(state.store);
  }

  updateManifold(row: number, builder: ManifoldBuilder2, matchDistance: number): void {
    const c = this.store.columns;
    const oldCount = c.pointCount[row]!;
    const base = row * P;
    for (let k = 0; k < oldCount; k++) {
      OLD_ID[k] = c.featureId[base + k]!;
      OLD_USED[k] = 0;
      OLD_POINT[2 * k] = c.pointB[2 * (base + k)]!;
      OLD_POINT[2 * k + 1] = c.pointB[2 * (base + k) + 1]!;
      OLD_NORMAL[k] = c.normalImpulse[base + k]!;
      OLD_TANGENT[k] = c.tangentImpulse[base + k]!;
    }
    builder.normal.toArray(c.normal, row * 2);
    for (let k = 0; k < builder.count; k++) {
      const id = builder.id[k]!;
      const bx = builder.pointB[2 * k]!;
      const by = builder.pointB[2 * k + 1]!;
      c.pointA[2 * (base + k)] = builder.pointA[2 * k]!;
      c.pointA[2 * (base + k) + 1] = builder.pointA[2 * k + 1]!;
      c.pointB[2 * (base + k)] = bx;
      c.pointB[2 * (base + k) + 1] = by;
      c.separation[base + k] = builder.separation[k]!;
      c.featureId[base + k] = id;
      let match = -1;
      for (let j = 0; j < oldCount; j++) {
        if (OLD_ID[j] === id && OLD_USED[j] === 0) {
          match = j;
          break;
        }
      }
      if (match < 0) {
        let best = matchDistance * matchDistance;
        for (let j = 0; j < oldCount; j++) {
          if (OLD_USED[j] !== 0) continue;
          const d =
            StrictMath.powInt(OLD_POINT[2 * j]! - bx, 2) +
            StrictMath.powInt(OLD_POINT[2 * j + 1]! - by, 2);
          if (d <= best) {
            best = d;
            match = j;
          }
        }
      }
      if (match >= 0) OLD_USED[match] = 1;
      c.normalImpulse[base + k] = match >= 0 ? OLD_NORMAL[match]! : 0;
      c.tangentImpulse[base + k] = match >= 0 ? OLD_TANGENT[match]! : 0;
    }
    c.pointCount[row] = builder.count;
  }

  clear(): void {
    for (let row = this.rows.size - 1; row >= 0; row--) this.destroy(this.idAt(row));
  }
}

/** Previous-manifold scratch for impulse matching. */
const OLD_ID = new Uint32Array(P);
const OLD_USED = new Uint8Array(P);
const OLD_POINT = new Float64Array(2 * P);
const OLD_NORMAL = new Float64Array(P);
const OLD_TANGENT = new Float64Array(P);
