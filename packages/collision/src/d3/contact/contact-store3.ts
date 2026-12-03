import type { ContactStoreState } from "../../shared/contact/contact-manager.js";
import { type Entity, HandleTable, SparseSet, ValidationError } from "@ningy/physics-core";
import { type SoaColumns, SoaStore } from "@ningy/physics-memory";
import { MAX_MANIFOLD_POINTS, type ManifoldBuilder3 } from "../narrowphase/manifold-builder3.js";

import {
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type ContactId,
} from "../../shared/contact/contact-flags.js";

/**
 * Persistent contact of one collider pair. Per-point arrays hold
 * {@link MAX_MANIFOLD_POINTS} slots; `pointCount` of them are valid. Witness
 * points are in world space at the time of the last narrow phase; impulses
 * are accumulated by the solver and reused for warm starting. Friction acts
 * on the whole patch (see the constraints package) and is kept as one
 * world-space impulse vector plus a twist impulse about the normal, so warm
 * starting does not depend on the tangent basis or on point matching.
 */
export const CONTACT_SCHEMA3 = {
  colliderA: "f64",
  colliderB: "f64",
  pairKey: "f64",
  flags: "u8",
  pointCount: "u8",
  normal: { type: "f64", components: 3 },
  friction: "f64",
  restitution: "f64",
  pointA: { type: "f64", components: 3 * MAX_MANIFOLD_POINTS },
  pointB: { type: "f64", components: 3 * MAX_MANIFOLD_POINTS },
  separation: { type: "f64", components: MAX_MANIFOLD_POINTS },
  normalImpulse: { type: "f64", components: MAX_MANIFOLD_POINTS },
  frictionImpulse: { type: "f64", components: 3 },
  twistImpulse: "f64",
  featureId: { type: "u32", components: MAX_MANIFOLD_POINTS },
} as const;

export type ContactColumns3 = SoaColumns<typeof CONTACT_SCHEMA3>;

/** Dense contact table keyed by generational contact ids. */
export class ContactStore3 {
  private readonly ids = new HandleTable<"contact">(256);
  private readonly rows = new SparseSet(256);
  private readonly store = new SoaStore(CONTACT_SCHEMA3, { initialCapacity: 256 });

  get columns(): ContactColumns3 {
    return this.store.columns;
  }

  get size(): number {
    return this.rows.size;
  }

  idAt(row: number): ContactId {
    return this.rows.keyAt(row) as ContactId;
  }

  rowOf(id: ContactId): number {
    return this.rows.rowOf(id);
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

  isTouching(row: number): boolean {
    return (this.store.columns.flags[row]! & CONTACT_TOUCHING) !== 0;
  }

  /**
   * Replaces the manifold of `row` with `builder`'s points and carries
   * accumulated impulses over for warm starting. A new point first matches
   * an old point with the same feature id; failing that, the nearest unused
   * old point within `matchDistance` (feature ids of clipped points can
   * change while the contact geometry barely moves, e.g. for aligned boxes).
   * Unmatched points start from zero.
   */
  updateManifold(row: number, builder: ManifoldBuilder3, matchDistance: number): void {
    const c = this.store.columns;
    const oldCount = c.pointCount[row]!;
    const base = row * MAX_MANIFOLD_POINTS;
    for (let k = 0; k < oldCount; k++) {
      OLD_ID[k] = c.featureId[base + k]!;
      OLD_USED[k] = 0;
      for (let a = 0; a < 3; a++) OLD_POINT[3 * k + a] = c.pointB[3 * (base + k) + a]!;
      OLD_NORMAL[k] = c.normalImpulse[base + k]!;
    }
    const count = builder.count;
    builder.normal.toArray(c.normal, row * 3);
    for (let k = 0; k < count; k++) {
      for (let a = 0; a < 3; a++) {
        c.pointA[3 * base + 3 * k + a] = builder.pointA[3 * k + a]!;
        c.pointB[3 * base + 3 * k + a] = builder.pointB[3 * k + a]!;
      }
      c.separation[base + k] = builder.separation[k]!;
      const id = builder.id[k]!;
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
          const dx = OLD_POINT[3 * j]! - builder.pointB[3 * k]!;
          const dy = OLD_POINT[3 * j + 1]! - builder.pointB[3 * k + 1]!;
          const dz = OLD_POINT[3 * j + 2]! - builder.pointB[3 * k + 2]!;
          const d = dx * dx + dy * dy + dz * dz;
          if (d <= best) {
            best = d;
            match = j;
          }
        }
      }
      if (match >= 0) OLD_USED[match] = 1;
      c.normalImpulse[base + k] = match >= 0 ? OLD_NORMAL[match]! : 0;
    }
    c.pointCount[row] = count;
    if (count === 0) {
      // A separated patch must not warm-start friction when it touches again.
      c.frictionImpulse.fill(0, row * 3, row * 3 + 3);
      c.twistImpulse[row] = 0;
    }
  }

  clear(): void {
    for (let row = this.rows.size - 1; row >= 0; row--) this.destroy(this.idAt(row));
  }
}

/** Previous-manifold scratch for impulse matching. */
const OLD_ID = new Uint32Array(MAX_MANIFOLD_POINTS);
const OLD_USED = new Uint8Array(MAX_MANIFOLD_POINTS);
const OLD_POINT = new Float64Array(3 * MAX_MANIFOLD_POINTS);
const OLD_NORMAL = new Float64Array(MAX_MANIFOLD_POINTS);
