import {
  type Entity,
  type HandleTableState,
  ValidationError,
  handleIndex,
  unorderedPairKey,
} from "@ningy/physics-core";
import type { SoaStoreState } from "@ningy/physics-memory";
import type { BroadPhase } from "../broadphase/broad-phase.js";
import { type CombineMode, combineMaterialValues } from "../material/material.js";
import type { NarrowPhaseSettings } from "../narrowphase/contact-dispatcher.js";
import { CONTACT_SENSOR, CONTACT_TOUCHING, type ContactId } from "./contact-flags.js";

/** Begin or end of touching (or sensor overlap) between two colliders. */
export interface ContactEvent {
  readonly colliderA: Entity;
  readonly colliderB: Entity;
  readonly isSensor: boolean;
}

/** Inputs of one narrow-phase pass. */
export interface CollideOptions extends NarrowPhaseSettings {
  /** Distance within which a new manifold point inherits an old point's impulses. */
  readonly contactMatchDistance: number;
  readonly frictionCombine: CombineMode;
  readonly restitutionCombine: CombineMode;
  /**
   * False when neither collider's body can move this step (both asleep or
   * static); such contacts keep their manifold untouched.
   */
  isActive(colliderRowA: number, colliderRowB: number): boolean;
}

/** Collider data the contact lifecycle needs; satisfied by both collider stores. */
export interface ContactColliders {
  rowOf(entity: Entity): number;
  isSensor(row: number): boolean;
  readonly columns: {
    readonly proxy: Int32Array;
    readonly friction: Float64Array;
    readonly restitution: Float64Array;
  };
}

/** The part of a manifold the lifecycle inspects. */
export interface ManifoldPoints {
  readonly count: number;
  readonly separation: Float64Array;
}

/** Persistent contact table of one dimension. */
/** Plain copy of a contact table: id allocation, id per row and manifold rows. */
export interface ContactStoreState {
  readonly ids: HandleTableState;
  readonly rows: Float64Array;
  readonly store: SoaStoreState;
}

/** Plain copy of a {@link ContactManager}. */
export interface ContactManagerState {
  readonly contacts: ContactStoreState;
  readonly beginEvents: readonly ContactEvent[];
  readonly endEvents: readonly ContactEvent[];
}

export interface ContactTable<TManifold> {
  readonly size: number;
  readonly columns: {
    readonly flags: Uint8Array;
    readonly colliderA: Float64Array;
    readonly colliderB: Float64Array;
    readonly pairKey: Float64Array;
    readonly friction: Float64Array;
    readonly restitution: Float64Array;
  };
  create(colliderA: Entity, colliderB: Entity, pairKey: number, isSensor: boolean): ContactId;
  destroy(id: ContactId): void;
  idAt(row: number): ContactId;
  updateManifold(row: number, manifold: TManifold, matchDistance: number): void;
  saveState(): ContactStoreState;
  loadState(state: ContactStoreState): void;
}

/** Computes the manifold of two collider rows into `out`. */
export type PairNarrowPhase<TManifold> = (
  colliderRowA: number,
  colliderRowB: number,
  settings: NarrowPhaseSettings,
  out: TManifold,
) => void;

/**
 * Contact lifecycle (Box2D scheme), shared by 2D and 3D: the broad phase
 * reports pairs whose fat bounds begin to overlap and a contact is created
 * for each accepted pair; the contact lives until the fat bounds separate.
 * The narrow phase refreshes manifolds of active contacts and records
 * begin/end touching events.
 *
 * Touching means a non-empty manifold, which includes speculative points
 * within the speculative distance; sensor overlap requires actual overlap.
 */
export class ContactManager<
  TTable extends ContactTable<TManifold>,
  TManifold extends ManifoldPoints,
> {
  readonly beginEvents: ContactEvent[] = [];
  readonly endEvents: ContactEvent[] = [];
  private readonly pairs = new Map<number, ContactId>();

  constructor(
    readonly contacts: TTable,
    private readonly colliders: ContactColliders,
    private readonly broadPhase: BroadPhase,
    private readonly narrowPhase: PairNarrowPhase<TManifold>,
    private readonly manifold: TManifold,
  ) {}

  get pairCount(): number {
    return this.pairs.size;
  }

  /** Copies contacts and the events of the last collide pass (memento). */
  saveState(): ContactManagerState {
    return {
      contacts: this.contacts.saveState(),
      beginEvents: [...this.beginEvents],
      endEvents: [...this.endEvents],
    };
  }

  /**
   * Replaces contacts and events with `state` from {@link saveState}. The
   * pair map is rebuilt from the contact rows (one contact per pair key).
   */
  loadState(state: ContactManagerState): void {
    this.contacts.loadState(state.contacts);
    this.pairs.clear();
    const c = this.contacts.columns;
    for (let row = 0; row < this.contacts.size; row++) {
      const key = c.pairKey[row]!;
      if (this.pairs.has(key)) throw new ValidationError("contacts", "two contacts share a pair");
      this.pairs.set(key, this.contacts.idAt(row));
    }
    this.beginEvents.length = 0;
    for (const item of state.beginEvents) this.beginEvents.push(item);
    this.endEvents.length = 0;
    for (const item of state.endEvents) this.endEvents.push(item);
  }

  /** Creates contacts for new broad-phase pairs accepted by `canCollide`. */
  findNewPairs(canCollide: (colliderRowA: number, colliderRowB: number) => boolean): void {
    const colliders = this.colliders;
    this.broadPhase.updatePairs((userA, userB) => {
      const a = (userA < userB ? userA : userB) as Entity;
      const b = (userA < userB ? userB : userA) as Entity;
      const key = unorderedPairKey(handleIndex(a), handleIndex(b));
      if (this.pairs.has(key)) return;
      const rowA = colliders.rowOf(a);
      const rowB = colliders.rowOf(b);
      if (!canCollide(rowA, rowB)) return;
      const isSensor = colliders.isSensor(rowA) || colliders.isSensor(rowB);
      this.pairs.set(key, this.contacts.create(a, b, key, isSensor));
    });
  }

  /**
   * Refreshes every contact: destroys those whose fat bounds no longer
   * overlap and recomputes manifolds of active ones. Clears and refills the
   * event lists. Iterates from the last row so swap-removal never skips one.
   */
  collide(options: CollideOptions): void {
    this.beginEvents.length = 0;
    this.endEvents.length = 0;
    const colliders = this.colliders;
    const cc = colliders.columns;
    const contacts = this.contacts;
    const manifold = this.manifold;
    for (let row = contacts.size - 1; row >= 0; row--) {
      const c = contacts.columns;
      const entityA = c.colliderA[row]! as Entity;
      const entityB = c.colliderB[row]! as Entity;
      const rowA = colliders.rowOf(entityA);
      const rowB = colliders.rowOf(entityB);
      if (!this.broadPhase.testOverlap(cc.proxy[rowA]!, cc.proxy[rowB]!)) {
        this.destroy(row);
        continue;
      }
      if (!options.isActive(rowA, rowB)) continue;
      this.narrowPhase(rowA, rowB, options, manifold);
      const flags = c.flags[row]!;
      const isSensor = (flags & CONTACT_SENSOR) !== 0;
      let isTouching: boolean;
      if (isSensor) {
        isTouching = false;
        for (let k = 0; k < manifold.count; k++) if (manifold.separation[k]! < 0) isTouching = true;
      } else {
        contacts.updateManifold(row, manifold, options.contactMatchDistance);
        c.friction[row] = combineMaterialValues(
          cc.friction[rowA]!,
          cc.friction[rowB]!,
          options.frictionCombine,
        );
        c.restitution[row] = combineMaterialValues(
          cc.restitution[rowA]!,
          cc.restitution[rowB]!,
          options.restitutionCombine,
        );
        isTouching = manifold.count > 0;
      }
      const wasTouching = (flags & CONTACT_TOUCHING) !== 0;
      if (isTouching !== wasTouching) {
        c.flags[row] = isTouching ? flags | CONTACT_TOUCHING : flags & ~CONTACT_TOUCHING;
        (isTouching ? this.beginEvents : this.endEvents).push({
          colliderA: entityA,
          colliderB: entityB,
          isSensor,
        });
      }
    }
  }

  /** Destroys every contact of `collider`, reporting an end event for touching ones. */
  removeContactsOf(collider: Entity): void {
    const c = this.contacts.columns;
    for (let row = this.contacts.size - 1; row >= 0; row--) {
      if (c.colliderA[row] === collider || c.colliderB[row] === collider) this.destroy(row);
    }
  }

  /**
   * Destroys every contact whose collider pair satisfies `predicate`
   * (e.g. pairs a new joint excludes from collision), reporting end events.
   */
  removeContactsWhere(predicate: (colliderA: Entity, colliderB: Entity) => boolean): void {
    const c = this.contacts.columns;
    for (let row = this.contacts.size - 1; row >= 0; row--) {
      if (predicate(c.colliderA[row]! as Entity, c.colliderB[row]! as Entity)) this.destroy(row);
    }
  }

  private destroy(row: number): void {
    const c = this.contacts.columns;
    if ((c.flags[row]! & CONTACT_TOUCHING) !== 0) {
      this.endEvents.push({
        colliderA: c.colliderA[row]! as Entity,
        colliderB: c.colliderB[row]! as Entity,
        isSensor: (c.flags[row]! & CONTACT_SENSOR) !== 0,
      });
    }
    this.pairs.delete(c.pairKey[row]!);
    this.contacts.destroy(this.contacts.idAt(row));
  }
}
