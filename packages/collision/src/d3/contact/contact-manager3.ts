import { type Entity, handleIndex, unorderedPairKey } from "@ningy/physics-core";
import type { BroadPhase } from "../../shared/broadphase/broad-phase.js";
import type { ColliderStore3 } from "../collider/collider-store3.js";
import type {
  ContactDispatcher3,
  NarrowPhaseSettings,
} from "../narrowphase/dispatch/contact-dispatcher3.js";
import { ManifoldBuilder3, Pose3 } from "../narrowphase/manifold-builder3.js";
import { type CombineMode, combineMaterialValues } from "../../shared/material/material.js";
import {
  CONTACT_SENSOR,
  CONTACT_TOUCHING,
  type ContactId,
  ContactStore3,
} from "./contact-store3.js";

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

/**
 * Contact lifecycle (Box2D scheme): the broad phase reports pairs whose fat
 * bounds begin to overlap and a contact is created for each accepted pair;
 * the contact lives until the fat bounds separate. The narrow phase refreshes
 * manifolds of active contacts and records begin/end touching events.
 *
 * Touching means a non-empty manifold, which includes speculative points
 * within the speculative distance; sensor overlap requires actual overlap.
 */
export class ContactManager3 {
  readonly contacts = new ContactStore3();
  readonly beginEvents: ContactEvent[] = [];
  readonly endEvents: ContactEvent[] = [];
  private readonly pairs = new Map<number, ContactId>();
  private readonly builder = new ManifoldBuilder3();
  private readonly poseA = new Pose3();
  private readonly poseB = new Pose3();

  constructor(
    private readonly colliders: ColliderStore3,
    private readonly broadPhase: BroadPhase,
    private readonly dispatcher: ContactDispatcher3,
  ) {}

  get pairCount(): number {
    return this.pairs.size;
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
    const builder = this.builder;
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
      const poseA = this.poseA.load(cc.position, cc.orientation, rowA);
      const poseB = this.poseB.load(cc.position, cc.orientation, rowB);
      this.dispatcher.generate(
        colliders.shape(rowA),
        poseA,
        colliders.shape(rowB),
        poseB,
        options,
        builder,
      );
      const flags = c.flags[row]!;
      const isSensor = (flags & CONTACT_SENSOR) !== 0;
      let isTouching: boolean;
      if (isSensor) {
        isTouching = false;
        for (let k = 0; k < builder.count; k++) if (builder.separation[k]! < 0) isTouching = true;
      } else {
        contacts.updateManifold(row, builder, options.contactMatchDistance);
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
        isTouching = builder.count > 0;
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
