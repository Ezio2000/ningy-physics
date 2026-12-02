import type { BroadPhase } from "../../shared/broadphase/broad-phase.js";
import { ContactManager } from "../../shared/contact/contact-manager.js";
import type { ColliderStore2 } from "../collider/collider-store2.js";
import type { ContactDispatcher2 } from "../narrowphase/default-dispatcher2.js";
import { ManifoldBuilder2, Pose2 } from "../narrowphase/manifold-builder2.js";
import { ContactStore2 } from "./contact-store2.js";

/** 2D contact lifecycle: the shared {@link ContactManager} with 2D poses and dispatch. */
export class ContactManager2 extends ContactManager<ContactStore2, ManifoldBuilder2> {
  constructor(colliders: ColliderStore2, broadPhase: BroadPhase, dispatcher: ContactDispatcher2) {
    const poseA = new Pose2();
    const poseB = new Pose2();
    super(
      new ContactStore2(),
      colliders,
      broadPhase,
      (rowA, rowB, settings, out) => {
        const cc = colliders.columns;
        dispatcher.generate(
          colliders.shape(rowA),
          poseA.load(cc.position, cc.rotation, rowA),
          colliders.shape(rowB),
          poseB.load(cc.position, cc.rotation, rowB),
          settings,
          out,
        );
      },
      new ManifoldBuilder2(),
    );
  }
}
