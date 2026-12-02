import type { BroadPhase } from "../../shared/broadphase/broad-phase.js";
import { ContactManager } from "../../shared/contact/contact-manager.js";
import type { ColliderStore3 } from "../collider/collider-store3.js";
import type { ContactDispatcher3 } from "../narrowphase/dispatch/contact-dispatcher3.js";
import { ManifoldBuilder3, Pose3 } from "../narrowphase/manifold-builder3.js";
import { ContactStore3 } from "./contact-store3.js";

/** 3D contact lifecycle: the shared {@link ContactManager} with 3D poses and dispatch. */
export class ContactManager3 extends ContactManager<ContactStore3, ManifoldBuilder3> {
  constructor(colliders: ColliderStore3, broadPhase: BroadPhase, dispatcher: ContactDispatcher3) {
    const poseA = new Pose3();
    const poseB = new Pose3();
    super(
      new ContactStore3(),
      colliders,
      broadPhase,
      (rowA, rowB, settings, out) => {
        const cc = colliders.columns;
        dispatcher.generate(
          colliders.shape(rowA),
          poseA.load(cc.position, cc.orientation, rowA),
          colliders.shape(rowB),
          poseB.load(cc.position, cc.orientation, rowB),
          settings,
          out,
        );
      },
      new ManifoldBuilder3(),
    );
  }
}
