import { SHAPE_BOX, SHAPE_CAPSULE, SHAPE_CONVEX_HULL, SHAPE_SPHERE } from "../../shape/shapes3.js";
import {
  collideCapsuleHull,
  collideHullHull,
  collideSphereHull,
} from "../primitive/hull-contacts.js";
import { collideBoxBox } from "../primitive/box-box.js";
import { collideCapsuleBox, collideCapsuleCapsule } from "../primitive/capsule-contacts.js";
import {
  collideSphereBox,
  collideSphereCapsule,
  collideSphereSphere,
} from "../primitive/sphere-contacts.js";
import { ContactDispatcher } from "../../../shared/narrowphase/contact-dispatcher.js";
import type { Shape3 } from "../../shape/shapes3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";
import type { ContactDispatcher3 } from "./contact-dispatcher3.js";

/** Dispatcher with generators for every pair of the built-in shapes. */
export function createDefaultDispatcher3(): ContactDispatcher3 {
  return new ContactDispatcher<Shape3, Pose3, ManifoldBuilder3>()
    .register(SHAPE_SPHERE, SHAPE_SPHERE, collideSphereSphere)
    .register(SHAPE_SPHERE, SHAPE_CAPSULE, collideSphereCapsule)
    .register(SHAPE_SPHERE, SHAPE_BOX, collideSphereBox)
    .register(SHAPE_CAPSULE, SHAPE_CAPSULE, collideCapsuleCapsule)
    .register(SHAPE_CAPSULE, SHAPE_BOX, collideCapsuleBox)
    .register(SHAPE_BOX, SHAPE_BOX, collideBoxBox)
    .register(SHAPE_SPHERE, SHAPE_CONVEX_HULL, collideSphereHull)
    .register(SHAPE_CAPSULE, SHAPE_CONVEX_HULL, collideCapsuleHull)
    .register(SHAPE_BOX, SHAPE_CONVEX_HULL, collideHullHull)
    .register(SHAPE_CONVEX_HULL, SHAPE_CONVEX_HULL, collideHullHull);
}
