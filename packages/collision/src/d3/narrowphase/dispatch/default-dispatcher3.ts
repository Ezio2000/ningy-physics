import { SHAPE_BOX, SHAPE_CAPSULE, SHAPE_SPHERE } from "../../shape/shapes3.js";
import { collideBoxBox } from "../primitive/box-box.js";
import { collideCapsuleBox, collideCapsuleCapsule } from "../primitive/capsule-contacts.js";
import {
  collideSphereBox,
  collideSphereCapsule,
  collideSphereSphere,
} from "../primitive/sphere-contacts.js";
import { ContactDispatcher3 } from "./contact-dispatcher3.js";

/** Dispatcher with generators for every pair of the built-in shapes. */
export function createDefaultDispatcher3(): ContactDispatcher3 {
  return new ContactDispatcher3()
    .register(SHAPE_SPHERE, SHAPE_SPHERE, collideSphereSphere)
    .register(SHAPE_SPHERE, SHAPE_CAPSULE, collideSphereCapsule)
    .register(SHAPE_SPHERE, SHAPE_BOX, collideSphereBox)
    .register(SHAPE_CAPSULE, SHAPE_CAPSULE, collideCapsuleCapsule)
    .register(SHAPE_CAPSULE, SHAPE_BOX, collideCapsuleBox)
    .register(SHAPE_BOX, SHAPE_BOX, collideBoxBox);
}
