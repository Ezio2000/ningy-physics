import { ContactDispatcher } from "../../shared/narrowphase/contact-dispatcher.js";
import { SHAPE2_CAPSULE, SHAPE2_CIRCLE, SHAPE2_POLYGON, type Shape2 } from "../shape/shapes2.js";
import {
  collideCapsuleCircle2,
  collideCircles2,
  collidePolygonCircle2,
  collidePolygons2,
} from "./contacts2.js";
import type { ManifoldBuilder2, Pose2 } from "./manifold-builder2.js";

/** Dispatch table for 2D shapes. */
export type ContactDispatcher2 = ContactDispatcher<Shape2, Pose2, ManifoldBuilder2>;

/**
 * Dispatcher for circles, polygons and capsules. Polygon and capsule pairs
 * share the rounded-polygon generator; capsule–circle uses the core segment.
 */
export function createDefaultDispatcher2(): ContactDispatcher2 {
  return new ContactDispatcher<Shape2, Pose2, ManifoldBuilder2>()
    .register(SHAPE2_CIRCLE, SHAPE2_CIRCLE, collideCircles2)
    .register(SHAPE2_POLYGON, SHAPE2_CIRCLE, collidePolygonCircle2)
    .register(SHAPE2_POLYGON, SHAPE2_POLYGON, collidePolygons2)
    .register(SHAPE2_CAPSULE, SHAPE2_CIRCLE, collideCapsuleCircle2)
    .register(SHAPE2_CAPSULE, SHAPE2_POLYGON, collidePolygons2)
    .register(SHAPE2_CAPSULE, SHAPE2_CAPSULE, collidePolygons2);
}
