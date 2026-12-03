export {
  shouldCollide,
  type CollisionFilter,
  DEFAULT_LAYER,
  DEFAULT_MASK,
} from "./shared/filter/collision-filter.js";
export {
  type CombineMode,
  combineMaterialValues,
  materialSchema,
} from "./shared/material/material.js";
export { collisionSchema } from "./d3/collision-schema.js";
export {
  type Shape3,
  SphereShape,
  CapsuleShape,
  BoxShape,
  ConvexHullShape,
  SHAPE_SPHERE,
  SHAPE_CAPSULE,
  SHAPE_BOX,
  SHAPE_CONVEX_HULL,
  BUILTIN_SHAPE_TYPES,
} from "./d3/shape/shapes3.js";
export {
  ColliderStore3,
  COLLIDER_SCHEMA3,
  COLLIDER_SENSOR,
  type ColliderColumns3,
  type ColliderInit3,
  type BodyPoses3,
} from "./d3/collider/collider-store3.js";
export { DynamicAabbTree, type AabbTreeState } from "./shared/broadphase/dynamic-aabb-tree.js";
export {
  type BroadPhase,
  type TreeBroadPhaseOptions,
  type TreeBroadPhaseState,
  TreeBroadPhase,
} from "./shared/broadphase/broad-phase.js";
export {
  ManifoldBuilder3,
  Pose3,
  MAX_MANIFOLD_POINTS,
  MAX_MANIFOLD_CANDIDATES,
} from "./d3/narrowphase/manifold-builder3.js";
export {
  ContactDispatcher,
  type ContactGenerator,
  type ManifoldOutput,
  type NarrowPhaseSettings,
} from "./shared/narrowphase/contact-dispatcher.js";
export type {
  ContactDispatcher3,
  ContactGenerator3,
} from "./d3/narrowphase/dispatch/contact-dispatcher3.js";
export { createDefaultDispatcher3 } from "./d3/narrowphase/dispatch/default-dispatcher3.js";
export {
  collideSphereSphere,
  collideSphereCapsule,
  collideSphereBox,
  capsuleSegment,
} from "./d3/narrowphase/primitive/sphere-contacts.js";
export {
  collideCapsuleCapsule,
  collideCapsuleBox,
} from "./d3/narrowphase/primitive/capsule-contacts.js";
export { collideBoxBox } from "./d3/narrowphase/primitive/box-box.js";
export {
  collideHullHull,
  collideSphereHull,
  collideCapsuleHull,
  collideConvexGjk,
} from "./d3/narrowphase/primitive/hull-contacts.js";
export { MAX_HULL_VERTICES } from "./d3/narrowphase/primitive/hull-limits.js";
export {
  CONTACT_TOUCHING,
  CONTACT_SENSOR,
  type ContactId,
} from "./shared/contact/contact-flags.js";
export {
  ContactManager,
  type ContactEvent,
  type CollideOptions,
  type ContactColliders,
  type ContactTable,
  type ManifoldPoints,
  type PairNarrowPhase,
  type ContactStoreState,
  type ContactManagerState,
} from "./shared/contact/contact-manager.js";
export {
  ContactStore3,
  CONTACT_SCHEMA3,
  type ContactColumns3,
} from "./d3/contact/contact-store3.js";
export { ContactManager3 } from "./d3/contact/contact-manager3.js";
export { raycastColliders3, type RaycastHit3, type RaycastOptions } from "./d3/query/raycast3.js";
export {
  type Shape2,
  type RoundedPolygon2,
  CircleShape2,
  CapsuleShape2,
  PolygonShape2,
  SHAPE2_CIRCLE,
  SHAPE2_POLYGON,
  SHAPE2_CAPSULE,
  MAX_POLYGON_VERTICES,
} from "./d2/shape/shapes2.js";
export {
  ColliderStore2,
  COLLIDER_SCHEMA2,
  type ColliderColumns2,
  type ColliderInit2,
  type BodyPoses2,
} from "./d2/collider/collider-store2.js";
export {
  ManifoldBuilder2,
  Pose2,
  MAX_MANIFOLD_POINTS2,
} from "./d2/narrowphase/manifold-builder2.js";
export {
  collideCircles2,
  collideCapsuleCircle2,
  collidePolygonCircle2,
  collidePolygons2,
  LINEAR_SLOP2,
} from "./d2/narrowphase/contacts2.js";
export {
  createDefaultDispatcher2,
  type ContactDispatcher2,
} from "./d2/narrowphase/default-dispatcher2.js";
export {
  ContactStore2,
  CONTACT_SCHEMA2,
  type ContactColumns2,
} from "./d2/contact/contact-store2.js";
export { ContactManager2 } from "./d2/contact/contact-manager2.js";
export { raycastColliders2, type RaycastHit2 } from "./d2/query/raycast2.js";
