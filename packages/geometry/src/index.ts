export { Aabb3 } from "./d3/bounds/aabb3.js";
export {
  closestPointOnSegment,
  closestPointsSegmentSegment,
  closestPointOnTriangle,
  closestPointOnBox,
  closestPointsSegmentBox,
  signedDistanceToPlane,
  type SegmentPairParameters,
} from "./d3/distance/closest-points.js";
export {
  NO_HIT,
  raySphere,
  rayAabb,
  rayCapsule,
  rayTriangle,
  rayPlane,
} from "./d3/intersection/ray-intersections.js";
export {
  supportSphere,
  supportBox,
  supportCapsule,
  supportCylinder,
  supportPoints,
} from "./d3/support/support-mappings.js";
export {
  MassProperties3,
  sphereVolume,
  capsuleVolume,
  sphereMassProperties,
  boxMassProperties,
  capsuleMassProperties,
  cylinderMassProperties,
  polyhedronMassProperties,
  accumulateMassProperties,
  shiftInertia,
} from "./d3/primitive/mass-properties.js";
export {
  TimeOfImpactOutput,
  TOI_SEPARATED,
  TOI_HIT,
  TOI_OVERLAPPED,
  TOI_FAILED,
} from "./shared/time-of-impact.js";
export { ConvexHull3 } from "./d3/hull/convex-hull3.js";
export {
  type ConvexProxy3,
  type Sweep3,
  DistanceOutput3,
  PenetrationOutput3,
  supportProxy3,
  gjkDistance3,
  epaPenetration3,
  sweepTransform3,
  timeOfImpact3,
} from "./d3/distance/gjk3.js";
export { Aabb2 } from "./d2/bounds/aabb2.js";
export {
  type ConvexProxy2,
  type Sweep2,
  DistanceOutput2,
  supportProxy2,
  gjkDistance2,
  sweepTransform2,
  timeOfImpact2,
} from "./d2/distance/gjk2.js";
export { convexHull2 } from "./d2/hull/convex-hull2.js";
export {
  MassProperties2,
  circleMassProperties,
  polygonMassProperties,
  capsule2MassProperties,
} from "./d2/primitive/mass-properties2.js";
export {
  closestPointOnSegment2,
  SegmentDistance2,
  segmentDistance2,
} from "./d2/distance/closest-points2.js";
export {
  rayCircle,
  raySegment2,
  rayPolygon,
  rayCapsule2,
} from "./d2/intersection/ray-intersections2.js";
