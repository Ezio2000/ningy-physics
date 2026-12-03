export {
  createWorld2D,
  PhysicsWorld2D,
  type BodyDefinition2D,
  type BodyId,
  type WorldOptions,
} from "@ningy/physics-world";
export {
  box2D,
  circle,
  halfSpace2D,
  signedDistance2D,
  type Shape2D,
} from "@ningy/physics-geometry";
export { Vector2 } from "@ningy/physics-math";
export { MassProperties2D } from "@ningy/physics-dynamics";
export { capsule2D, convexHull2D, type ConvexShape2D } from "@ningy/physics-geometry";

export { ParticleSystem2D, PlanarEmitter, SpatialHash2D } from "@ningy/physics-particles";
export { SoftMesh2D } from "@ningy/physics-softbody";
export { Fluid2D, FluidBoundaries2D, SmoothingKernel2D, planarKernel } from "@ningy/physics-fluid";
export * from "../particles/planar.js";
