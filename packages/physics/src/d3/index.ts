export {
  createWorld3D,
  PhysicsWorld3D,
  type BodyDefinition3D,
  type BodyId,
  type WorldOptions,
} from "@ningy/physics-world";
export {
  box3D,
  sphere,
  halfSpace3D,
  signedDistance3D,
  type Shape3D,
} from "@ningy/physics-geometry";
export { Vector3, type Quaternion } from "@ningy/physics-math";
export { MassProperties3D } from "@ningy/physics-dynamics";
export {
  capsule3D,
  cylinder,
  cone,
  convexHull3D,
  triangle3D,
  type ConvexShape3D,
} from "@ningy/physics-geometry";
export {
  TriangleMesh,
  HeightField,
  CompoundGeometry3D,
  decomposeMesh3D,
} from "@ningy/physics-geometry";

export {
  ParticleSystem3D,
  ParticleEmitter,
  SpatialHash3D,
  type ParticleId,
  type ParticleOptions,
} from "@ningy/physics-particles";
export {
  SoftMesh,
  TetrahedralBody,
  type SoftMaterial,
  type ClothOptions,
  type RopeOptions,
} from "@ningy/physics-softbody";
export {
  Fluid3D,
  FluidBoundaries,
  SmoothingKernel3D,
  type FluidPlaneOptions,
} from "@ningy/physics-fluid";
export {
  connectParticles,
  connectedParticles,
  connectParticleGroups,
  restoreParticleStage,
} from "../particles/connect.js";
export {
  connectSoftSurface,
  attachParticleToRigid,
  type AttachmentOptions,
} from "../softbody/connect.js";
export { Buoyancy, type BuoyancyOptions } from "../fluid/buoyancy.js";
export * from "../articulation/index.js";
export * from "../character/index.js";
export * from "../vehicle/index.js";
