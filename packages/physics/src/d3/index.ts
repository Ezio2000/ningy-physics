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
