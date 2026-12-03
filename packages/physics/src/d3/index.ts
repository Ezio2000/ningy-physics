export { createWorld3D, Shapes3D } from "./factories3.js";
export { material, type Material } from "../shared/material.js";
export {
  PhysicsWorld3D,
  STAGE,
  RigidBody3,
  Collider3,
  Joint3,
  ContactBegan3,
  ContactEnded3,
  BUILTIN_PRESETS,
  type ColliderId,
  type JointId,
  type BodyDescriptor3,
  type ColliderDescriptor3,
  type JointDescriptor3,
  type SphericalJointDescriptor3,
  type RevoluteJointDescriptor3,
  type PrismaticJointDescriptor3,
  type FixedJointDescriptor3,
  type DistanceJointDescriptor3,
  type MouseJointDescriptor3,
  type JointLimits,
  type JointMotor,
  type JointSpring,
  type ContactEvent3,
  type WorldOptions3,
  type WorldConfiguration3,
  type WorldStatistics3,
  type ConfigurableSystem3,
  type Vector3Input,
  type QuaternionInput,
} from "@ningy/physics-world";
export type { BodyId, BodyTypeName, ForceField3 } from "@ningy/physics-dynamics";
export { UniformAccelerationField3, PointGravityField3, DragField3 } from "@ningy/physics-dynamics";
export {
  type Shape3,
  SphereShape,
  BoxShape,
  CapsuleShape,
  ConvexHullShape,
  type RaycastHit3,
  type RaycastOptions,
} from "@ningy/physics-collision";
