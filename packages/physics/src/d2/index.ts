export { createWorld2D, Shapes2D } from "./factories2.js";
export { material, type Material } from "../shared/material.js";
export {
  PhysicsWorld2D,
  STAGE,
  RigidBody2,
  Collider2,
  Joint2,
  ContactBegan2,
  ContactEnded2,
  BUILTIN_PRESETS,
  type ColliderId,
  type JointId,
  type BodyDescriptor2,
  type ColliderDescriptor2,
  type JointDescriptor2,
  type DistanceJointDescriptor2,
  type RevoluteJointDescriptor2,
  type PrismaticJointDescriptor2,
  type WeldJointDescriptor2,
  type MouseJointDescriptor2,
  type JointLimits,
  type JointMotor,
  type JointSpring,
  type ContactEventData,
  type WorldOptions2,
  type WorldConfiguration2,
  type WorldStatistics,
  type ConfigurableSystem,
  type Vector2Input,
} from "@ningy/physics-world";
export type { BodyId, BodyTypeName, ForceField2 } from "@ningy/physics-dynamics";
export { UniformAccelerationField2 } from "@ningy/physics-dynamics";
export {
  type Shape2,
  CircleShape2,
  PolygonShape2,
  CapsuleShape2,
  type RaycastHit2,
  type RaycastOptions,
} from "@ningy/physics-collision";
