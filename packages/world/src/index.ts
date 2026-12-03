export { worldSchema, sleepSchema } from "./shared/world-schema.js";
export { BUILTIN_PRESETS } from "./shared/presets.js";
export { FixedTimestep } from "./shared/timestep/fixed-timestep.js";
export { type Clock, defaultClock } from "./shared/clock.js";
export { UnionFind } from "./shared/island/union-find.js";
export { STAGE } from "./shared/pipeline/stages.js";
export {
  type PhysicsWorldState,
  type WorldStateExtension,
  WORLD_STATE_FORMAT,
  WORLD_STATE_VERSION,
} from "./shared/state/world-state.js";
export {
  RollbackSession,
  replay,
  type RollbackWorld,
  type RollbackOptions,
  type ApplyInput,
} from "./shared/state/rollback-session.js";
export {
  encodeWorldState,
  decodeWorldState,
  SHAPE3_CODEC,
  SHAPE2_CODEC,
} from "./shared/state/world-state-codec.js";
export {
  PhysicsWorldBase,
  type ColliderId,
  type JointId,
  type ContactEventData,
  type WorldStatistics,
  type WorldConfigurationBase,
  type WorldOptionsBase,
  type ConfigurableSystem,
  type WorldBodyStore,
  type WorldColliderStore,
  type WorldContacts,
  type WorldJointStore,
  type WorldSetup,
} from "./shared/physics-world-base.js";
export {
  type JointLimits,
  type JointMotor,
  type JointSpring,
  type JointFeatureDescriptor,
} from "./shared/joint-options.js";
export {
  type Vector3Input,
  type QuaternionInput,
  type BodyDescriptor3,
  type ColliderDescriptor3,
  type JointDescriptor3,
  type SphericalJointDescriptor3,
  type RevoluteJointDescriptor3,
  type PrismaticJointDescriptor3,
  type FixedJointDescriptor3,
  type DistanceJointDescriptor3,
  type MouseJointDescriptor3,
  toVector3,
  toQuaternion,
} from "./d3/descriptors3.js";
export { RigidBody3, Collider3, Joint3, ContactBegan3, ContactEnded3 } from "./d3/components3.js";
export {
  PhysicsWorld3D,
  type WorldConfiguration3,
  type WorldOptions3,
  type WorldStatistics3,
  type ConfigurableSystem3,
  type ContactEvent3,
} from "./d3/physics-world3.js";
export {
  type Vector2Input,
  type BodyDescriptor2,
  type ColliderDescriptor2,
  type JointDescriptor2,
  type DistanceJointDescriptor2,
  type RevoluteJointDescriptor2,
  type PrismaticJointDescriptor2,
  type WeldJointDescriptor2,
  type MouseJointDescriptor2,
  toVector2,
} from "./d2/descriptors2.js";
export { RigidBody2, Collider2, Joint2, ContactBegan2, ContactEnded2 } from "./d2/components2.js";
export {
  PhysicsWorld2D,
  type WorldConfiguration2,
  type WorldOptions2,
} from "./d2/physics-world2.js";
