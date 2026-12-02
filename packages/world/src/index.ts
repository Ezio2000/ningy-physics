export { worldSchema, sleepSchema } from "./shared/world-schema.js";
export { BUILTIN_PRESETS } from "./shared/presets.js";
export { FixedTimestep } from "./shared/timestep/fixed-timestep.js";
export { type Clock, defaultClock } from "./shared/clock.js";
export { UnionFind } from "./d3/island/union-find.js";
export { STAGE } from "./d3/pipeline/stages3.js";
export {
  type ColliderId,
  type Vector3Input,
  type QuaternionInput,
  type BodyDescriptor3,
  type ColliderDescriptor3,
  toVector3,
  toQuaternion,
} from "./d3/descriptors3.js";
export {
  RigidBody3,
  Collider3,
  ContactBegan3,
  ContactEnded3,
  type ContactEvent3,
} from "./d3/components3.js";
export {
  PhysicsWorld3D,
  type WorldConfiguration3,
  type WorldOptions3,
  type WorldStatistics3,
  type ConfigurableSystem3,
} from "./d3/physics-world3.js";
