export {
  Articulation,
  type IKResult,
  type InverseKinematicsOptions,
} from "./articulation/articulation.js";
export type { ArticulationLink, JointCoordinates, ReducedJoint } from "./link/link.js";
export type { ArticulationEnvironment } from "./featherstone/tree.js";
export {
  spatialInertia,
  motionTransform,
  crossMotion,
  crossForce,
  type SpatialVector,
} from "./spatial-vector/spatial.js";
export { createRagdoll } from "./ragdoll/humanoid.js";

export type { ArticulatedPoint } from "./link/point-response.js";
export type { ArticulationCollider, LinkColliderOptions } from "./link/collider.js";
