export * from "@ningy/physics-world";
export * from "@ningy/physics-geometry";
export { Vector2, Vector3, type Quaternion } from "@ningy/physics-math";
export {
  type BodyType,
  type BodyState2D,
  type BodyState3D,
  bodyParameters,
  planarMassParameters,
  spatialMassParameters,
} from "@ningy/physics-dynamics";
export {
  PhysicsMaterial,
  materialParameters,
  type MaterialOptions,
  type MaterialSettings,
  type MaterialPatch,
  type CombineMode,
  type MixedMaterial,
  type MaterialMixer,
  type CollisionHooks,
  type CollisionProxyInfo,
  type ColliderOptions,
} from "@ningy/physics-collision";
export { solverParameters, type SolverSettings } from "@ningy/physics-solver";
export { Configuration, PresetRegistry } from "@ningy/physics-config";
export * from "./particles/index.js";
export * from "./softbody/index.js";
export * from "./fluid/index.js";
export * from "./diagnostics/index.js";
export { AllPairs, SweepAndPrune, type BroadPhase } from "@ningy/physics-collision";
export * from "./serialization/index.js";
export * from "./compute/index.js";
export {
  MassProperties2D,
  MassProperties3D,
  parallelAxis3D,
  polyhedralMass,
} from "@ningy/physics-dynamics";
export * from "./articulation/index.js";
export {
  ConvexProxy,
  ConvexQuery,
  castConvex,
  type ConvexSupport,
  type ConvexWitness,
  type ConvexCastHit,
} from "@ningy/physics-collision";
export { portalIntersection } from "@ningy/physics-collision";
export * from "./character/index.js";
export * from "./vehicle/index.js";
export {
  DynamicAabbTree,
  BvhBroadPhase,
  SpatialHash,
  UniformGrid,
  StaticDynamicPartition,
  createBroadPhase,
  type BroadPhaseDescription,
} from "@ningy/physics-collision";
export type {
  FrameJointKind,
  JointAxis,
  AxisDrive,
  DegreeOfFreedom,
  FrameJointTuning,
} from "@ningy/physics-constraints";
export { collisionParameters, type CollisionSettings } from "@ningy/physics-collision";
export {
  ForceFieldRegistry,
  integratorParameters,
  type FieldDefinition,
  type ForceField,
  type MotionIntegrator,
} from "@ningy/physics-dynamics";

export {
  motionParameters,
  ccdParameters,
  type BodyMotionQuality,
  type CcdMode,
} from "@ningy/physics-collision";

export { AxisLock, motionLimitParameters, type BodyParameters } from "@ningy/physics-dynamics";

export {
  CollisionDispatch,
  type DispatchShape,
  type PairAlgorithm,
  type PairWitness,
} from "@ningy/physics-collision";

export {
  ConstraintRegistry,
  type CustomConstraintOptions,
  type ConstraintContext,
  type CustomRow,
  type Jacobian,
} from "@ningy/physics-constraints";

export {
  createParameterCatalog,
  distanceJointParameters,
  jointParameters,
} from "./configuration/index.js";
