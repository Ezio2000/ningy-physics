export {
  EPSILON,
  EPSILON_SQUARED,
  TAU,
  clamp,
  square,
  approxEqual,
  signNonZero,
  degreesToRadians,
  radiansToDegrees,
  wrapAngle,
} from "./scalar/scalar.js";
export { lerp, inverseLerp, smoothstep, cubicHermite } from "./interpolation/interpolation.js";
export type { Vector2Like, Vector3Like, QuaternionLike } from "./vector/vector-like.js";
export { Vector2, cross2 } from "./vector/vector2.js";
export { Vector3, orthonormalBasis } from "./vector/vector3.js";
export { Vector4 } from "./vector/vector4.js";
export { Matrix2 } from "./matrix/matrix2.js";
export { Matrix3 } from "./matrix/matrix3.js";
export { Matrix4 } from "./matrix/matrix4.js";
export { Quaternion } from "./quaternion/quaternion.js";
export { Rotation2 } from "./rotation/rotation2.js";
export { Transform2, Transform3 } from "./transform/transform.js";
export { symmetricEigen3 } from "./numerical/eigenvalue/symmetric-eigen3.js";
export { solveLinearSystem } from "./numerical/linear-system/gaussian-elimination.js";
export {
  findRootBisection,
  findRootIllinois,
  type RootResult,
} from "./numerical/root-finding/root-finding.js";
export {
  type Derivative,
  type Acceleration,
  type OdeIntegrator,
  ExplicitEuler,
  Midpoint,
  RungeKutta4,
  SemiImplicitEuler,
  VelocityVerlet,
} from "./integration/ode-integrators.js";
