import { MAX_MANIFOLD_POINTS } from "@ningy/physics-collision";

export type { SolverBodyColumns3, SolverBodyColumns2 } from "./shared/solver-bodies.js";
export {
  ContactConstraintStore3,
  CONTACT_CONSTRAINT_SCHEMA3,
  type ContactConstraintColumns3,
  prepareContactConstraints3,
  storeContactImpulses3,
  effectiveMass,
} from "./d3/contact/contact-constraints3.js";

/** Points per contact constraint row (equal to the manifold capacity). */
export const MAX_CONSTRAINT_POINTS = MAX_MANIFOLD_POINTS;
export {
  ContactConstraintStore2,
  CONTACT_CONSTRAINT_SCHEMA2,
  type ContactConstraintColumns2,
  prepareContactConstraints2,
  storeContactImpulses2,
} from "./d2/contact/contact-constraints2.js";
export {
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
  JOINT_COLLIDE_CONNECTED,
  writeSoftness,
} from "./shared/joint/joint-common.js";
export {
  JointStore2,
  JOINT_SCHEMA2,
  JOINT2_DISTANCE,
  JOINT2_REVOLUTE,
  JOINT2_PRISMATIC,
  JOINT2_WELD,
  JOINT2_MOUSE,
  type JointColumns2,
  type JointInit2,
  type JointBodyColumns2,
  prepareJoints2,
  relativeAngle2,
  wrapAngle,
  writeInverse2,
} from "./d2/joint/joint-store2.js";
export {
  JointStore3,
  JOINT_SCHEMA3,
  JOINT3_SPHERICAL,
  JOINT3_REVOLUTE,
  JOINT3_PRISMATIC,
  JOINT3_FIXED,
  JOINT3_DISTANCE,
  JOINT3_MOUSE,
  type JointColumns3,
  type JointInit3,
  type JointBodyColumns3,
  prepareJoints3,
  jointFrames3,
  relativeRotationVector,
  twistAngle,
  multiplyQuaternions,
  rotateVector,
  addPointAngularTerm,
  invertSymmetric3,
  symmetricForm,
} from "./d3/joint/joint-store3.js";
