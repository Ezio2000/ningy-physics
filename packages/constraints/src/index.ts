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
