import { MAX_MANIFOLD_POINTS } from "@ningy/physics-collision";

export type { SolverBodyColumns3 } from "./shared/solver-bodies.js";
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
