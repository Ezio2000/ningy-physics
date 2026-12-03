/** No contact within the step. */
export const TOI_SEPARATED = 0;
/** The shapes reach the target separation at `t`. */
export const TOI_HIT = 1;
/** Already closer than the target separation at the start. */
export const TOI_OVERLAPPED = 2;
/** No convergence within the iteration budget; `t` is the last safe time. */
export const TOI_FAILED = 3;

/** Result of the 2D and 3D time-of-impact queries. */
export class TimeOfImpactOutput {
  /** One of TOI_SEPARATED, TOI_HIT, TOI_OVERLAPPED, TOI_FAILED. */
  state = TOI_SEPARATED;
  /** Fraction of the step in [0, 1] at which the shapes reach the target separation. */
  t = 1;
  iterations = 0;
}
