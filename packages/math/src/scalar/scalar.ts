/**
 * Default absolute tolerance for geometric comparisons in metres. Physics
 * code chooses its own tolerances through configuration; this constant only
 * serves math-level helpers such as normalization guards.
 */
export const EPSILON = 1e-9;

/** Squared length below which a vector is treated as zero by normalization. */
export const EPSILON_SQUARED = EPSILON * EPSILON;

export const TAU = 2 * Math.PI;

export function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

export function square(value: number): number {
  return value * value;
}

/** True when `a` and `b` differ by at most `tolerance` absolutely or relatively. */
export function approxEqual(a: number, b: number, tolerance = EPSILON): boolean {
  const diff = Math.abs(a - b);
  return diff <= tolerance || diff <= tolerance * Math.max(Math.abs(a), Math.abs(b));
}

/** Sign that maps zero to +1, which keeps derived directions well defined. */
export function signNonZero(value: number): number {
  return value < 0 ? -1 : 1;
}

export function degreesToRadians(degrees: number): number {
  return (degrees * Math.PI) / 180;
}

export function radiansToDegrees(radians: number): number {
  return (radians * 180) / Math.PI;
}

/** Wraps an angle into (-π, π]. */
export function wrapAngle(angle: number): number {
  const wrapped = angle - TAU * Math.floor((angle + Math.PI) / TAU);
  return wrapped === -Math.PI ? Math.PI : wrapped;
}
