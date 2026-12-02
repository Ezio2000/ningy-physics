/** Joint flag: limits (`lower`, `upper`) are enforced. */
export const JOINT_LIMIT = 1;
/** Joint flag: the motor drives the joint coordinate at `motorSpeed`, bounded by `maxMotorForce`. */
export const JOINT_MOTOR = 2;
/** Joint flag: the joint coordinate is pulled to its rest value by a spring (`hertz`, `dampingRatio`). */
export const JOINT_SPRING = 4;
/** Joint flag: the two bodies keep colliding with each other. */
export const JOINT_COLLIDE_CONNECTED = 8;

/**
 * Soft constraint coefficients (Catto, "Solver2D" / Box2D v3) for a spring
 * of frequency `hertz` and damping ratio ζ over a step h, written to
 * `out[offset..offset+2]` as (biasRate, massScale, impulseScale):
 *
 *   ω = 2πf, a₁ = 2ζ + hω, a₂ = hωa₁, a₃ = 1 / (1 + a₂)
 *   biasRate = ω / a₁, massScale = a₂a₃, impulseScale = a₃
 *
 * A velocity row then applies
 *   λ = −massScale·m·(Ċ + biasRate·C) − impulseScale·λ_accumulated,
 * which is the implicit-Euler step of a damped spring; it is unconditionally
 * stable and, unlike Baumgarte bias, has a physical stiffness. `hertz = 0`
 * gives (0, 0, 1): no force.
 */
export function writeSoftness(
  hertz: number,
  dampingRatio: number,
  h: number,
  out: Float64Array,
  offset: number,
): void {
  if (hertz === 0) {
    out[offset] = 0;
    out[offset + 1] = 0;
    out[offset + 2] = 1;
    return;
  }
  const omega = 2 * Math.PI * hertz;
  const a1 = 2 * dampingRatio + h * omega;
  const a2 = h * omega * a1;
  const a3 = 1 / (1 + a2);
  out[offset] = omega / a1;
  out[offset + 1] = a2 * a3;
  out[offset + 2] = a3;
}
