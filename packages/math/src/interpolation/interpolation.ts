import { clamp } from "../scalar/scalar.js";

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** Parameter `t` such that `lerp(a, b, t) === value`. Precondition: `a !== b`. */
export function inverseLerp(a: number, b: number, value: number): number {
  return (value - a) / (b - a);
}

/** C¹ Hermite step from 0 at `edge0` to 1 at `edge1`. */
export function smoothstep(edge0: number, edge1: number, value: number): number {
  const t = clamp((value - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/**
 * Cubic Hermite interpolation between `p0` and `p1` with tangents `m0`, `m1`
 * (already scaled by the interval length) at parameter `t ∈ [0, 1]`.
 */
export function cubicHermite(p0: number, m0: number, p1: number, m1: number, t: number): number {
  const t2 = t * t;
  const t3 = t2 * t;
  return (
    (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 + (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1
  );
}
