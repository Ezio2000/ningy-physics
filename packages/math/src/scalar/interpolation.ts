/** Absolute and relative error bounds, including equality of same-sign infinities. */
export function nearlyEqual(a: number, b: number, absolute = 1e-12, relative = 1e-10): boolean {
  return (
    a === b ||
    (Number.isFinite(a) &&
      Number.isFinite(b) &&
      Math.abs(a - b) <= Math.max(absolute, relative * Math.max(Math.abs(a), Math.abs(b))))
  );
}
export function clamp(x: number, low: number, high: number): number {
  if (low > high) throw new RangeError("Reversed interval");
  return Math.min(high, Math.max(low, x));
}
export function lerp(a: number, b: number, t: number): number {
  return (1 - t) * a + t * b;
}
export function smoothstep(low: number, high: number, x: number): number {
  if (!(high > low)) throw new RangeError("Empty smoothstep interval");
  const t = clamp((x - low) / (high - low), 0, 1);
  return t * t * (3 - 2 * t);
}
export function cubicHermite(
  a: number,
  b: number,
  tangentA: number,
  tangentB: number,
  t: number,
): number {
  const t2 = t * t,
    t3 = t2 * t;
  return (
    (2 * t3 - 3 * t2 + 1) * a +
    (t3 - 2 * t2 + t) * tangentA +
    (-2 * t3 + 3 * t2) * b +
    (t3 - t2) * tangentB
  );
}
export function wrapAngle(radians: number): number {
  return Math.atan2(Math.sin(radians), Math.cos(radians));
}
