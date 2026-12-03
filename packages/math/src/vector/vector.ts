/** Immutable vector values at API boundaries. The numerical kernels use scalar columns. */
export type Vector2 = readonly [number, number];
export type Vector3 = readonly [number, number, number];
export type Quaternion = readonly [number, number, number, number];

/** Validate a fixed-length tuple from JavaScript as well as TypeScript callers. */
export function checkVector(value: readonly number[], length: number, name: string): void {
  if (!Array.isArray(value) || value.length !== length)
    throw new RangeError(name + " has the wrong dimension");
  for (let i = 0; i < length; i++)
    if (!Number.isFinite(value[i])) throw new RangeError(name + " must have finite components");
}

export const Vector2 = {
  add(a: Vector2, b: Vector2): Vector2 {
    return [a[0] + b[0], a[1] + b[1]];
  },
  subtract(a: Vector2, b: Vector2): Vector2 {
    return [a[0] - b[0], a[1] - b[1]];
  },
  scale(a: Vector2, b: number): Vector2 {
    return [a[0] * b, a[1] * b];
  },
  dot(a: Vector2, b: Vector2): number {
    return a[0] * b[0] + a[1] * b[1];
  },
  cross(a: Vector2, b: Vector2): number {
    return a[0] * b[1] - a[1] * b[0];
  },
  length(a: Vector2): number {
    return Math.hypot(...a);
  },
  normalize(a: Vector2): Vector2 {
    checkVector(a, 2, "vector");
    const n = Math.hypot(...a);
    if (!(n > 0) || !Number.isFinite(n)) throw new RangeError("Invalid direction");
    return [a[0] / n, a[1] / n];
  },
  rotate(a: Vector2, angle: number): Vector2 {
    const c = Math.cos(angle),
      s = Math.sin(angle);
    return [c * a[0] - s * a[1], s * a[0] + c * a[1]];
  },
};
export const Vector3 = {
  add(a: Vector3, b: Vector3): Vector3 {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  },
  subtract(a: Vector3, b: Vector3): Vector3 {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  },
  scale(a: Vector3, b: number): Vector3 {
    return [a[0] * b, a[1] * b, a[2] * b];
  },
  dot(a: Vector3, b: Vector3): number {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  },
  cross(a: Vector3, b: Vector3): Vector3 {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  },
  length(a: Vector3): number {
    return Math.hypot(...a);
  },
  normalize(a: Vector3): Vector3 {
    checkVector(a, 3, "vector");
    const n = Math.hypot(...a);
    if (!(n > 0) || !Number.isFinite(n)) throw new RangeError("Invalid direction");
    return [a[0] / n, a[1] / n, a[2] / n];
  },
};

export type Vector4 = readonly [number, number, number, number];
export const Vector4 = {
  dot(a: Vector4, b: Vector4): number {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  },
  length(a: Vector4): number {
    return Math.hypot(...a);
  },
  normalize(a: Vector4): Vector4 {
    checkVector(a, 4, "vector");
    const n = Math.hypot(...a);
    if (!(n > 0) || !Number.isFinite(n)) throw new RangeError("Invalid direction");
    return [a[0] / n, a[1] / n, a[2] / n, a[3] / n];
  },
};
