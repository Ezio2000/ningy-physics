import { checkVector, type Quaternion, type Vector3 } from "../vector/vector.js";

export function unitQuaternion(value: Quaternion): Quaternion {
  checkVector(value, 4, "orientation");
  const length = Math.hypot(...value);
  if (!(length > 0) || !Number.isFinite(length)) throw new RangeError("Invalid quaternion");
  return [value[0] / length, value[1] / length, value[2] / length, value[3] / length];
}
/** Rotate a vector by a unit quaternion in xyzw order. */
export function rotateVector(q: Quaternion, v: Vector3): Vector3 {
  const [x, y, z, w] = q,
    [a, b, c] = v;
  const u = 2 * (y * c - z * b),
    t = 2 * (z * a - x * c),
    s = 2 * (x * b - y * a);
  return [a + w * u + y * s - z * t, b + w * t + z * u - x * s, c + w * s + x * t - y * u];
}
/** Advance a unit orientation under constant world angular velocity, writing back one SoA row. */
export function integrateRotation(
  x: Float32Array | Float64Array,
  y: Float32Array | Float64Array,
  z: Float32Array | Float64Array,
  w: Float32Array | Float64Array,
  i: number,
  wx: number,
  wy: number,
  wz: number,
  dt: number,
): void {
  const speed = Math.hypot(wx, wy, wz);
  if (speed === 0) return;
  const half = speed * dt * 0.5,
    scale = Math.abs(half) < 1e-8 ? dt * 0.5 : Math.sin(half) / speed;
  const dx = wx * scale,
    dy = wy * scale,
    dz = wz * scale,
    dw = Math.cos(half);
  const a = x[i]!,
    b = y[i]!,
    c = z[i]!,
    d = w[i]!;
  const nx = dw * a + d * dx + dy * c - dz * b,
    ny = dw * b + d * dy + dz * a - dx * c,
    nz = dw * c + d * dz + dx * b - dy * a,
    nw = dw * d - dx * a - dy * b - dz * c;
  const inv = 1 / Math.hypot(nx, ny, nz, nw);
  x[i] = nx * inv;
  y[i] = ny * inv;
  z[i] = nz * inv;
  w[i] = nw * inv;
}
