import type { RealArray } from "@ningy/physics-core";
import { principalAxes, Symmetric3, type Matrix3, type Vector3 } from "@ningy/physics-math";
import { positive } from "@ningy/physics-core";
export const tensorFields = [
  "inertiaXX",
  "inertiaYY",
  "inertiaZZ",
  "inertiaXY",
  "inertiaXZ",
  "inertiaYZ",
  "inverseXX",
  "inverseYY",
  "inverseZZ",
  "inverseXY",
  "inverseXZ",
  "inverseYZ",
] as const;
type TensorFields = Readonly<Record<(typeof tensorFields)[number], RealArray>> & {
  readonly angularLock?: RealArray;
};
type Spin = Readonly<Record<"wx" | "wy" | "wz", RealArray>>;
type Pose = Readonly<Record<"qx" | "qy" | "qz" | "qw", RealArray>>;
export interface PrincipalInertia {
  readonly axes: Matrix3;
  readonly moments: Vector3;
  readonly inverse: Vector3;
}
/** Diagonalization is done only when installing a mass distribution. */
export function validateInertia3D(value: Symmetric3): void {
  principalInertia(value);
}
export function principalInertia(input: number | Symmetric3): number | PrincipalInertia {
  if (typeof input === "number") {
    positive(1 / positive(input, "inertia"), "inverse inertia");
    return input;
  }
  const { values, axes } = principalAxes(input);
  const inverse: Vector3 = [1 / values[0], 1 / values[1], 1 / values[2]];
  for (const value of inverse) positive(value, "inverse principal moment");
  if (values[2] > values[0] + values[1] + values[2] * 1e-13)
    throw new RangeError("Principal moments violate the inertia triangle inequality");
  if (values[0] === values[2]) return values[0];
  return { axes, moments: values, inverse };
}
/** Write R I_body Rᵀ and its inverse from the same orthonormal principal axes. */
export function updateWorldInertia(
  f: TensorFields & Pose,
  i: number,
  frame: PrincipalInertia,
  u: Float64Array,
): void {
  const x = f.qx[i]!,
    y = f.qy[i]!,
    z = f.qz[i]!,
    w = f.qw[i]!;
  for (let k = 0; k < 3; k++) {
    const a = frame.axes[k]!,
      b = frame.axes[3 + k]!,
      c = frame.axes[6 + k]!;
    const tx = 2 * (y * c - z * b),
      ty = 2 * (z * a - x * c),
      tz = 2 * (x * b - y * a);
    u[k] = a + w * tx + y * tz - z * ty;
    u[3 + k] = b + w * ty + z * tx - x * tz;
    u[6 + k] = c + w * tz + x * ty - y * tx;
  }
  const a = u[0]!,
    b = u[1]!,
    c = u[2]!,
    d = u[3]!,
    e = u[4]!,
    g = u[5]!,
    h = u[6]!,
    j = u[7]!,
    k = u[8]!;
  const [m, n, o] = frame.moments,
    [v, s, t] = frame.inverse;
  f.inertiaXX[i] = a * a * m + b * b * n + c * c * o;
  f.inertiaYY[i] = d * d * m + e * e * n + g * g * o;
  f.inertiaZZ[i] = h * h * m + j * j * n + k * k * o;
  f.inertiaXY[i] = a * d * m + b * e * n + c * g * o;
  f.inertiaXZ[i] = a * h * m + b * j * n + c * k * o;
  f.inertiaYZ[i] = d * h * m + e * j * n + g * k * o;
  f.inverseXX[i] = a * a * v + b * b * s + c * c * t;
  f.inverseYY[i] = d * d * v + e * e * s + g * g * t;
  f.inverseZZ[i] = h * h * v + j * j * s + k * k * t;
  f.inverseXY[i] = a * d * v + b * e * s + c * g * t;
  f.inverseXZ[i] = a * h * v + b * j * s + c * k * t;
  f.inverseYZ[i] = d * h * v + e * j * s + g * k * t;
}
/** Invert only the free angular inertia submatrix. The locked axes supply the reaction torque. */
export function constrainedInverse(f: TensorFields, i: number, mask: number): Symmetric3 {
  const d = [f.inertiaXX[i]!, f.inertiaYY[i]!, f.inertiaZZ[i]!],
    off = [f.inertiaXY[i]!, f.inertiaXZ[i]!, f.inertiaYZ[i]!],
    result: [number, number, number, number, number, number] = [0, 0, 0, 0, 0, 0];
  const free = [0, 1, 2].filter((k) => !(mask & (1 << k)));
  if (free.length === 1) {
    const k = free[0]!;
    if (d[k]) result[k] = 1 / d[k]!;
  }
  if (free.length === 2) {
    const a = free[0]!,
      b = free[1]!,
      j = a === 0 ? b - 1 : 2,
      v = off[j]!,
      det = d[a]! * d[b]! - v * v;
    if (det > 0) {
      result[a] = d[b]! / det;
      result[b] = d[a]! / det;
      result[3 + j] = -v / det;
    }
  }
  return result;
}
export function applyAngularImpulse3D(
  f: TensorFields & Spin,
  i: number,
  x: number,
  y: number,
  z: number,
): void {
  if (f.angularLock?.[i]) {
    const m = constrainedInverse(f, i, f.angularLock[i]!);
    f.wx[i] = f.wx[i]! + m[0] * x + m[3] * y + m[4] * z;
    f.wy[i] = f.wy[i]! + m[3] * x + m[1] * y + m[5] * z;
    f.wz[i] = f.wz[i]! + m[4] * x + m[5] * y + m[2] * z;
    return;
  }
  f.wx[i] = f.wx[i]! + f.inverseXX[i]! * x + f.inverseXY[i]! * y + f.inverseXZ[i]! * z;
  f.wy[i] = f.wy[i]! + f.inverseXY[i]! * x + f.inverseYY[i]! * y + f.inverseYZ[i]! * z;
  f.wz[i] = f.wz[i]! + f.inverseXZ[i]! * x + f.inverseYZ[i]! * y + f.inverseZZ[i]! * z;
}
/** Bilinear form aᵀ I_world⁻¹ b, used for the rotational part of the contact Jacobian. */
export function inverseInertiaDot(
  f: TensorFields,
  i: number,
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number,
): number {
  if (f.angularLock?.[i]) {
    const m = constrainedInverse(f, i, f.angularLock[i]!);
    return (
      ax * (m[0] * bx + m[3] * by + m[4] * bz) +
      ay * (m[3] * bx + m[1] * by + m[5] * bz) +
      az * (m[4] * bx + m[5] * by + m[2] * bz)
    );
  }
  return (
    ax * (f.inverseXX[i]! * bx + f.inverseXY[i]! * by + f.inverseXZ[i]! * bz) +
    ay * (f.inverseXY[i]! * bx + f.inverseYY[i]! * by + f.inverseYZ[i]! * bz) +
    az * (f.inverseXZ[i]! * bx + f.inverseYZ[i]! * by + f.inverseZZ[i]! * bz)
  );
}
const splitAxes = [0, 1, 2, 1, 0] as const;
/** Symmetric splitting of the three principal-axis rotational energies. Each subflow preserves spatial L. */
export function predictPrincipalOrientation(
  f: Pose,
  i: number,
  frame: PrincipalInertia,
  dt: number,
  lx: number,
  ly: number,
  lz: number,
  out: Float64Array,
): void {
  let x = f.qx[i]!,
    y = f.qy[i]!,
    z = f.qz[i]!,
    w = f.qw[i]!;
  for (const axis of splitAxes) {
    const a = frame.axes[axis],
      b = frame.axes[3 + axis]!,
      c = frame.axes[6 + axis]!;
    const ux = 2 * (y * c - z * b),
      uy = 2 * (z * a - x * c),
      uz = 2 * (x * b - y * a);
    const dot =
      lx * (a + w * ux + y * uz - z * uy) +
      ly * (b + w * uy + z * ux - x * uz) +
      lz * (c + w * uz + x * uy - y * ux);
    const half = dot * frame.inverse[axis] * dt * (axis === 2 ? 0.5 : 0.25),
      s = Math.sin(half),
      co = Math.cos(half);
    const nx = x * co + s * (w * a + y * c - z * b),
      ny = y * co + s * (w * b + z * a - x * c),
      nz = z * co + s * (w * c + x * b - y * a);
    w = w * co - s * (x * a + y * b + z * c);
    x = nx;
    y = ny;
    z = nz;
  }
  const scale = 1 / Math.hypot(x, y, z, w);
  out[0] = x * scale;
  out[1] = y * scale;
  out[2] = z * scale;
  out[3] = w * scale;
}
export function driftPrincipalFrame(
  f: TensorFields & Pose & Spin,
  i: number,
  frame: PrincipalInertia,
  dt: number,
  scratch: Float64Array,
): void {
  const wx = f.wx[i]!,
    wy = f.wy[i]!,
    wz = f.wz[i]!;
  if (wx === 0 && wy === 0 && wz === 0) return;
  const lx = f.inertiaXX[i]! * wx + f.inertiaXY[i]! * wy + f.inertiaXZ[i]! * wz;
  const ly = f.inertiaXY[i]! * wx + f.inertiaYY[i]! * wy + f.inertiaYZ[i]! * wz;
  const lz = f.inertiaXZ[i]! * wx + f.inertiaYZ[i]! * wy + f.inertiaZZ[i]! * wz;
  predictPrincipalOrientation(f, i, frame, dt, lx, ly, lz, scratch);
  f.qx[i] = scratch[0]!;
  f.qy[i] = scratch[1]!;
  f.qz[i] = scratch[2]!;
  f.qw[i] = scratch[3]!;
  updateWorldInertia(f, i, frame, scratch);
  f.wx[i] = f.inverseXX[i]! * lx + f.inverseXY[i]! * ly + f.inverseXZ[i]! * lz;
  f.wy[i] = f.inverseXY[i]! * lx + f.inverseYY[i]! * ly + f.inverseYZ[i]! * lz;
  f.wz[i] = f.inverseXZ[i]! * lx + f.inverseYZ[i]! * ly + f.inverseZZ[i]! * lz;
}

/** Bound the speed of q(t) for the five split rotations over [0,h]. A later axis depends on the orientation from preceding subflows. */
export function principalSweepBound(frame: PrincipalInertia, l: number, h: number): number {
  let bound = 0;
  for (const axis of splitAxes) {
    const max = l * frame.inverse[axis] * (axis === 2 ? 1 : 0.5);
    bound = (1 + h * max) * bound + max;
  }
  return bound;
}

/** World-point inverse mass W + [r]× I⁻¹ [r]×ᵀ. Translational locks remove only the corresponding diagonal contribution. */
export function pointInverseMass3D(
  w: number,
  inertia: Symmetric3,
  arm: Vector3,
  lock = 0,
): Symmetric3 {
  const [x, y, z] = arm,
    a = Symmetric3.apply(inertia, [0, z, -y]),
    b = Symmetric3.apply(inertia, [-z, 0, x]),
    c = Symmetric3.apply(inertia, [y, -x, 0]);
  return [
    (lock & 1 ? 0 : w) + z * a[1] - y * a[2],
    (lock & 2 ? 0 : w) - z * b[0] + x * b[2],
    (lock & 4 ? 0 : w) + y * c[0] - x * c[1],
    z * b[1] - y * b[2],
    z * c[1] - y * c[2],
    -z * c[0] + x * c[2],
  ];
}
