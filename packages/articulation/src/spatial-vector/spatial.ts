import {
  parallelAxis3D,
  validateMassProperties,
  type MassProperties3D,
} from "@ningy/physics-dynamics";
import { Symmetric3, Transform3D } from "@ningy/physics-math";
/** Spatial motions contain angular then linear velocity. Dual forces contain moment then force. */
export type SpatialVector = readonly [number, number, number, number, number, number];
export function crossMotion(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const x = a[0]!,
    y = a[1]!,
    z = a[2]!,
    u = a[3]!,
    v = a[4]!,
    w = a[5]!,
    i = b[0]!,
    j = b[1]!,
    k = b[2]!,
    l = b[3]!,
    m = b[4]!,
    n = b[5]!;
  out[0] = y * k - z * j;
  out[1] = z * i - x * k;
  out[2] = x * j - y * i;
  out[3] = y * n - z * m + v * k - w * j;
  out[4] = z * l - x * n + w * i - u * k;
  out[5] = x * m - y * l + u * j - v * i;
}
export function crossForce(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const x = a[0]!,
    y = a[1]!,
    z = a[2]!,
    u = a[3]!,
    v = a[4]!,
    w = a[5]!,
    i = b[0]!,
    j = b[1]!,
    k = b[2]!,
    l = b[3]!,
    m = b[4]!,
    n = b[5]!;
  out[0] = y * k - z * j + v * n - w * m;
  out[1] = z * i - x * k + w * l - u * n;
  out[2] = x * j - y * i + u * m - v * l;
  out[3] = y * n - z * m;
  out[4] = z * l - x * n;
  out[5] = x * m - y * l;
}
/** Write X such that child motion = X parent motion, and parent wrench = Xᵀ child wrench. */
export function writeMotionTransform(
  axes: ArrayLike<number>,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
): void {
  for (let r = 0; r < 3; r++) {
    const i = 3 * r,
      at = 6 * r,
      a = axes[i]!,
      b = axes[i + 1]!,
      c = axes[i + 2]!;
    out[at] = a;
    out[at + 1] = b;
    out[at + 2] = c;
    out[at + 3] = out[at + 4] = out[at + 5] = 0;
    out[at + 18] = c * y - b * z;
    out[at + 19] = a * z - c * x;
    out[at + 20] = b * x - a * y;
    out[at + 21] = a;
    out[at + 22] = b;
    out[at + 23] = c;
  }
}
export function motionTransform(pose: Transform3D): Float64Array {
  const r = Transform3D.matrix(pose),
    out = new Float64Array(36);
  writeMotionTransform(
    [r[0], r[4], r[8], r[1], r[5], r[9], r[2], r[6], r[10]],
    ...pose.position,
    out,
  );
  return out;
}
export function spatialInertia(p: MassProperties3D): Float64Array {
  validateMassProperties(p);
  const [x, y, z] = p.center,
    m = p.mass,
    i = Symmetric3.matrix(parallelAxis3D(p.inertia, m, p.center)),
    skew = [0, -z, y, z, 0, -x, -y, x, 0],
    out = new Float64Array(36);
  for (let r = 0; r < 3; r++)
    for (let c = 0; c < 3; c++) {
      out[6 * r + c] = i[3 * r + c]!;
      out[6 * r + c + 3] = m * skew[3 * r + c]!;
      out[6 * (r + 3) + c] = -m * skew[3 * r + c]!;
      out[6 * (r + 3) + c + 3] = r === c ? m : 0;
    }
  return out;
}
/** Internal dense 6×6 kernels. Output storage is disjoint from the inputs. */
export function mul6(m: Float64Array, v: ArrayLike<number>, out: Float64Array): void {
  for (let r = 0; r < 6; r++) {
    let x = 0;
    for (let c = 0; c < 6; c++) x += m[r * 6 + c]! * v[c]!;
    out[r] = x;
  }
}
export function addTranspose6(m: Float64Array, v: ArrayLike<number>, out: Float64Array): void {
  for (let c = 0; c < 6; c++) {
    let x = 0;
    for (let r = 0; r < 6; r++) x += m[r * 6 + c]! * v[r]!;
    out[c] = out[c]! + x;
  }
}
/** Add Xᵀ I X, preserving symmetry by mirroring its upper triangle. */
export function addTransformedInertia(
  i: Float64Array,
  x: Float64Array,
  parent: Float64Array,
  scratch: Float64Array,
): void {
  for (let r = 0; r < 6; r++)
    for (let c = 0; c < 6; c++) {
      let v = 0;
      for (let k = 0; k < 6; k++) v += i[r * 6 + k]! * x[k * 6 + c]!;
      scratch[r * 6 + c] = v;
    }
  for (let r = 0; r < 6; r++)
    for (let c = r; c < 6; c++) {
      let v = 0;
      for (let k = 0; k < 6; k++) v += x[k * 6 + r]! * scratch[k * 6 + c]!;
      const sum = parent[r * 6 + c]! + v;
      parent[r * 6 + c] = sum;
      parent[c * 6 + r] = sum;
    }
}
/** Positive-definite generalized joint inertia, overwritten by its lower Cholesky factor. */
export function factorJoint(d: Float64Array, n: number): void {
  for (let i = 0; i < n; i++)
    for (let j = 0; j <= i; j++) {
      let v = d[i * n + j]!;
      for (let k = 0; k < j; k++) v -= d[i * n + k]! * d[j * n + k]!;
      if (i === j && !(v > 0)) throw new RangeError("Singular articulated joint inertia");
      d[i * n + j] = i === j ? Math.sqrt(v) : v / d[j * n + j]!;
    }
}
export function solveJoint(d: Float64Array, n: number, v: Float64Array): void {
  for (let i = 0; i < n; i++) {
    let x = v[i]!;
    for (let k = 0; k < i; k++) x -= d[i * n + k]! * v[k]!;
    v[i] = x / d[i * n + i]!;
  }
  for (let i = n - 1; i >= 0; i--) {
    let x = v[i]!;
    for (let k = i + 1; k < n; k++) x -= d[k * n + i]! * v[k]!;
    v[i] = x / d[i * n + i]!;
  }
}
