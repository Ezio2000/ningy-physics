import { Matrix3, type Matrix3 as Matrix } from "../matrix/matrices.js";
import { checkVector, type Vector3 } from "../vector/vector.js";
/** Symmetric matrix packed as [xx, yy, zz, xy, xz, yz]. */
export type Symmetric3 = readonly [number, number, number, number, number, number];
export const Symmetric3 = {
  matrix(t: Symmetric3): Matrix {
    return [t[0], t[3], t[4], t[3], t[1], t[5], t[4], t[5], t[2]];
  },
  apply(t: Symmetric3, v: Vector3): Vector3 {
    return [
      t[0] * v[0] + t[3] * v[1] + t[4] * v[2],
      t[3] * v[0] + t[1] * v[1] + t[5] * v[2],
      t[4] * v[0] + t[5] * v[1] + t[2] * v[2],
    ];
  },
};
/** Cyclic Jacobi diagonalization. Columns of axes are a right-handed basis in ascending eigenvalue order. */
export function principalAxes(t: Symmetric3): { values: Vector3; axes: Matrix } {
  checkVector(t, 6, "tensor");
  const scale = Math.max(...t.map(Math.abs));
  if (scale === 0) return { values: [0, 0, 0], axes: Matrix3.identity() };
  const a = Float64Array.from(Symmetric3.matrix(t), (x) => x / scale),
    u = Float64Array.from(Matrix3.identity());
  for (let pass = 0; pass < 24; pass++) {
    let changed = false;
    for (let p = 0; p < 2; p++)
      for (let q = p + 1; q < 3; q++) {
        const off = a[3 * p + q]!,
          pp = a[3 * p + p]!,
          qq = a[3 * q + q]!;
        if (Math.abs(off) <= Number.EPSILON * Math.max(Math.abs(pp), Math.abs(qq))) continue;
        const tau = (qq - pp) / (2 * off),
          slope = (tau >= 0 ? 1 : -1) / (Math.abs(tau) + Math.hypot(1, tau)),
          c = 1 / Math.hypot(1, slope),
          s = slope * c;
        a[3 * p + p] = pp - slope * off;
        a[3 * q + q] = qq + slope * off;
        a[3 * p + q] = 0;
        a[3 * q + p] = 0;
        for (let k = 0; k < 3; k++) {
          if (k !== p && k !== q) {
            const v = a[3 * k + p]!,
              w = a[3 * k + q]!;
            a[3 * p + k] = a[3 * k + p] = c * v - s * w;
            a[3 * q + k] = a[3 * k + q] = s * v + c * w;
          }
          const v = u[3 * k + p]!,
            w = u[3 * k + q]!;
          u[3 * k + p] = c * v - s * w;
          u[3 * k + q] = s * v + c * w;
        }
        changed = true;
      }
    if (!changed) break;
  }
  const indices = [0, 1, 2].sort((i, j) => a[4 * i]! - a[4 * j]!);
  const [i, j, k] = indices as [number, number, number];
  const x: Vector3 = [u[i]!, u[3 + i]!, u[6 + i]!],
    y: Vector3 = [u[j]!, u[3 + j]!, u[6 + j]!];
  const z: Vector3 = [
    x[1] * y[2] - x[2] * y[1],
    x[2] * y[0] - x[0] * y[2],
    x[0] * y[1] - x[1] * y[0],
  ];
  return {
    values: [scale * a[4 * i]!, scale * a[4 * j]!, scale * a[4 * k]!],
    axes: [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]],
  };
}
