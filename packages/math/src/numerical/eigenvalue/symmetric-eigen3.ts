import type { Matrix3 } from "../../matrix/matrix3.js";
import type { Vector3 } from "../../vector/vector3.js";

const MAX_SWEEPS = 32;

/** Row-major working copies; module-private and never escape a call. */
const A = new Float64Array(9);
const V = new Float64Array(9);

/**
 * Eigen-decomposition of a symmetric 3×3 matrix by cyclic Jacobi rotations:
 * `A = V diag(λ) Vᵀ`.
 *
 * Each rotation zeroes one off-diagonal pair; the off-diagonal norm decreases
 * monotonically and convergence is quadratic, so a few sweeps reach double
 * precision. Jacobi is preferred to the closed-form cubic because it stays
 * accurate for repeated eigenvalues, which inertia tensors of symmetric
 * shapes produce routinely.
 *
 * Writes eigenvalues to `values` and the matching unit eigenvectors to the
 * columns of `vectors`, which form a proper rotation (det = +1). Only the
 * upper triangle of `matrix` is read. Returns the number of sweeps used.
 */
export function symmetricEigen3(matrix: Matrix3, values: Vector3, vectors: Matrix3): number {
  A.set([
    matrix.m00,
    matrix.m01,
    matrix.m02,
    matrix.m01,
    matrix.m11,
    matrix.m12,
    matrix.m02,
    matrix.m12,
    matrix.m22,
  ]);
  V.set([1, 0, 0, 0, 1, 0, 0, 0, 1]);
  const scale = Math.abs(A[0]!) + Math.abs(A[4]!) + Math.abs(A[8]!) || 1;
  let sweep = 0;
  for (; sweep < MAX_SWEEPS; sweep++) {
    const off = Math.abs(A[1]!) + Math.abs(A[2]!) + Math.abs(A[5]!);
    if (off <= scale * 1e-15) break;
    rotate(0, 1);
    rotate(0, 2);
    rotate(1, 2);
  }
  values.set(A[0]!, A[4]!, A[8]!);
  vectors.fromArray(V);
  if (vectors.determinant() < 0) {
    vectors.m02 = -vectors.m02;
    vectors.m12 = -vectors.m12;
    vectors.m22 = -vectors.m22;
  }
  return sweep;
}

/** Applies the Jacobi rotation that annihilates element (p, q) of `A`, accumulating into `V`. */
function rotate(p: number, q: number): void {
  const apq = A[p * 3 + q]!;
  if (apq === 0) return;
  const app = A[p * 4]!;
  const aqq = A[q * 4]!;
  // Smaller of the two rotation angles: t = sgn(θ)/(|θ| + √(θ²+1)), θ = (aqq − app)/(2apq).
  const theta = (aqq - app) / (2 * apq);
  const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
  const c = 1 / Math.sqrt(t * t + 1);
  const s = t * c;
  A[p * 4] = app - t * apq;
  A[q * 4] = aqq + t * apq;
  A[p * 3 + q] = 0;
  A[q * 3 + p] = 0;
  const r = 3 - p - q;
  const arp = A[r * 3 + p]!;
  const arq = A[r * 3 + q]!;
  A[r * 3 + p] = A[p * 3 + r] = c * arp - s * arq;
  A[r * 3 + q] = A[q * 3 + r] = s * arp + c * arq;
  for (let k = 0; k < 3; k++) {
    const vkp = V[k * 3 + p]!;
    const vkq = V[k * 3 + q]!;
    V[k * 3 + p] = c * vkp - s * vkq;
    V[k * 3 + q] = s * vkp + c * vkq;
  }
}
