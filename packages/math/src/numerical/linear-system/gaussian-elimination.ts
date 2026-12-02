/**
 * Solves the dense `n×n` system `A x = b` by Gaussian elimination with
 * partial pivoting, which bounds element growth and is backward stable in
 * practice. Intended for small systems (block solvers, articulated chains).
 *
 * `a` is row-major (`a[row * n + col]`) and is overwritten with the
 * factorization; `b` is overwritten during elimination; the solution goes to
 * `x` (which may alias `b`). Returns false when a pivot magnitude falls to
 * `singularTolerance` or below, leaving `x` unspecified.
 */
export function solveLinearSystem(
  a: Float64Array,
  b: Float64Array,
  x: Float64Array,
  n: number,
  singularTolerance = 1e-12,
): boolean {
  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let pivotMagnitude = Math.abs(a[col * n + col]!);
    for (let row = col + 1; row < n; row++) {
      const magnitude = Math.abs(a[row * n + col]!);
      if (magnitude > pivotMagnitude) {
        pivotMagnitude = magnitude;
        pivotRow = row;
      }
    }
    if (pivotMagnitude <= singularTolerance) return false;
    if (pivotRow !== col) {
      for (let k = col; k < n; k++) {
        const t = a[col * n + k]!;
        a[col * n + k] = a[pivotRow * n + k]!;
        a[pivotRow * n + k] = t;
      }
      const t = b[col]!;
      b[col] = b[pivotRow]!;
      b[pivotRow] = t;
    }
    const pivot = a[col * n + col]!;
    for (let row = col + 1; row < n; row++) {
      const factor = a[row * n + col]! / pivot;
      if (factor === 0) continue;
      for (let k = col; k < n; k++) a[row * n + k] = a[row * n + k]! - factor * a[col * n + k]!;
      b[row] = b[row]! - factor * b[col]!;
    }
  }
  for (let row = n - 1; row >= 0; row--) {
    let sum = b[row]!;
    for (let k = row + 1; k < n; k++) sum -= a[row * n + k]! * x[k]!;
    x[row] = sum / a[row * n + row]!;
  }
  return true;
}
