import type { Vector2, Vector3 } from "../vector/vector.js";
import { LinearSystem } from "../numerical/linear-system.js";
export type Vector4 = readonly [number, number, number, number];
export type Matrix2 = readonly [number, number, number, number];
export type Matrix3 = readonly [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];
export type Matrix4 = readonly [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];
type Sizes = { 2: [Matrix2, Vector2]; 3: [Matrix3, Vector3]; 4: [Matrix4, Vector4] };
/** Row-major square matrices multiplying column vectors. */
function operations<N extends keyof Sizes>(n: N) {
  type M = Sizes[N][0];
  type V = Sizes[N][1];
  // Dimensions are fixed by the public constructor, including every tuple returned below.
  function matrix(entry: (r: number, c: number) => number): M {
    return Array.from({ length: n * n }, (_, i) => entry(Math.floor(i / n), i % n)) as unknown as M;
  }
  return {
    identity(): M {
      return matrix((r, c) => Number(r === c));
    },
    transpose(a: M): M {
      return matrix((r, c) => a[c * n + r]!);
    },
    multiply(a: M, b: M): M {
      return matrix((r, c) => {
        let sum = 0;
        for (let k = 0; k < n; k++) sum += a[r * n + k]! * b[k * n + c]!;
        return sum;
      });
    },
    transform(a: M, v: V): V {
      return Array.from({ length: n }, (_, r) => {
        let sum = 0;
        for (let c = 0; c < n; c++) sum += a[r * n + c]! * v[c]!;
        return sum;
      }) as unknown as V;
    },
    determinant(a: M): number {
      return LinearSystem.factor(a, n, 0)?.determinant() ?? 0;
    },
    inverse(a: M): M {
      const lu = LinearSystem.factor(a, n);
      if (!lu) throw new RangeError("Singular matrix");
      const result = new Array<number>(n * n),
        basis = new Float64Array(n),
        column = new Float64Array(n);
      for (let c = 0; c < n; c++) {
        basis[c] = 1;
        lu.solveInto(basis, column);
        for (let r = 0; r < n; r++) result[r * n + c] = column[r]!;
        basis[c] = 0;
      }
      return result as unknown as M;
    },
  };
}
export const Matrix2 = operations(2),
  Matrix3 = operations(3),
  Matrix4 = operations(4);
