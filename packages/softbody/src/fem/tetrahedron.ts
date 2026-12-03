import {
  Matrix3,
  PolarRotation,
  Vector3,
  checkVector,
  principalAxes,
  type Symmetric3,
} from "@ningy/physics-math";
export type Tet = readonly [number, number, number, number];
export type TetPoints = readonly [Vector3, Vector3, Vector3, Vector3];
export function tetMatrix(points: ArrayLike<number>, out: Float64Array): void {
  for (let axis = 0; axis < 3; axis++) {
    const base = points[axis]!;
    for (let j = 1; j < 4; j++) out[3 * axis + j - 1] = points[3 * j + axis]! - base;
  }
}
export function product(
  a: ArrayLike<number>,
  b: ArrayLike<number>,
  out: Float64Array,
  transposeRight = false,
): void {
  for (let r = 0; r < 3; r++)
    for (let c = 0; c < 3; c++) {
      let value = 0;
      for (let k = 0; k < 3; k++)
        value += a[3 * r + k]! * b[transposeRight ? 3 * c + k : 3 * k + c]!;
      out[3 * r + c] = value;
    }
}
export function determinant(a: ArrayLike<number>): number {
  return (
    a[0]! * (a[4]! * a[8]! - a[5]! * a[7]!) -
    a[1]! * (a[3]! * a[8]! - a[5]! * a[6]!) +
    a[2]! * (a[3]! * a[7]! - a[4]! * a[6]!)
  );
}
function cofactors(a: ArrayLike<number>, c: Float64Array): void {
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) {
      const u = (i + 1) % 3,
        v = (i + 2) % 3,
        s = (j + 1) % 3,
        t = (j + 2) % 3;
      c[3 * i + j] = a[3 * u + s]! * a[3 * v + t]! - a[3 * u + t]! * a[3 * v + s]!;
    }
}
function inverted(a: ArrayLike<number>, out: Float64Array): void {
  const m = Array.from(a) as unknown as Matrix3;
  out.set(Matrix3.inverse(m));
}
/** Material edges in columns; inverse gradients and rest volume are built once per element. */
export class TetRest {
  readonly dm = new Float64Array(9);
  readonly inverse = new Float64Array(9);
  readonly volume: number;
  constructor(points: TetPoints) {
    for (const p of points) checkVector(p, 3, "rest vertex");
    tetMatrix(points.flat(), this.dm);
    const det = determinant(this.dm);
    if (!(det > 0) || !Number.isFinite(det))
      throw new RangeError("Tetrahedron requires positive rest orientation");
    inverted(this.dm, this.inverse);
    this.volume = det / 6;
  }
  /** Volume-preserving creep in the material principal-stretch frame. */
  flow(f: Float64Array, r: Float64Array, amount: number): void {
    const rt: Matrix3 = [r[0]!, r[3]!, r[6]!, r[1]!, r[4]!, r[7]!, r[2]!, r[5]!, r[8]!],
      u = new Float64Array(9);
    product(rt, f, u);
    const sym: Symmetric3 = [
        u[0]!,
        u[4]!,
        u[8]!,
        0.5 * (u[1]! + u[3]!),
        0.5 * (u[2]! + u[6]!),
        0.5 * (u[5]! + u[7]!),
      ],
      axes = principalAxes(sym);
    if (axes.values[0] <= 1e-8) return;
    const logs = axes.values.map(Math.log),
      mean = (logs[0]! + logs[1]! + logs[2]!) / 3,
      stretch = logs.map((x) => Math.exp(amount * (x - mean)));
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++) {
        let n = 0;
        for (let k = 0; k < 3; k++)
          n += axes.axes[3 * i + k]! * stretch[k]! * axes.axes[3 * j + k]!;
        u[3 * i + j] = n;
      }
    const next = new Float64Array(9);
    product(u, this.dm, next);
    inverted(next, this.inverse);
    this.dm.set(next);
  }
  restore(dm: readonly number[]): void {
    checkVector(dm, 9, "plastic rest basis");
    if (Math.abs(determinant(dm) / 6 - this.volume) > this.volume * 1e-7)
      throw new RangeError("Plastic rest volume mismatch");
    inverted(dm, this.inverse);
    this.dm.set(dm);
  }
}
/** Reusable element workspace. Four output force triples sum to zero by construction. */
export class TetraElasticity {
  readonly f = new Float64Array(9);
  readonly rotation = new Float64Array(9);
  readonly cofactor = new Float64Array(9);
  readonly derivative = new Float64Array(9);
  readonly gradients = new Float64Array(12);
  private readonly ds = new Float64Array(9);
  private readonly h = new Float64Array(9);
  private readonly polar = new PolarRotation();
  jacobian = 1;
  strain = 0;
  energy = 0;
  evaluate(rest: TetRest, positions: ArrayLike<number>, young: number, poisson: number): void {
    tetMatrix(positions, this.ds);
    product(this.ds, rest.inverse, this.f);
    this.polar.extract(this.f, this.rotation);
    this.jacobian = determinant(this.f);
    cofactors(this.f, this.cofactor);
    const mu = young / (2 * (1 + poisson)),
      lambda = (young * poisson) / ((1 + poisson) * (1 - 2 * poisson)),
      j = this.jacobian;
    let s = 0;
    for (let i = 0; i < 9; i++) {
      const d = this.f[i]! - this.rotation[i]!;
      s += d * d;
      this.derivative[i] = 2 * mu * d + lambda * (j - 1) * this.cofactor[i]!;
    }
    this.strain = Math.sqrt(s);
    this.energy = rest.volume * (mu * s + 0.5 * lambda * (j - 1) ** 2);
    this.nodalGradients(this.derivative, rest.inverse, -rest.volume);
  }
  kinematics(rest: TetRest, positions: ArrayLike<number>): void {
    tetMatrix(positions, this.ds);
    product(this.ds, rest.inverse, this.f);
    this.jacobian = determinant(this.f);
    cofactors(this.f, this.cofactor);
  }
  /** Map ∂C/∂F back to four nodal derivatives using linear shape functions. */
  nodalGradients(derivative: ArrayLike<number>, inverse: ArrayLike<number>, factor = 1): void {
    product(derivative, inverse, this.h, true);
    for (let r = 0; r < 3; r++) {
      let sum = 0;
      for (let n = 1; n < 4; n++) {
        const g = factor * this.h[3 * r + n - 1]!;
        this.gradients[3 * n + r] = g;
        sum += g;
      }
      this.gradients[r] = -sum;
    }
  }
}
export function elasticTetrahedron(
  rest: TetPoints,
  current: TetPoints,
  young: number,
  poisson: number,
) {
  if (!(young >= 0) || !Number.isFinite(young) || !(poisson >= 0 && poisson < 0.5))
    throw new RangeError("Invalid elastic modulus or Poisson ratio");
  for (const p of current) checkVector(p, 3, "current vertex");
  const k = new TetraElasticity();
  k.evaluate(new TetRest(rest), current.flat(), young, poisson);
  return {
    energy: k.energy,
    strain: k.strain,
    volumeRatio: k.jacobian,
    forces: Array.from(
      { length: 4 },
      (_, i) => [k.gradients[3 * i]!, k.gradients[3 * i + 1]!, k.gradients[3 * i + 2]!] as Vector3,
    ),
  };
}
