export interface RootOptions {
  readonly tolerance?: number;
  readonly relativeTolerance?: number;
  readonly maxIterations?: number;
  readonly derivative?: (x: number) => number;
}
/** Bracketed bisection, optionally accelerated by safeguarded Newton steps. */
export function bracketedRoot(
  fn: (x: number) => number,
  lower: number,
  upper: number,
  options: RootOptions = {},
) {
  const tol = options.tolerance ?? 1e-12,
    rel = options.relativeTolerance ?? 1e-12,
    max = options.maxIterations ?? 128;
  if (
    !Number.isFinite(lower) ||
    !Number.isFinite(upper) ||
    !(upper > lower) ||
    !(tol > 0) ||
    !Number.isFinite(tol) ||
    !(rel >= 0) ||
    !Number.isFinite(rel) ||
    !Number.isInteger(max) ||
    max < 1
  )
    throw new RangeError("Invalid root solver parameters");
  const evalAt = (x: number) => {
    const f = fn(x);
    if (!Number.isFinite(f)) throw new RangeError("Nonfinite function value");
    return f;
  };
  let a = lower,
    b = upper,
    fa = evalAt(a);
  const fb = evalAt(b);
  if (fa === 0) return { root: a, value: fa, iterations: 0 };
  if (fb === 0) return { root: b, value: fb, iterations: 0 };
  if (Math.sign(fa) === Math.sign(fb)) throw new RangeError("Root is not bracketed");
  let x = 0.5 * a + 0.5 * b;
  for (let i = 1; i <= max; i++) {
    const value = evalAt(x);
    if (value === 0 || b - a <= tol + rel * Math.abs(x) || x === a || x === b)
      return { root: x, value, iterations: i };
    if (Math.sign(value) === Math.sign(fa)) {
      a = x;
      fa = value;
    } else b = x;
    const derivative = options.derivative?.(x),
      next = derivative ? x - value / derivative : NaN;
    x = next > a + 0.1 * (b - a) && next < b - 0.1 * (b - a) ? next : 0.5 * a + 0.5 * b;
  }
  throw new Error("Root solve did not converge");
}
