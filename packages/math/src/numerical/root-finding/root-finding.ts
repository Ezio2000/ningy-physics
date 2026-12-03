/** Outcome of a bracketed root search. */
export interface RootResult {
  /** Best estimate of the root. */
  readonly root: number;
  /** Function evaluations performed. */
  readonly iterations: number;
  /** True when |f(root)| ≤ tolerance or the bracket shrank below it. */
  readonly converged: boolean;
}

/**
 * Bisection on a bracket with `f(a)` and `f(b)` of opposite sign (or zero).
 * Linear convergence, but guaranteed and branch-predictable; used as the
 * reference for faster methods.
 */
export function findRootBisection(
  f: (x: number) => number,
  a: number,
  b: number,
  tolerance: number,
  maxIterations: number,
): RootResult {
  let fa = f(a);
  // An exact root at an endpoint has no sign change around the midpoint, so
  // the loop would bisect away from it; accept it before bisecting.
  if (Math.abs(fa) <= tolerance) return { root: a, iterations: 0, converged: true };
  if (Math.abs(f(b)) <= tolerance) return { root: b, iterations: 0, converged: true };
  let lo = a;
  let hi = b;
  for (let i = 1; i <= maxIterations; i++) {
    const mid = 0.5 * (lo + hi);
    const fm = f(mid);
    if (Math.abs(fm) <= tolerance || 0.5 * (hi - lo) <= tolerance) {
      return { root: mid, iterations: i, converged: true };
    }
    if (fa < 0 === fm < 0) {
      lo = mid;
      fa = fm;
    } else {
      hi = mid;
    }
  }
  return { root: 0.5 * (lo + hi), iterations: maxIterations, converged: false };
}

/**
 * Illinois variant of regula falsi on a sign-changing bracket. Halving the
 * retained endpoint's value when the same side is kept twice restores
 * superlinear convergence (order ≈ 1.44) while keeping the bracket, which is
 * why time-of-impact solvers favour it.
 */
export function findRootIllinois(
  f: (x: number) => number,
  a: number,
  b: number,
  tolerance: number,
  maxIterations: number,
): RootResult {
  let lo = a;
  let hi = b;
  let flo = f(lo);
  let fhi = f(hi);
  let side = 0;
  for (let i = 1; i <= maxIterations; i++) {
    const denominator = fhi - flo;
    const x = denominator === 0 ? 0.5 * (lo + hi) : (lo * fhi - hi * flo) / denominator;
    const fx = f(x);
    if (Math.abs(fx) <= tolerance || Math.abs(hi - lo) <= tolerance) {
      return { root: x, iterations: i, converged: true };
    }
    if (fx < 0 === flo < 0) {
      lo = x;
      flo = fx;
      if (side === -1) fhi *= 0.5;
      side = -1;
    } else {
      hi = x;
      fhi = fx;
      if (side === 1) flo *= 0.5;
      side = 1;
    }
  }
  return { root: 0.5 * (lo + hi), iterations: maxIterations, converged: false };
}
