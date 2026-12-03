/**
 * Right-hand side of `dy/dt = f(t, y)`: writes the derivative at `(t, y)`
 * into `out`. It must not keep references to `y` or `out`.
 */
export type Derivative = (t: number, y: Float64Array, out: Float64Array) => void;

/**
 * Explicit fixed-step ODE integrators over flat state vectors. Each owns the
 * scratch arrays its stages need, sized once for the state dimension, so a
 * step performs no allocation. They serve particles, reference solutions in
 * numerical tests and user force models; rigid bodies use the specialised
 * kernels in the dynamics package.
 */
export interface OdeIntegrator {
  readonly order: number;
  /** Advances `y` in place from `t` to `t + dt`. */
  step(f: Derivative, t: number, y: Float64Array, dt: number): void;
}

/** Forward Euler, first order. */
export class ExplicitEuler implements OdeIntegrator {
  readonly order = 1;
  private readonly k: Float64Array;

  constructor(dimension: number) {
    this.k = new Float64Array(dimension);
  }

  step(f: Derivative, t: number, y: Float64Array, dt: number): void {
    f(t, y, this.k);
    for (let i = 0; i < y.length; i++) y[i] = y[i]! + dt * this.k[i]!;
  }
}

/** Explicit midpoint (RK2), second order. */
export class Midpoint implements OdeIntegrator {
  readonly order = 2;
  private readonly k: Float64Array;
  private readonly mid: Float64Array;

  constructor(dimension: number) {
    this.k = new Float64Array(dimension);
    this.mid = new Float64Array(dimension);
  }

  step(f: Derivative, t: number, y: Float64Array, dt: number): void {
    const { k, mid } = this;
    f(t, y, k);
    for (let i = 0; i < y.length; i++) mid[i] = y[i]! + 0.5 * dt * k[i]!;
    f(t + 0.5 * dt, mid, k);
    for (let i = 0; i < y.length; i++) y[i] = y[i]! + dt * k[i]!;
  }
}

/** Classical fourth-order Runge–Kutta. */
export class RungeKutta4 implements OdeIntegrator {
  readonly order = 4;
  private readonly k1: Float64Array;
  private readonly k2: Float64Array;
  private readonly k3: Float64Array;
  private readonly k4: Float64Array;
  private readonly stage: Float64Array;

  constructor(dimension: number) {
    this.k1 = new Float64Array(dimension);
    this.k2 = new Float64Array(dimension);
    this.k3 = new Float64Array(dimension);
    this.k4 = new Float64Array(dimension);
    this.stage = new Float64Array(dimension);
  }

  step(f: Derivative, t: number, y: Float64Array, dt: number): void {
    const { k1, k2, k3, k4, stage } = this;
    const n = y.length;
    const h = 0.5 * dt;
    f(t, y, k1);
    for (let i = 0; i < n; i++) stage[i] = y[i]! + h * k1[i]!;
    f(t + h, stage, k2);
    for (let i = 0; i < n; i++) stage[i] = y[i]! + h * k2[i]!;
    f(t + h, stage, k3);
    for (let i = 0; i < n; i++) stage[i] = y[i]! + dt * k3[i]!;
    f(t + dt, stage, k4);
    const sixth = dt / 6;
    for (let i = 0; i < n; i++) {
      y[i] = y[i]! + sixth * (k1[i]! + 2 * k2[i]! + 2 * k3[i]! + k4[i]!);
    }
  }
}

/**
 * Acceleration of a second-order system: writes `a(t, x)` into `out`.
 * Velocity-independent forces only, which is what makes the schemes below
 * symplectic.
 */
export type Acceleration = (t: number, x: Float64Array, out: Float64Array) => void;

/**
 * Semi-implicit (symplectic) Euler: v ← v + dt·a(x); x ← x + dt·v.
 * First order but energy-bounded for conservative systems; the update order
 * used by impulse-based rigid body solvers.
 */
export class SemiImplicitEuler {
  private readonly a: Float64Array;

  constructor(dimension: number) {
    this.a = new Float64Array(dimension);
  }

  step(acceleration: Acceleration, t: number, x: Float64Array, v: Float64Array, dt: number): void {
    acceleration(t, x, this.a);
    for (let i = 0; i < x.length; i++) {
      v[i] = v[i]! + dt * this.a[i]!;
      x[i] = x[i]! + dt * v[i]!;
    }
  }
}

/**
 * Velocity Verlet, second order and symplectic. Keeps the acceleration of
 * the previous step, so each step costs one evaluation after the first.
 */
export class VelocityVerlet {
  private readonly a: Float64Array;
  private hasAcceleration = false;

  constructor(dimension: number) {
    this.a = new Float64Array(dimension);
  }

  /** Forgets the cached acceleration, e.g. after the state was set externally. */
  reset(): void {
    this.hasAcceleration = false;
  }

  step(acceleration: Acceleration, t: number, x: Float64Array, v: Float64Array, dt: number): void {
    const a = this.a;
    const n = x.length;
    if (!this.hasAcceleration) {
      acceleration(t, x, a);
      this.hasAcceleration = true;
    }
    for (let i = 0; i < n; i++) {
      v[i] = v[i]! + 0.5 * dt * a[i]!;
      x[i] = x[i]! + dt * v[i]!;
    }
    acceleration(t + dt, x, a);
    for (let i = 0; i < n; i++) v[i] = v[i]! + 0.5 * dt * a[i]!;
  }
}
