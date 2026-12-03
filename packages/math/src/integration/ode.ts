export type Derivative = (time: number, state: Readonly<Float64Array>, out: Float64Array) => void;
function overlaps(a: ArrayBufferView, b: ArrayBufferView): boolean {
  return (
    a.buffer === b.buffer &&
    a.byteOffset < b.byteOffset + b.byteLength &&
    b.byteOffset < a.byteOffset + a.byteLength
  );
}
function timeStep(t: number, h: number) {
  if (!Number.isFinite(t) || !Number.isFinite(h))
    throw new RangeError("Invalid integration interval");
}
/** Reusable work vectors for explicit Euler and classical RK4. Derivatives must fill their output. */
export class OdeIntegrator {
  private readonly k1: Float64Array;
  private readonly k2: Float64Array;
  private readonly k3: Float64Array;
  private readonly k4: Float64Array;
  private readonly work: Float64Array;
  constructor(readonly dimension: number) {
    if (!Number.isSafeInteger(dimension) || dimension < 1)
      throw new RangeError("Invalid ODE dimension");
    this.k1 = new Float64Array(dimension);
    this.k2 = new Float64Array(dimension);
    this.k3 = new Float64Array(dimension);
    this.k4 = new Float64Array(dimension);
    this.work = new Float64Array(dimension);
  }
  step(
    method: "euler" | "rk4",
    time: number,
    h: number,
    state: Float64Array,
    f: Derivative,
    out: Float64Array = state,
  ): void {
    timeStep(time, h);
    if (
      state.length !== this.dimension ||
      out.length !== this.dimension ||
      (method !== "euler" && method !== "rk4")
    )
      throw new RangeError("Invalid ODE state or method");
    f(time, state, this.k1);
    if (method === "euler") {
      for (let i = 0; i < this.dimension; i++) this.work[i] = state[i]! + h * this.k1[i]!;
      out.set(this.work);
      return;
    }
    this.stage(state, this.k1, h * 0.5);
    f(time + h * 0.5, this.work, this.k2);
    this.stage(state, this.k2, h * 0.5);
    f(time + h * 0.5, this.work, this.k3);
    this.stage(state, this.k3, h);
    f(time + h, this.work, this.k4);
    for (let i = 0; i < this.dimension; i++)
      this.work[i] =
        state[i]! + (h / 6) * (this.k1[i]! + 2 * (this.k2[i]! + this.k3[i]!) + this.k4[i]!);
    out.set(this.work);
  }
  private stage(state: Float64Array, k: Float64Array, h: number): void {
    for (let i = 0; i < this.dimension; i++) this.work[i] = state[i]! + h * k[i]!;
  }
}
/** Position-dependent acceleration, independent position and velocity columns. */
export class SecondOrderIntegrator {
  private a: Float64Array;
  private next: Float64Array;
  private nextA: Float64Array;
  constructor(readonly dimension: number) {
    if (!Number.isSafeInteger(dimension) || dimension < 1)
      throw new RangeError("Invalid second-order dimension");
    this.a = new Float64Array(dimension);
    this.next = new Float64Array(dimension);
    this.nextA = new Float64Array(dimension);
  }
  step(
    method: "explicit-euler" | "semi-implicit-euler" | "velocity-verlet",
    t: number,
    h: number,
    x: Float64Array,
    v: Float64Array,
    acceleration: Derivative,
  ): void {
    timeStep(t, h);
    if (x.length !== this.dimension || v.length !== this.dimension || overlaps(x, v))
      throw new RangeError("Invalid second-order state");
    if (
      method !== "explicit-euler" &&
      method !== "semi-implicit-euler" &&
      method !== "velocity-verlet"
    )
      throw new RangeError("Unknown second-order method");
    acceleration(t, x, this.a);
    if (method === "velocity-verlet") {
      for (let i = 0; i < this.dimension; i++)
        this.next[i] = x[i]! + h * v[i]! + 0.5 * h * h * this.a[i]!;
      acceleration(t + h, this.next, this.nextA);
      for (let i = 0; i < this.dimension; i++)
        v[i] = v[i]! + 0.5 * h * (this.a[i]! + this.nextA[i]!);
      x.set(this.next);
      return;
    }
    for (let i = 0; i < this.dimension; i++) {
      const old = v[i]!,
        next = old + h * this.a[i]!;
      x[i] = x[i]! + h * (method === "explicit-euler" ? old : next);
      v[i] = next;
    }
  }
}
/** Fixed-step position Verlet. On return previous owns x_n and current owns x_(n+1). */
export function verletPositions(
  previous: Float64Array,
  current: Float64Array,
  acceleration: ArrayLike<number>,
  h: number,
): void {
  timeStep(0, h);
  if (
    previous.length !== current.length ||
    acceleration.length !== current.length ||
    overlaps(previous, current) ||
    (ArrayBuffer.isView(acceleration) &&
      (overlaps(acceleration, current) || overlaps(acceleration, previous)))
  )
    throw new RangeError("Invalid Verlet state");
  for (let i = 0; i < current.length; i++) {
    const now = current[i]!,
      next = now + (now - previous[i]!) + h * h * acceleration[i]!;
    previous[i] = now;
    current[i] = next;
  }
}
