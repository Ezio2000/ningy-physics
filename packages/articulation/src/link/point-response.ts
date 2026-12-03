import { checkVector, type Vector3 } from "@ningy/physics-math";

/** Linearized map at one link point. Prepare again after changing the generalized pose. */
export class ArticulatedPoint {
  private readonly jacobian: Float64Array;
  private readonly rows: readonly Float64Array[];
  private readonly response: readonly Float64Array[];
  private readonly delta: Float64Array;
  private readonly mobility = new Float64Array(9);
  constructor(
    private readonly velocity: Float64Array,
    private readonly write: (link: number | string, local: Vector3, jacobian: Float64Array) => void,
    private readonly inverse: (load: Float64Array, out: Float64Array) => void,
    private readonly move: (delta: Float64Array) => void,
  ) {
    const n = velocity.length;
    this.jacobian = new Float64Array(3 * n);
    this.rows = [0, 1, 2].map((i) => this.jacobian.subarray(i * n, (i + 1) * n));
    this.response = [0, 1, 2].map(() => new Float64Array(n));
    this.delta = new Float64Array(n);
  }
  /** Prepare K = J M⁻¹ Jᵀ. Each ABA backsolve supplies a column for a unit world impulse. */
  prepare(link: number | string, local: Vector3): this {
    checkVector(local, 3, "link-local contact point");
    this.write(link, local, this.jacobian);
    for (let c = 0; c < 3; c++) {
      const out = this.response[c]!;
      this.inverse(this.rows[c]!, out);
      for (let r = 0; r < 3; r++) this.mobility[r * 3 + c] = this.dot(this.rows[r]!, out);
    }
    return this;
  }
  private dot(a: Float64Array, b: Float64Array): number {
    let sum = 0;
    for (let i = 0; i < a.length; i++) sum += a[i]! * b[i]!;
    return sum;
  }
  getVelocity(): Vector3 {
    return [
      this.dot(this.rows[0]!, this.velocity),
      this.dot(this.rows[1]!, this.velocity),
      this.dot(this.rows[2]!, this.velocity),
    ];
  }
  inverseMassAlong(axis: Vector3): number {
    const [x, y, z] = axis,
      k = this.mobility;
    return (
      x * (k[0]! * x + k[1]! * y + k[2]! * z) +
      y * (k[3]! * x + k[4]! * y + k[5]! * z) +
      z * (k[6]! * x + k[7]! * y + k[8]! * z)
    );
  }
  private writeDelta(p: Vector3): void {
    checkVector(p, 3, "point impulse");
    const [x, y, z] = p,
      a = this.response[0]!,
      b = this.response[1]!,
      c = this.response[2]!;
    for (let i = 0; i < this.delta.length; i++) this.delta[i] = a[i]! * x + b[i]! * y + c[i]! * z;
  }
  applyImpulse(p: Vector3): void {
    this.writeDelta(p);
    for (let i = 0; i < this.delta.length; i++)
      this.velocity[i] = this.velocity[i]! + this.delta[i]!;
  }
  /** Retract generalized positions with a split correction while keeping kinetic velocities fixed. */
  applyPositionImpulse(p: Vector3): void {
    this.writeDelta(p);
    this.move(this.delta);
  }
}
