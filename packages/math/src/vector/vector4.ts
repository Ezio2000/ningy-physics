/** Mutable 4D vector, used for homogeneous coordinates and packed parameters. */
export class Vector4 {
  constructor(
    public x = 0,
    public y = 0,
    public z = 0,
    public w = 0,
  ) {}

  set(x: number, y: number, z: number, w: number): this {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }

  copy(v: Vector4): this {
    return this.set(v.x, v.y, v.z, v.w);
  }

  scale(s: number): this {
    return this.set(this.x * s, this.y * s, this.z * s, this.w * s);
  }

  dot(v: Vector4): number {
    return this.x * v.x + this.y * v.y + this.z * v.z + this.w * v.w;
  }

  length(): number {
    return Math.sqrt(this.dot(this));
  }

  equals(v: Vector4, tolerance = 0): boolean {
    return (
      Math.abs(this.x - v.x) <= tolerance &&
      Math.abs(this.y - v.y) <= tolerance &&
      Math.abs(this.z - v.z) <= tolerance &&
      Math.abs(this.w - v.w) <= tolerance
    );
  }
}
