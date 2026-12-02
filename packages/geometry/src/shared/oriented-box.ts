import { checkVector, type Vector2, type Vector3 } from "@ningy/physics-math";
export interface Box2D {
  readonly kind: "box";
  readonly halfExtents: Vector2;
}
export interface Box3D {
  readonly kind: "box";
  readonly halfExtents: Vector3;
}
function validate(h: readonly number[], dimension: number): void {
  checkVector(h, dimension, "box half extents");
  for (const x of h) if (x <= 0) throw new RangeError("Box half extents must be positive");
}
export function box2D(h: Vector2): Box2D {
  validate(h, 2);
  return Object.freeze({ kind: "box", halfExtents: Object.freeze([h[0], h[1]] as const) });
}
export function box3D(h: Vector3): Box3D {
  validate(h, 3);
  return Object.freeze({ kind: "box", halfExtents: Object.freeze([h[0], h[1], h[2]] as const) });
}

/** Orientation and half extents of an OBB. Positions passed to queries are relative to its center. */
export class OrientedBox {
  readonly half: Float64Array;
  /** Three consecutive unit axes in world coordinates. */
  readonly axes = Float64Array.of(1, 0, 0, 0, 1, 0, 0, 0, 1);
  readonly dimension: 2 | 3;
  constructor(h: Vector2 | Vector3) {
    this.dimension = h.length;
    validate(h, this.dimension);
    this.half = Float64Array.of(h[0], h[1], h[2] ?? 0);
  }
  setAngle(angle: number): void {
    const c = Math.cos(angle),
      s = Math.sin(angle),
      u = this.axes;
    u[0] = c;
    u[1] = s;
    u[3] = -s;
    u[4] = c;
  }
  /** Input is a unit quaternion in xyzw order. */
  setQuaternion(x: number, y: number, z: number, w: number): void {
    const u = this.axes;
    u[0] = 1 - 2 * (y * y + z * z);
    u[1] = 2 * (x * y + w * z);
    u[2] = 2 * (x * z - w * y);
    u[3] = 2 * (x * y - w * z);
    u[4] = 1 - 2 * (x * x + z * z);
    u[5] = 2 * (y * z + w * x);
    u[6] = 2 * (x * z + w * y);
    u[7] = 2 * (y * z - w * x);
    u[8] = 1 - 2 * (x * x + y * y);
  }
  dotAxis(k: number, x: number, y: number, z: number): number {
    const a = this.axes,
      i = 3 * k;
    return a[i]! * x + a[i + 1]! * y + a[i + 2]! * z;
  }
  projectionRadius(x: number, y: number, z: number): number {
    return (
      this.half[0]! * Math.abs(this.dotAxis(0, x, y, z)) +
      this.half[1]! * Math.abs(this.dotAxis(1, x, y, z)) +
      this.half[2]! * Math.abs(this.dotAxis(2, x, y, z))
    );
  }
  dominantAxis(x: number, y: number, z: number): number {
    let best = 0,
      max = -1;
    for (let k = 0; k < this.dimension; k++) {
      const v = Math.abs(this.dotAxis(k, x, y, z));
      if (v > max) {
        max = v;
        best = k;
      }
    }
    return best;
  }
  /** Base-three feature encoding distinguishes faces, edges and vertices. */
  feature(x: number, y: number, z: number): number {
    let code = 0;
    for (let k = 0; k < this.dimension; k++) {
      const value = this.dotAxis(k, x, y, z),
        h = this.half[k]!,
        tol = h * 1e-7;
      code = code * 3 + (value >= h - tol ? 2 : value <= -h + tol ? 1 : 0);
    }
    return code;
  }
  /** Signed distance. Write outward normal and closest surface offset into six consecutive slots. */
  surface(x: number, y: number, z: number, out: Float64Array): number {
    const u = this.axes,
      h = this.half,
      a = this.dotAxis(0, x, y, z),
      b = this.dotAxis(1, x, y, z),
      c = this.dimension === 3 ? this.dotAxis(2, x, y, z) : 0;
    let i = Math.min(h[0]!, Math.max(-h[0]!, a)),
      j = Math.min(h[1]!, Math.max(-h[1]!, b)),
      k = Math.min(h[2]!, Math.max(-h[2]!, c));
    const dx = a - i,
      dy = b - j,
      dz = c - k;
    let d = Math.hypot(dx, dy, dz),
      nx: number,
      ny: number,
      nz: number;
    if (d > 0) {
      nx = dx / d;
      ny = dy / d;
      nz = dz / d;
    } else {
      const sx = h[0]! - Math.abs(a),
        sy = h[1]! - Math.abs(b),
        sz = this.dimension === 3 ? h[2]! - Math.abs(c) : Infinity;
      if (sx <= sy && sx <= sz) {
        nx = a < 0 ? -1 : 1;
        ny = nz = 0;
        i = nx * h[0]!;
        d = -sx;
      } else if (sy <= sz) {
        ny = b < 0 ? -1 : 1;
        nx = nz = 0;
        j = ny * h[1]!;
        d = -sy;
      } else {
        nz = c < 0 ? -1 : 1;
        nx = ny = 0;
        k = nz * h[2]!;
        d = -sz;
      }
    }
    for (let axis = 0; axis < 3; axis++) {
      out[axis] = nx * u[axis]! + ny * u[3 + axis]! + nz * u[6 + axis]!;
      out[axis + 3] = i * u[axis]! + j * u[3 + axis]! + k * u[6 + axis]!;
    }
    return d;
  }
  /** Slab intersection. A ray starting inside returns zero. */
  rayDistance(x: number, y: number, z: number, dx: number, dy: number, dz: number): number {
    let near = 0,
      far = Infinity;
    for (let k = 0; k < this.dimension; k++) {
      const origin = this.dotAxis(k, x, y, z),
        dir = this.dotAxis(k, dx, dy, dz),
        h = this.half[k]!;
      if (!dir) {
        if (Math.abs(origin) > h) return Infinity;
        continue;
      }
      const a = (-h - origin) / dir,
        b = (h - origin) / dir;
      near = Math.max(near, Math.min(a, b));
      far = Math.min(far, Math.max(a, b));
      if (far < near) return Infinity;
    }
    return near;
  }
  /** Incident segment or quadrilateral in winding order, in the caller's coordinate frame. */
  writeFace(
    axis: number,
    sign: number,
    x: number,
    y: number,
    z: number,
    out: Float64Array,
  ): number {
    const u = this.axes,
      h = this.half,
      k = 3 * axis;
    x += sign * h[axis]! * u[k]!;
    y += sign * h[axis]! * u[k + 1]!;
    z += sign * h[axis]! * u[k + 2]!;
    const s = this.dimension === 2 ? 1 - axis : (axis + 1) % 3,
      t = (axis + 2) % 3,
      count = this.dimension === 2 ? 2 : 4;
    for (let i = 0; i < count; i++) {
      const a = (i === 1 || i === 2 ? 1 : -1) * h[s]!,
        b = this.dimension === 2 ? 0 : (i >= 2 ? 1 : -1) * h[t]!;
      out[3 * i] = x + a * u[3 * s]! + b * u[3 * t]!;
      out[3 * i + 1] = y + a * u[3 * s + 1]! + b * u[3 * t + 1]!;
      out[3 * i + 2] = z + a * u[3 * s + 2]! + b * u[3 * t + 2]!;
    }
    return count;
  }
}
