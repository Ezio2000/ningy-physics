import type { QuaternionLike, Vector3Like } from "../vector/vector-like.js";
import type { Vector3 } from "../vector/vector3.js";

/**
 * 4×4 matrix stored column-major in a `Float64Array`, matching the layout
 * graphics APIs expect when exporting debug transforms. Physics computation
 * uses {@link Matrix3} and transforms; this type exists for interoperability.
 */
export class Matrix4 {
  readonly elements = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);

  identity(): this {
    this.elements.set([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
    return this;
  }

  /** Element at `row`, `column`. */
  get(row: number, column: number): number {
    return this.elements[column * 4 + row]!;
  }

  /** Affine transform `T * R * S`. */
  compose(position: Vector3Like, rotation: QuaternionLike, scale: Vector3Like): this {
    const { x, y, z, w } = rotation;
    const e = this.elements;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;
    e[0] = (1 - (yy + zz)) * scale.x;
    e[1] = (xy + wz) * scale.x;
    e[2] = (xz - wy) * scale.x;
    e[3] = 0;
    e[4] = (xy - wz) * scale.y;
    e[5] = (1 - (xx + zz)) * scale.y;
    e[6] = (yz + wx) * scale.y;
    e[7] = 0;
    e[8] = (xz + wy) * scale.z;
    e[9] = (yz - wx) * scale.z;
    e[10] = (1 - (xx + yy)) * scale.z;
    e[11] = 0;
    e[12] = position.x;
    e[13] = position.y;
    e[14] = position.z;
    e[15] = 1;
    return this;
  }

  /** `this = a * b`. */
  multiplyMatrices(a: Matrix4, b: Matrix4): this {
    const ae = a.elements;
    const be = b.elements;
    const result = SCRATCH;
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        let sum = 0;
        for (let k = 0; k < 4; k++) sum += ae[k * 4 + r]! * be[c * 4 + k]!;
        result[c * 4 + r] = sum;
      }
    }
    this.elements.set(result);
    return this;
  }

  /** Applies the matrix to point `p` (w = 1) with perspective division. */
  transformPoint(p: Vector3Like, out: Vector3): Vector3 {
    const e = this.elements;
    const w = e[3]! * p.x + e[7]! * p.y + e[11]! * p.z + e[15]!;
    const inv = 1 / w;
    return out.set(
      (e[0]! * p.x + e[4]! * p.y + e[8]! * p.z + e[12]!) * inv,
      (e[1]! * p.x + e[5]! * p.y + e[9]! * p.z + e[13]!) * inv,
      (e[2]! * p.x + e[6]! * p.y + e[10]! * p.z + e[14]!) * inv,
    );
  }
}

const SCRATCH = new Float64Array(16);
