import { Vector2, Vector3, type Quaternion } from "../vector/vector.js";
import type { Matrix4 } from "../matrix/matrices.js";
import { rotateVector, unitQuaternion } from "../quaternion/rotation.js";
export function multiplyQuaternion(a: Quaternion, b: Quaternion): Quaternion {
  const [x, y, z, w] = a,
    [i, j, k, l] = b;
  return [
    w * i + x * l + y * k - z * j,
    w * j + y * l + z * i - x * k,
    w * k + z * l + x * j - y * i,
    w * l - x * i - y * j - z * k,
  ];
}
export function conjugate(q: Quaternion): Quaternion {
  return [-q[0], -q[1], -q[2], q[3]];
}
export function axisAngle(axis: Vector3, angle: number): Quaternion {
  if (!Number.isFinite(angle)) throw new RangeError("Invalid rotation angle");
  const u = Vector3.normalize(axis),
    h = angle * 0.5,
    s = Math.sin(h);
  return [u[0] * s, u[1] * s, u[2] * s, Math.cos(h)];
}
/** Shortest-arc interpolation of unit orientations. */
export function slerp(a: Quaternion, b: Quaternion, t: number): Quaternion {
  let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sign = dot < 0 ? -1 : 1;
  dot = Math.min(1, Math.abs(dot));
  let s = 1 - t,
    u = t;
  if (dot < 1 - 1e-10) {
    const angle = Math.acos(dot),
      inv = 1 / Math.sin(angle);
    s = Math.sin((1 - t) * angle) * inv;
    u = Math.sin(t * angle) * inv;
  }
  u *= sign;
  return unitQuaternion([
    s * a[0] + u * b[0],
    s * a[1] + u * b[1],
    s * a[2] + u * b[2],
    s * a[3] + u * b[3],
  ]);
}
/** Write three consecutive world axes of a unit quaternion into a nine-element buffer. */
export function writeQuaternionAxes(
  x: number,
  y: number,
  z: number,
  w: number,
  out: Float64Array,
): void {
  out[0] = 1 - 2 * (y * y + z * z);
  out[1] = 2 * (x * y + w * z);
  out[2] = 2 * (x * z - w * y);
  out[3] = 2 * (x * y - w * z);
  out[4] = 1 - 2 * (x * x + z * z);
  out[5] = 2 * (y * z + w * x);
  out[6] = 2 * (x * z + w * y);
  out[7] = 2 * (y * z - w * x);
  out[8] = 1 - 2 * (x * x + y * y);
}
export interface Transform2D {
  readonly position: Vector2;
  readonly angle: number;
}
export const Transform2D = {
  point(t: Transform2D, p: Vector2): Vector2 {
    const v = Vector2.rotate(p, t.angle);
    return [t.position[0] + v[0], t.position[1] + v[1]];
  },
  compose(parent: Transform2D, local: Transform2D): Transform2D {
    return {
      position: Transform2D.point(parent, local.position),
      angle: parent.angle + local.angle,
    };
  },
  inverse(t: Transform2D): Transform2D {
    return {
      angle: -t.angle,
      position: Vector2.rotate([-t.position[0], -t.position[1]], -t.angle),
    };
  },
};
export interface Transform3D {
  readonly position: Vector3;
  readonly orientation: Quaternion;
}
export const Transform3D = {
  point(t: Transform3D, p: Vector3): Vector3 {
    const v = rotateVector(t.orientation, p);
    return [t.position[0] + v[0], t.position[1] + v[1], t.position[2] + v[2]];
  },
  compose(parent: Transform3D, local: Transform3D): Transform3D {
    return {
      position: Transform3D.point(parent, local.position),
      orientation: unitQuaternion(multiplyQuaternion(parent.orientation, local.orientation)),
    };
  },
  inverse(t: Transform3D): Transform3D {
    const q = conjugate(t.orientation);
    return {
      orientation: q,
      position: rotateVector(q, [-t.position[0], -t.position[1], -t.position[2]]),
    };
  },
  matrix(t: Transform3D): Matrix4 {
    const u = new Float64Array(9);
    writeQuaternionAxes(...t.orientation, u);
    return [
      u[0]!,
      u[3]!,
      u[6]!,
      t.position[0],
      u[1]!,
      u[4]!,
      u[7]!,
      t.position[1],
      u[2]!,
      u[5]!,
      u[8]!,
      t.position[2],
      0,
      0,
      0,
      1,
    ];
  },
  /** Packed triples. Overlapping input and output views are traversed in a safe direction. */
  batch(t: Transform3D, input: Float64Array, out: Float64Array = input): Float64Array {
    if (input.length % 3 || out.length < input.length)
      throw new RangeError("Invalid packed point dimensions");
    const backwards =
      input.buffer === out.buffer &&
      out.byteOffset > input.byteOffset &&
      out.byteOffset < input.byteOffset + input.byteLength;
    const u = new Float64Array(9);
    writeQuaternionAxes(...t.orientation, u);
    const stop = backwards ? -3 : input.length,
      step = backwards ? -3 : 3;
    for (let i = backwards ? input.length - 3 : 0; i !== stop; i += step) {
      const x = input[i]!,
        y = input[i + 1]!,
        z = input[i + 2]!;
      out[i] = u[0]! * x + u[3]! * y + u[6]! * z + t.position[0];
      out[i + 1] = u[1]! * x + u[4]! * y + u[7]! * z + t.position[1];
      out[i + 2] = u[2]! * x + u[5]! * y + u[8]! * z + t.position[2];
    }
    return out;
  },
};
export function orthonormalBasis(direction: Vector3): readonly [Vector3, Vector3, Vector3] {
  const n = Vector3.normalize(direction),
    u = Vector3.normalize(Math.abs(n[0]) > Math.abs(n[2]) ? [-n[1], n[0], 0] : [0, -n[2], n[1]]);
  return [u, Vector3.cross(n, u), n];
}
/** Sample a uniform unit sphere with a caller-owned uniform [0,1) random stream. */
export function randomDirection3D(random: () => number): Vector3 {
  const z = 2 * random() - 1,
    angle = 2 * Math.PI * random(),
    r = Math.sqrt(1 - z * z);
  return [r * Math.cos(angle), r * Math.sin(angle), z];
}
export function randomDirection2D(random: () => number): Vector2 {
  const angle = 2 * Math.PI * random();
  return [Math.cos(angle), Math.sin(angle)];
}
