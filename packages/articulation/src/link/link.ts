import {
  checkVector,
  unitQuaternion,
  Vector3,
  writeQuaternionAxes,
  type Transform3D,
} from "@ningy/physics-math";
import { type MassProperties3D } from "@ningy/physics-dynamics";
import { spatialInertia, writeMotionTransform } from "../spatial-vector/spatial.js";

export type ReducedJoint =
  | { readonly kind: "fixed" | "spherical" | "free" }
  | {
      readonly kind: "revolute" | "prismatic";
      readonly axis: Vector3;
      readonly limits?: readonly [number, number];
    };
export interface ArticulationLink {
  readonly collider?: import("./collider.js").LinkColliderOptions;
  readonly name: string;
  readonly parent: number;
  readonly joint: ReducedJoint;
  readonly frame?: Transform3D;
  readonly properties: MassProperties3D;
}
export interface JointCoordinates {
  readonly position: number;
  readonly positionSize: number;
  readonly velocity: number;
  readonly degrees: number;
}
export const identityFrame: Transform3D = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
export function jointSize(kind: ReducedJoint["kind"]): readonly [number, number] {
  switch (kind) {
    case "fixed":
      return [0, 0];
    case "revolute":
    case "prismatic":
      return [1, 1];
    case "spherical":
      return [4, 3];
    case "free":
      return [7, 6];
    default:
      throw new RangeError("Unknown reduced joint");
  }
}
/** Packed pose contains translation followed by xyzw. Inputs may alias out. */
function composePose(parent: ArrayLike<number>, local: ArrayLike<number>, out: Float64Array): void {
  const a = parent[3]!,
    b = parent[4]!,
    c = parent[5]!,
    d = parent[6]!,
    x = local[0]!,
    y = local[1]!,
    z = local[2]!,
    i = local[3]!,
    j = local[4]!,
    k = local[5]!,
    l = local[6]!;
  const tx = 2 * (b * z - c * y),
    ty = 2 * (c * x - a * z),
    tz = 2 * (a * y - b * x);
  out[0] = parent[0]! + x + d * tx + b * tz - c * ty;
  out[1] = parent[1]! + y + d * ty + c * tx - a * tz;
  out[2] = parent[2]! + z + d * tz + a * ty - b * tx;
  out[3] = d * i + a * l + b * k - c * j;
  out[4] = d * j + b * l + c * i - a * k;
  out[5] = d * k + c * l + a * j - b * i;
  out[6] = d * l - a * i - b * j - c * k;
}
export class LinkState {
  readonly degrees: number;
  readonly positionSize: number;
  readonly axis: Vector3;
  readonly rest: Float64Array;
  readonly min: number;
  readonly max: number;
  readonly inertia: Float64Array;
  readonly x = new Float64Array(36);
  readonly local = new Float64Array(7);
  readonly world = new Float64Array(7);
  readonly axes = new Float64Array(9);
  readonly s: Float64Array;
  readonly v = new Float64Array(6);
  readonly vj = new Float64Array(6);
  readonly c = new Float64Array(6);
  readonly a = new Float64Array(6);
  readonly ia = new Float64Array(36);
  readonly p = new Float64Array(6);
  readonly u: Float64Array;
  readonly w: Float64Array;
  readonly d: Float64Array;
  readonly rhs: Float64Array;
  readonly kind: ReducedJoint["kind"];
  readonly parent: number;
  readonly name: string;
  constructor(
    def: ArticulationLink,
    readonly q: number,
    readonly vOffset: number,
  ) {
    this.name = def.name;
    this.parent = def.parent;
    this.kind = def.joint.kind;
    const [positions, degrees] = jointSize(this.kind);
    this.degrees = degrees;
    this.positionSize = positions;
    const frame = def.frame ?? identityFrame;
    checkVector(frame.position, 3, "joint offset");
    this.rest = Float64Array.of(...frame.position, ...unitQuaternion(frame.orientation));
    this.inertia = spatialInertia(def.properties);
    const joint = def.joint;
    this.axis =
      joint.kind === "revolute" || joint.kind === "prismatic"
        ? Vector3.normalize(joint.axis)
        : [0, 0, 0];
    const limits = "limits" in joint ? joint.limits : undefined;
    if (limits) {
      checkVector(limits, 2, "joint limits");
      if (limits[0] > limits[1]) throw new RangeError("Reversed joint limits");
    }
    this.min = limits?.[0] ?? -Infinity;
    this.max = limits?.[1] ?? Infinity;
    this.s = new Float64Array(6 * degrees);
    this.u = new Float64Array(6 * degrees);
    this.w = new Float64Array(6 * degrees);
    this.d = new Float64Array(degrees * degrees);
    this.rhs = new Float64Array(degrees);
    if (degrees === 1) this.s.set(this.axis, this.kind === "revolute" ? 0 : 3);
    else for (let j = 0; j < degrees; j++) this.s[j * degrees + j] = 1;
  }
  updateFrame(positions: Float64Array, parent: LinkState | undefined, scratch: Float64Array): void {
    const k = this.q,
      f = scratch;
    f.fill(0);
    f[6] = 1;
    switch (this.kind) {
      case "revolute": {
        const a = positions[k]! / 2,
          s = Math.sin(a);
        f[3] = s * this.axis[0];
        f[4] = s * this.axis[1];
        f[5] = s * this.axis[2];
        f[6] = Math.cos(a);
        break;
      }
      case "prismatic": {
        const a = positions[k]!;
        for (let i = 0; i < 3; i++) f[i] = a * this.axis[i]!;
        break;
      }
      case "spherical":
        for (let i = 0; i < 4; i++) f[3 + i] = positions[k + i]!;
        break;
      case "free":
        for (let i = 0; i < 7; i++) f[i] = positions[k + i]!;
        break;
    }
    composePose(this.rest, f, this.local);
    if (parent) composePose(parent.world, this.local, this.world);
    else this.world.set(this.local);
    const t = this.local;
    writeQuaternionAxes(t[3]!, t[4]!, t[5]!, t[6]!, this.axes);
    writeMotionTransform(this.axes, t[0]!, t[1]!, t[2]!, this.x);
  }
}
/** Exponential update in child coordinates. A free joint integrates the full SE(3) twist. */
export function retract(
  link: LinkState,
  q: Float64Array,
  velocity: ArrayLike<number>,
  dt: number,
): void {
  if (link.degrees === 0) return;
  const start = link.q,
    i = link.vOffset;
  if (link.degrees === 1) {
    q[start] = Math.min(link.max, Math.max(link.min, q[start]! + dt * velocity[i]!));
    return;
  }
  const wx = velocity[i]!,
    wy = velocity[i + 1]!,
    wz = velocity[i + 2]!,
    speed = Math.hypot(wx, wy, wz),
    theta = speed * dt;
  const qAt = start + (link.kind === "free" ? 3 : 0),
    x = q[qAt]!,
    y = q[qAt + 1]!,
    z = q[qAt + 2]!,
    w = q[qAt + 3]!;
  if (link.kind === "free") {
    const vx = velocity[i + 3]!,
      vy = velocity[i + 4]!,
      vz = velocity[i + 5]!,
      tx = wy * vz - wz * vy,
      ty = wz * vx - wx * vz,
      tz = wx * vy - wy * vx;
    const a =
        Math.abs(theta) < 1e-4
          ? dt * dt * (0.5 - (theta * theta) / 24)
          : (1 - Math.cos(theta)) / (speed * speed),
      b =
        Math.abs(theta) < 1e-4
          ? dt ** 3 * (1 / 6 - (theta * theta) / 120)
          : (theta - Math.sin(theta)) / speed ** 3;
    const px = dt * vx + a * tx + b * (wy * tz - wz * ty),
      py = dt * vy + a * ty + b * (wz * tx - wx * tz),
      pz = dt * vz + a * tz + b * (wx * ty - wy * tx);
    const ux = 2 * (y * pz - z * py),
      uy = 2 * (z * px - x * pz),
      uz = 2 * (x * py - y * px);
    q[start] = q[start]! + px + w * ux + y * uz - z * uy;
    q[start + 1] = q[start + 1]! + py + w * uy + z * ux - x * uz;
    q[start + 2] = q[start + 2]! + pz + w * uz + x * uy - y * ux;
  }
  const h = theta * 0.5,
    k = Math.abs(h) < 1e-8 ? dt * 0.5 : Math.sin(h) / speed,
    c = Math.cos(h);
  const a = x * c + k * (w * wx + y * wz - z * wy),
    b = y * c + k * (w * wy + z * wx - x * wz),
    d = z * c + k * (w * wz + x * wy - y * wx),
    e = w * c - k * (x * wx + y * wy + z * wz),
    inv = 1 / Math.hypot(a, b, d, e);
  q[qAt] = a * inv;
  q[qAt + 1] = b * inv;
  q[qAt + 2] = d * inv;
  q[qAt + 3] = e * inv;
}
