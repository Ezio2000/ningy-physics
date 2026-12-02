import {
  supportLocal,
  supportPoint,
  supportRadius,
  type ConvexShape2D,
  type ConvexShape3D,
  type SupportPoint,
} from "@ningy/physics-geometry";
import {
  checkVector,
  unitQuaternion,
  writeQuaternionAxes,
  type Vector2,
  type Vector3,
  type Transform2D,
  type Transform3D,
} from "@ningy/physics-math";
export interface ConvexSupport {
  readonly dimension: 2 | 3;
  readonly x: number;
  readonly y: number;
  readonly z: number;
  /** Radius around origin, including rounding, used for rotational bounds. */
  readonly radius: number;
  readonly margin: number;
  /** Rotated support relative to origin, excluding spherical margin. */
  support(x: number, y: number, z: number, out: SupportPoint): void;
}
export class ConvexProxy implements ConvexSupport {
  readonly axes = Float64Array.of(1, 0, 0, 0, 1, 0, 0, 0, 1);
  private readonly local = supportPoint();
  readonly radius: number;
  readonly margin: number;
  x = 0;
  y = 0;
  z = 0;
  private constructor(
    readonly shape: ConvexShape2D | ConvexShape3D,
    readonly dimension: 2 | 3,
    readonly center: Vector3,
  ) {
    if ("vertices" in shape) {
      let r = 0;
      for (const v of shape.vertices)
        r = Math.max(r, Math.hypot(v[0] - center[0], v[1] - center[1], (v[2] ?? 0) - center[2]));
      this.radius = r;
    } else this.radius = supportRadius(shape) + Math.hypot(...center);
    this.margin =
      shape.kind === "sphere" || shape.kind === "circle" || shape.kind === "capsule"
        ? shape.radius
        : 0;
  }
  static planar(shape: ConvexShape2D, pose?: Transform2D, center: Vector2 = [0, 0]): ConvexProxy {
    const p = new ConvexProxy(shape, 2, [center[0], center[1], 0]);
    if (pose) {
      checkVector(pose.position, 2, "position");
      if (!Number.isFinite(pose.angle)) throw new RangeError("Invalid angle");
      p.setPlanar(...pose.position, pose.angle);
    }
    return p;
  }
  static spatial(
    shape: ConvexShape3D,
    pose?: Transform3D,
    center: Vector3 = [0, 0, 0],
  ): ConvexProxy {
    const p = new ConvexProxy(shape, 3, [...center]);
    if (pose) {
      checkVector(pose.position, 3, "position");
      p.setSpatial(...pose.position, ...unitQuaternion(pose.orientation));
    }
    return p;
  }
  /** Independent pose and work buffers for predicting a future configuration. */
  copy(): ConvexProxy {
    const p = new ConvexProxy(this.shape, this.dimension, this.center);
    p.x = this.x;
    p.y = this.y;
    p.z = this.z;
    p.axes.set(this.axes);
    return p;
  }
  setPlanar(x: number, y: number, angle: number): void {
    this.x = x;
    this.y = y;
    const c = Math.cos(angle),
      s = Math.sin(angle);
    this.axes[0] = c;
    this.axes[1] = s;
    this.axes[3] = -s;
    this.axes[4] = c;
  }
  setSpatial(
    x: number,
    y: number,
    z: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
  ): void {
    this.x = x;
    this.y = y;
    this.z = z;
    writeQuaternionAxes(qx, qy, qz, qw, this.axes);
  }
  support(x: number, y: number, z: number, out: SupportPoint): void {
    const u = this.axes,
      q = this.local,
      s = this.shape;
    const ly = x * u[3]! + y * u[4]! + z * u[5]!;
    if (this.margin) {
      q.x = 0;
      q.z = 0;
      q.y = s.kind === "capsule" ? (ly >= 0 ? s.halfSegment : -s.halfSegment) : 0;
      q.feature = s.kind === "capsule" && ly >= 0 ? 1 : 0;
    } else
      supportLocal(s, x * u[0]! + y * u[1]! + z * u[2]!, ly, x * u[6]! + y * u[7]! + z * u[8]!, q);
    q.x -= this.center[0];
    q.y -= this.center[1];
    q.z -= this.center[2];
    out.x = u[0]! * q.x + u[3]! * q.y + u[6]! * q.z;
    out.y = u[1]! * q.x + u[4]! * q.y + u[7]! * q.z;
    out.z = u[2]! * q.x + u[5]! * q.y + u[8]! * q.z;
    out.feature = q.feature;
  }
}
export interface MinkowskiVertex {
  x: number;
  y: number;
  z: number;
  ax: number;
  ay: number;
  az: number;
  bx: number;
  by: number;
  bz: number;
  fa: number;
  fb: number;
}
export function vertex(): MinkowskiVertex {
  return { x: 0, y: 0, z: 0, ax: 0, ay: 0, az: 0, bx: 0, by: 0, bz: 0, fa: 0, fb: 0 };
}
export class SupportPair {
  private readonly p = supportPoint();
  private readonly q = supportPoint();
  constructor(
    public a: ConvexSupport,
    public b: ConvexSupport,
  ) {}
  write(x: number, y: number, z: number, v: MinkowskiVertex): void {
    const a = this.a,
      b = this.b,
      p = this.p,
      q = this.q;
    a.support(x, y, z, p);
    b.support(-x, -y, -z, q);
    v.ax = p.x;
    v.ay = p.y;
    v.az = p.z;
    v.bx = q.x;
    v.by = q.y;
    v.bz = q.z;
    v.x = a.x - b.x + p.x - q.x;
    v.y = a.y - b.y + p.y - q.y;
    v.z = a.z - b.z + p.z - q.z;
    v.fa = p.feature;
    v.fb = q.feature;
  }
}
