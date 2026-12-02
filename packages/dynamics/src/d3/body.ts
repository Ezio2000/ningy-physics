import {
  checkVector,
  unitQuaternion,
  integrateRotation,
  type Vector3,
  type Quaternion,
} from "@ningy/physics-math";
import { BodyStore, DYNAMIC, STATIC, type BodyOptions } from "../shared/body.js";

export interface BodyOptions3D extends BodyOptions {
  readonly position?: Vector3;
  readonly velocity?: Vector3;
  readonly orientation?: Quaternion;
  readonly angularVelocity?: Vector3;
}
export interface BodyState3D {
  readonly position: Vector3;
  readonly velocity: Vector3;
  readonly orientation: Quaternion;
  readonly angularVelocity: Vector3;
}
const columns = [
  "x",
  "y",
  "z",
  "vx",
  "vy",
  "vz",
  "qx",
  "qy",
  "qz",
  "qw",
  "wx",
  "wy",
  "wz",
  "fx",
  "fy",
  "fz",
  "tx",
  "ty",
  "tz",
] as const;
/** Spatial kernel for bodies with isotropic inertia, including a uniform solid sphere. */
export class Bodies3D extends BodyStore<(typeof columns)[number]> {
  constructor(capacity = 16) {
    super(columns, capacity);
  }
  add(key: number, options: BodyOptions3D = {}, inertiaScale = 1): number {
    const p = options.position ?? [0, 0, 0],
      v = options.velocity ?? [0, 0, 0],
      q = unitQuaternion(options.orientation ?? [0, 0, 0, 1]),
      w = options.angularVelocity ?? [0, 0, 0];
    checkVector(p, 3, "position");
    checkVector(v, 3, "velocity");
    checkVector(w, 3, "angular velocity");
    if (options.type === "static" && (v.some((n) => n !== 0) || w.some((n) => n !== 0)))
      throw new RangeError("Static bodies must be at rest");
    const i = this.insert(key, options, inertiaScale),
      f = this.data.fields;
    [f.x[i], f.y[i], f.z[i]] = p;
    [f.vx[i], f.vy[i], f.vz[i]] = v;
    [f.qx[i], f.qy[i], f.qz[i], f.qw[i]] = q;
    [f.wx[i], f.wy[i], f.wz[i]] = w;
    return i;
  }
  state(i: number): BodyState3D {
    const f = this.data.fields;
    return {
      position: [f.x[i]!, f.y[i]!, f.z[i]!],
      velocity: [f.vx[i]!, f.vy[i]!, f.vz[i]!],
      orientation: [f.qx[i]!, f.qy[i]!, f.qz[i]!, f.qw[i]!],
      angularVelocity: [f.wx[i]!, f.wy[i]!, f.wz[i]!],
    };
  }
  applyForce(i: number, force: Vector3, offset: Vector3 = [0, 0, 0]): void {
    checkVector(force, 3, "force");
    checkVector(offset, 3, "offset");
    const f = this.data.fields;
    if (f.motion[i] !== DYNAMIC) return;
    const [x, y, z] = force,
      [a, b, c] = offset;
    f.fx[i] = f.fx[i]! + x;
    f.fy[i] = f.fy[i]! + y;
    f.fz[i] = f.fz[i]! + z;
    f.tx[i] = f.tx[i]! + b * z - c * y;
    f.ty[i] = f.ty[i]! + c * x - a * z;
    f.tz[i] = f.tz[i]! + a * y - b * x;
  }
  applyImpulse(i: number, impulse: Vector3, offset: Vector3 = [0, 0, 0]): void {
    checkVector(impulse, 3, "impulse");
    checkVector(offset, 3, "offset");
    const f = this.data.fields;
    const [x, y, z] = impulse,
      [a, b, c] = offset,
      im = f.invMass[i]!,
      ii = f.invInertia[i]!;
    f.vx[i] = f.vx[i]! + im * x;
    f.vy[i] = f.vy[i]! + im * y;
    f.vz[i] = f.vz[i]! + im * z;
    f.wx[i] = f.wx[i]! + ii * (b * z - c * y);
    f.wy[i] = f.wy[i]! + ii * (c * x - a * z);
    f.wz[i] = f.wz[i]! + ii * (a * y - b * x);
  }
  integrateVelocities(dt: number, gravity: Vector3): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] !== DYNAMIC) continue;
      const linear = Math.exp(-f.linearDamping[i]! * dt),
        angular = Math.exp(-f.angularDamping[i]! * dt),
        g = f.gravityFactor[i]!,
        im = f.invMass[i]!,
        ii = f.invInertia[i]!;
      f.vx[i] = (f.vx[i]! + dt * (gravity[0] * g + f.fx[i]! * im)) * linear;
      f.vy[i] = (f.vy[i]! + dt * (gravity[1] * g + f.fy[i]! * im)) * linear;
      f.vz[i] = (f.vz[i]! + dt * (gravity[2] * g + f.fz[i]! * im)) * linear;
      f.wx[i] = (f.wx[i]! + dt * f.tx[i]! * ii) * angular;
      f.wy[i] = (f.wy[i]! + dt * f.ty[i]! * ii) * angular;
      f.wz[i] = (f.wz[i]! + dt * f.tz[i]! * ii) * angular;
    }
  }
  integratePositions(dt: number): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] === STATIC) continue;
      f.x[i] = f.x[i]! + dt * f.vx[i]!;
      f.y[i] = f.y[i]! + dt * f.vy[i]!;
      f.z[i] = f.z[i]! + dt * f.vz[i]!;
      integrateRotation(f.qx, f.qy, f.qz, f.qw, i, f.wx[i]!, f.wy[i]!, f.wz[i]!, dt);
    }
  }
  clearForces(): void {
    const f = this.data.fields;
    for (const field of [f.fx, f.fy, f.fz, f.tx, f.ty, f.tz]) field.fill(0, 0, this.size);
  }
}
