import {
  checkVector,
  unitQuaternion,
  integrateRotation,
  type Vector3,
  type Quaternion,
  type Symmetric3,
} from "@ningy/physics-math";
import { BodyStore, DYNAMIC, STATIC, type BodyOptions } from "../shared/body.js";

import {
  tensorFields,
  principalInertia,
  predictPrincipalOrientation,
  principalSweepBound,
  driftPrincipalFrame,
  applyAngularImpulse3D,
  updateWorldInertia,
  type PrincipalInertia,
} from "./inertia.js";
export interface BodyOptions3D extends BodyOptions {
  readonly inertia?: number | Symmetric3;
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
  ...tensorFields,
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
/** Rigid-body integration with a symmetric inertia tensor about the center of mass. */
export class Bodies3D extends BodyStore<(typeof columns)[number]> {
  private readonly principal: (PrincipalInertia | undefined)[] = [];
  private readonly axisScratch = new Float64Array(9);
  override remove(key: number): void {
    const row = this.index.rowOf(key);
    if (row < 0) return;
    this.principal[row] = this.principal[this.size - 1];
    this.principal.pop();
    super.remove(key);
  }
  constructor(capacity = 16) {
    super(columns, capacity);
  }
  add(key: number, options: BodyOptions3D = {}, unitInertia: number | Symmetric3 = 1): number {
    const p = options.position ?? [0, 0, 0],
      v = options.velocity ?? [0, 0, 0],
      q = unitQuaternion(options.orientation ?? [0, 0, 0, 1]),
      w = options.angularVelocity ?? [0, 0, 0];
    checkVector(p, 3, "position");
    checkVector(v, 3, "velocity");
    checkVector(w, 3, "angular velocity");
    if (options.type === "static" && (v.some((n) => n !== 0) || w.some((n) => n !== 0)))
      throw new RangeError("Static bodies must be at rest");
    const mass = options.mass ?? 1;
    const inertia = principalInertia(
      options.inertia ??
        (typeof unitInertia === "number"
          ? unitInertia * mass
          : (unitInertia.map((x) => x * mass) as unknown as Symmetric3)),
    );
    const i = this.insert(key, options),
      f = this.data.fields;
    [f.x[i], f.y[i], f.z[i]] = p;
    [f.vx[i], f.vy[i], f.vz[i]] = v;
    [f.qx[i], f.qy[i], f.qz[i], f.qw[i]] = q;
    [f.wx[i], f.wy[i], f.wz[i]] = w;
    const frame = typeof inertia === "number" || f.motion[i] !== DYNAMIC ? undefined : inertia;
    this.principal.push(frame);
    if (frame) updateWorldInertia(f, i, frame, this.axisScratch);
    else if (typeof inertia === "number" && f.motion[i] === DYNAMIC) {
      f.inertiaXX[i] = f.inertiaYY[i] = f.inertiaZZ[i] = inertia;
      f.inverseXX[i] = f.inverseYY[i] = f.inverseZZ[i] = 1 / inertia;
    }
    return i;
  }
  angularSweepBound(i: number, h: number): number {
    const f = this.data.fields,
      frame = this.principal[i];
    if (!frame) return Math.hypot(f.wx[i]!, f.wy[i]!, f.wz[i]!);
    const x = f.wx[i]!,
      y = f.wy[i]!,
      z = f.wz[i]!;
    return principalSweepBound(
      frame,
      Math.hypot(
        f.inertiaXX[i]! * x + f.inertiaXY[i]! * y + f.inertiaXZ[i]! * z,
        f.inertiaXY[i]! * x + f.inertiaYY[i]! * y + f.inertiaYZ[i]! * z,
        f.inertiaXZ[i]! * x + f.inertiaYZ[i]! * y + f.inertiaZZ[i]! * z,
      ),
      h,
    );
  }
  predictOrientation(i: number, h: number, out: Float64Array): void {
    const f = this.data.fields,
      frame = this.principal[i],
      x = f.wx[i]!,
      y = f.wy[i]!,
      z = f.wz[i]!;
    if (frame) {
      predictPrincipalOrientation(
        f,
        i,
        frame,
        h,
        f.inertiaXX[i]! * x + f.inertiaXY[i]! * y + f.inertiaXZ[i]! * z,
        f.inertiaXY[i]! * x + f.inertiaYY[i]! * y + f.inertiaYZ[i]! * z,
        f.inertiaXZ[i]! * x + f.inertiaYZ[i]! * y + f.inertiaZZ[i]! * z,
        out,
      );
      return;
    }
    const speed = Math.hypot(x, y, z),
      half = 0.5 * h * speed,
      k = speed ? Math.sin(half) / speed : 0,
      c = Math.cos(half),
      a = f.qx[i]!,
      b = f.qy[i]!,
      d = f.qz[i]!,
      w = f.qw[i]!;
    out[0] = c * a + k * (x * w + y * d - z * b);
    out[1] = c * b + k * (y * w + z * a - x * d);
    out[2] = c * d + k * (z * w + x * b - y * a);
    out[3] = c * w - k * (x * a + y * b + z * d);
  }
  inverseInertia(i: number): Symmetric3 {
    const f = this.data.fields;
    return [
      f.inverseXX[i]!,
      f.inverseYY[i]!,
      f.inverseZZ[i]!,
      f.inverseXY[i]!,
      f.inverseXZ[i]!,
      f.inverseYZ[i]!,
    ];
  }
  angularMomentum(i: number): Vector3 {
    const f = this.data.fields,
      x = f.wx[i]!,
      y = f.wy[i]!,
      z = f.wz[i]!;
    return [
      f.inertiaXX[i]! * x + f.inertiaXY[i]! * y + f.inertiaXZ[i]! * z,
      f.inertiaXY[i]! * x + f.inertiaYY[i]! * y + f.inertiaYZ[i]! * z,
      f.inertiaXZ[i]! * x + f.inertiaYZ[i]! * y + f.inertiaZZ[i]! * z,
    ];
  }
  applyTorque(i: number, torque: Vector3): void {
    checkVector(torque, 3, "torque");
    const f = this.data.fields;
    if (f.motion[i] !== DYNAMIC) return;
    f.tx[i] = f.tx[i]! + torque[0];
    f.ty[i] = f.ty[i]! + torque[1];
    f.tz[i] = f.tz[i]! + torque[2];
  }
  applyAngularImpulse(i: number, impulse: Vector3): void {
    checkVector(impulse, 3, "angular impulse");
    applyAngularImpulse3D(this.data.fields, i, ...impulse);
  }
  /** World-axis position correction. Angular velocity is held fixed during split projection. */
  rotateBy(i: number, x: number, y: number, z: number): void {
    const f = this.data.fields;
    integrateRotation(f.qx, f.qy, f.qz, f.qw, i, x, y, z, 1);
    const frame = this.principal[i];
    if (frame) updateWorldInertia(f, i, frame, this.axisScratch);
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
      im = f.invMass[i]!;
    f.vx[i] = f.vx[i]! + im * x;
    f.vy[i] = f.vy[i]! + im * y;
    f.vz[i] = f.vz[i]! + im * z;
    applyAngularImpulse3D(f, i, b * z - c * y, c * x - a * z, a * y - b * x);
  }
  integrateVelocities(dt: number, gravity: Vector3): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] !== DYNAMIC || f.sleeping[i]) continue;
      const linear = Math.exp(-f.linearDamping[i]! * dt),
        angular = Math.exp(-f.angularDamping[i]! * dt),
        g = f.gravityFactor[i]!,
        im = f.invMass[i]!;
      f.vx[i] = (f.vx[i]! + dt * (gravity[0] * g + f.fx[i]! * im)) * linear;
      f.vy[i] = (f.vy[i]! + dt * (gravity[1] * g + f.fy[i]! * im)) * linear;
      f.vz[i] = (f.vz[i]! + dt * (gravity[2] * g + f.fz[i]! * im)) * linear;
      applyAngularImpulse3D(f, i, dt * f.tx[i]!, dt * f.ty[i]!, dt * f.tz[i]!);
      f.wx[i] = f.wx[i]! * angular;
      f.wy[i] = f.wy[i]! * angular;
      f.wz[i] = f.wz[i]! * angular;
    }
  }
  integratePositions(dt: number): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] === STATIC || f.sleeping[i]) continue;
      f.x[i] = f.x[i]! + dt * f.vx[i]!;
      f.y[i] = f.y[i]! + dt * f.vy[i]!;
      f.z[i] = f.z[i]! + dt * f.vz[i]!;
      const frame = this.principal[i];
      if (frame) driftPrincipalFrame(f, i, frame, dt, this.axisScratch);
      else integrateRotation(f.qx, f.qy, f.qz, f.qw, i, f.wx[i]!, f.wy[i]!, f.wz[i]!, dt);
    }
  }
  clearForces(): void {
    const f = this.data.fields;
    for (const field of [f.fx, f.fy, f.fz, f.tx, f.ty, f.tz]) field.fill(0, 0, this.size);
  }
}
