import { enforceVelocity } from "../shared/motion-limits.js";
import { javascriptBackend, type PositionBackend } from "@ningy/physics-compute";
import {
  positive,
  copyStateValue,
  stateRecord,
  stateArray,
  type StateValue,
} from "@ningy/physics-core";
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
  constrainedInverse,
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
  readonly stateKind = "rigid-3d/1";
  override captureState(): StateValue {
    return {
      body: super.captureState(),
      principal: this.principal.map((frame) =>
        frame ? { axes: [...frame.axes], moments: [...frame.moments] } : null,
      ),
    };
  }
  override loadState(input: StateValue, validate?: (key: number) => void): void {
    const saved = stateRecord(input);
    super.loadState(copyStateValue(saved.body), validate);
    const frames = stateArray(saved.principal);
    if (frames.length !== this.size) throw new RangeError("Inertia frame count mismatch");
    const sourcePrecision = stateRecord(saved.body).precision ?? "float64",
      precisionChanged = sourcePrecision !== this.data.precision;
    const f = this.data.fields,
      tolerance = f.qw instanceof Float32Array || sourcePrecision === "float32" ? 4e-6 : 1e-9;
    for (let i = 0; i < frames.length; i++) {
      if (Math.abs(Math.hypot(f.qx[i]!, f.qy[i]!, f.qz[i]!, f.qw[i]!) - 1) > tolerance)
        throw new RangeError("Saved orientation is not unit length");
      if (precisionChanged) {
        const scale = 1 / Math.hypot(f.qx[i]!, f.qy[i]!, f.qz[i]!, f.qw[i]!);
        for (const q of [f.qx, f.qy, f.qz, f.qw]) q[i] = q[i]! * scale;
      }
      const frame = frames[i];
      if (
        f.motion[i] !== DYNAMIC &&
        (frame !== null || tensorFields.some((field) => f[field][i] !== 0))
      )
        throw new RangeError("Non-dynamic body has responsive inertia");
      if (frame === null) {
        this.principal.push(undefined);
        if (
          f.motion[i] === DYNAMIC &&
          (!(f.inertiaXX[i]! > 0) ||
            Math.abs(f.inertiaXX[i]! * f.inverseXX[i]! - 1) > tolerance ||
            f.inverseXX[i] !== f.inverseYY[i] ||
            f.inverseYY[i] !== f.inverseZZ[i] ||
            f.inertiaXX[i] !== f.inertiaYY[i] ||
            f.inertiaYY[i] !== f.inertiaZZ[i] ||
            f.inertiaXY[i] !== 0 ||
            f.inertiaXZ[i] !== 0 ||
            f.inertiaYZ[i] !== 0 ||
            f.inverseXY[i] !== 0 ||
            f.inverseXZ[i] !== 0 ||
            f.inverseYZ[i] !== 0)
        )
          throw new RangeError("Invalid isotropic inertia");
        if (precisionChanged && f.motion[i] === DYNAMIC)
          f.inverseXX[i] = f.inverseYY[i] = f.inverseZZ[i] = 1 / f.inertiaXX[i]!;
        continue;
      }
      const data = stateRecord(frame),
        axes = stateArray(data.axes),
        moments = stateArray(data.moments);
      if (
        axes.length !== 9 ||
        axes.some((v) => typeof v !== "number" || !Number.isFinite(v)) ||
        moments.length !== 3 ||
        moments.some(
          (v) =>
            typeof v !== "number" || !(v > 0) || !Number.isFinite(v) || !Number.isFinite(1 / v),
        )
      )
        throw new RangeError("Invalid saved principal frame");
      const basis = axes as PrincipalInertia["axes"],
        m = moments as Vector3;
      for (let col = 0; col < 3; col++)
        for (let k = 0; k <= col; k++) {
          let dot = 0;
          for (let r = 0; r < 3; r++) dot += basis[col + 3 * r]! * basis[k + 3 * r]!;
          if (Math.abs(dot - Number(col === k)) > 1e-9)
            throw new RangeError("Invalid principal axes");
        }
      if (m[2] > m[0] + m[1] + m[2] * 1e-13 || m[0] > m[1] || m[1] > m[2])
        throw new RangeError("Invalid principal moments");
      const restored: PrincipalInertia = {
        axes: basis,
        moments: m,
        inverse: [1 / m[0], 1 / m[1], 1 / m[2]],
      };
      const stored = tensorFields.map((field) => f[field][i]!);
      updateWorldInertia(f, i, restored, this.axisScratch);
      tensorFields.forEach((field, n) => {
        const scale = field.startsWith("inverse") ? restored.inverse[0] : m[2];
        if (Math.abs(stored[n]! - f[field][i]!) > tolerance * scale)
          throw new RangeError("Saved world inertia disagrees with principal axes");
        if (!precisionChanged) f[field][i] = stored[n]!;
      });
      this.principal.push(restored);
    }
  }
  constructor(capacity: number | import("@ningy/physics-memory").RealColumnOptions = 16) {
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
    if (this.data.precision !== "float64") {
      const pos = ["x", "y", "z"] as const,
        vel = ["vx", "vy", "vz"] as const,
        spin = ["wx", "wy", "wz"] as const;
      for (let j = 0; j < 3; j++) {
        this.data.assertRepresentable(pos[j]!, p[j]!);
        this.data.assertRepresentable(vel[j]!, v[j]!);
        this.data.assertRepresentable(spin[j]!, w[j]!);
        const moment = typeof inertia === "number" ? inertia : inertia.moments[j]!;
        this.data.assertRepresentable("inertiaXX", moment, true);
        this.data.assertRepresentable("inverseXX", 1 / moment, true);
      }
    }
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
    this.enforceIfLimited(i);
    return i;
  }
  protected enforceRow(i: number): void {
    enforceVelocity(this.data.fields, i);
  }
  hasConstantSpin(i: number): boolean {
    if (!this.principal[i] || this.data.fields.angularLock[i]) return true;
    const f = this.data.fields,
      w: Vector3 = [f.wx[i]!, f.wy[i]!, f.wz[i]!],
      l = this.angularMomentum(i);
    const x = l[1] * w[2] - l[2] * w[1],
      y = l[2] * w[0] - l[0] * w[2],
      z = l[0] * w[1] - l[1] * w[0];
    return Math.hypot(x, y, z) <= 1e-14 * Math.hypot(...l) * Math.hypot(...w);
  }
  angularSweepBound(i: number, h: number): number {
    const f = this.data.fields,
      frame = this.principal[i];
    if (!frame || f.angularLock[i]) return Math.hypot(f.wx[i]!, f.wy[i]!, f.wz[i]!);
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
    if (frame && !f.angularLock[i]) {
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
    if (f.angularLock[i]) return constrainedInverse(f, i, f.angularLock[i]!);
    return [
      f.inverseXX[i]!,
      f.inverseYY[i]!,
      f.inverseZZ[i]!,
      f.inverseXY[i]!,
      f.inverseXZ[i]!,
      f.inverseYZ[i]!,
    ];
  }
  localInertia(i: number): Symmetric3 {
    const frame = this.principal[i],
      f = this.data.fields;
    if (!frame) {
      const m = f.inertiaXX[i]!;
      return [m, m, m, 0, 0, 0];
    }
    const a = frame.axes,
      m = frame.moments,
      at = (j: number, k: number) =>
        a[j * 3]! * a[k * 3]! * m[0] +
        a[j * 3 + 1]! * a[k * 3 + 1]! * m[1] +
        a[j * 3 + 2]! * a[k * 3 + 2]! * m[2];
    return [at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(0, 2), at(1, 2)];
  }
  prepareMass(i: number, mass: number, tensor: number | Symmetric3): () => void {
    const f = this.data.fields;
    if (f.motion[i] !== DYNAMIC) throw new RangeError("Mass changes require a dynamic body");
    const im = 1 / positive(mass, "mass"),
      inertia = principalInertia(tensor);
    this.data.assertRepresentable("invMass", im, true);
    for (const m of typeof inertia === "number" ? [inertia] : inertia.moments) {
      this.data.assertRepresentable("inertiaXX", m, true);
      this.data.assertRepresentable("inverseXX", 1 / m, true);
    }
    return () => {
      f.invMass[i] = im;
      if (typeof inertia === "number") {
        this.principal[i] = undefined;
        for (const k of tensorFields) f[k][i] = 0;
        f.inertiaXX[i] = f.inertiaYY[i] = f.inertiaZZ[i] = inertia;
        f.inverseXX[i] = f.inverseYY[i] = f.inverseZZ[i] = 1 / inertia;
      } else {
        this.principal[i] = inertia;
        updateWorldInertia(f, i, inertia, this.axisScratch);
      }
    };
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
    this.enforceIfLimited(i);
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
    this.enforceIfLimited(i);
  }
  private kickSpin(i: number, dt: number, angular: number): void {
    const f = this.data.fields;
    let x = f.tx[i]!,
      y = f.ty[i]!,
      z = f.tz[i]!;
    if (f.angularLock[i] && this.principal[i]) {
      const l = this.angularMomentum(i),
        wx = f.wx[i]!,
        wy = f.wy[i]!,
        wz = f.wz[i]!;
      x -= wy * l[2] - wz * l[1];
      y -= wz * l[0] - wx * l[2];
      z -= wx * l[1] - wy * l[0];
    }
    applyAngularImpulse3D(f, i, dt * x, dt * y, dt * z);
    f.wx[i] = f.wx[i]! * angular;
    f.wy[i] = f.wy[i]! * angular;
    f.wz[i] = f.wz[i]! * angular;
  }
  integrateAngularVelocities(dt: number): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++)
      if (f.motion[i] === DYNAMIC && !f.sleeping[i])
        this.kickSpin(i, dt, Math.exp(-f.angularDamping[i]! * dt));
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
      this.kickSpin(i, dt, angular);
    }
  }
  integratePositions(dt: number, backend: PositionBackend = javascriptBackend): void {
    const f = this.data.fields;
    this.enforceMotion();
    backend.advance(f, this.size, dt, f.motion, f.sleeping);
    this.integrateOrientations(dt);
  }
  integrateOrientations(dt: number): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] === STATIC || f.sleeping[i]) continue;
      const frame = this.principal[i];
      if (frame && !f.angularLock[i]) driftPrincipalFrame(f, i, frame, dt, this.axisScratch);
      else {
        integrateRotation(f.qx, f.qy, f.qz, f.qw, i, f.wx[i]!, f.wy[i]!, f.wz[i]!, dt);
        if (frame) updateWorldInertia(f, i, frame, this.axisScratch);
      }
    }
  }
  clearForces(): void {
    const f = this.data.fields;
    for (const field of [f.fx, f.fy, f.fz, f.tx, f.ty, f.tz]) field.fill(0, 0, this.size);
  }
}
