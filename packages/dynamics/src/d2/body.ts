import { enforceVelocity } from "../shared/motion-limits.js";
import { javascriptBackend, type PositionBackend } from "@ningy/physics-compute";
import { finite, positive, type StateValue } from "@ningy/physics-core";
import { checkVector, type Vector2 } from "@ningy/physics-math";
import { BodyStore, DYNAMIC, STATIC, type BodyOptions } from "../shared/body.js";

export interface BodyOptions2D extends BodyOptions {
  readonly position?: Vector2;
  readonly velocity?: Vector2;
  readonly inertia?: number;
  readonly angle?: number;
  readonly angularVelocity?: number;
}
export interface BodyState2D {
  readonly position: Vector2;
  readonly velocity: Vector2;
  readonly angle: number;
  readonly angularVelocity: number;
}
const columns = [
  "invInertia",
  "x",
  "y",
  "vx",
  "vy",
  "angle",
  "omega",
  "fx",
  "fy",
  "torque",
] as const;
export class Bodies2D extends BodyStore<(typeof columns)[number]> {
  readonly stateKind = "rigid-2d/1";
  override loadState(input: StateValue, validate?: (key: number) => void): void {
    super.loadState(input, validate);
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++)
      if (f.motion[i] === DYNAMIC ? f.invInertia[i]! <= 0 : f.invInertia[i] !== 0)
        throw new RangeError("Invalid planar inverse inertia");
  }
  constructor(capacity: number | import("@ningy/physics-memory").RealColumnOptions = 16) {
    super(columns, capacity);
  }
  add(key: number, options: BodyOptions2D = {}, inertiaScale = 1): number {
    const p = options.position ?? [0, 0],
      v = options.velocity ?? [0, 0],
      angle = finite(options.angle ?? 0, "angle"),
      omega = finite(options.angularVelocity ?? 0, "angularVelocity");
    checkVector(p, 2, "position");
    checkVector(v, 2, "velocity");
    if (options.type === "static" && (v[0] !== 0 || v[1] !== 0 || omega !== 0))
      throw new RangeError("Static bodies must be at rest");
    const inertia = positive(options.inertia ?? (options.mass ?? 1) * inertiaScale, "inertia");
    const inverse = positive(1 / inertia, "inverse inertia");
    if (this.data.precision !== "float64") {
      this.data.assertRepresentable("invInertia", inverse, true);
      for (let j = 0; j < 2; j++) {
        this.data.assertRepresentable(j ? "y" : "x", p[j]!);
        this.data.assertRepresentable(j ? "vy" : "vx", v[j]!);
      }
      this.data.assertRepresentable("angle", angle);
      this.data.assertRepresentable("omega", omega);
    }
    const i = this.insert(key, options),
      f = this.data.fields;
    f.invInertia[i] = f.motion[i] === DYNAMIC ? inverse : 0;
    f.x[i] = p[0];
    f.y[i] = p[1];
    f.vx[i] = v[0];
    f.vy[i] = v[1];
    f.angle[i] = angle;
    f.omega[i] = omega;
    this.enforceIfLimited(i);
    return i;
  }
  protected enforceRow(i: number): void {
    enforceVelocity(this.data.fields, i);
  }
  hasConstantSpin(): boolean {
    return true;
  }
  angularSweepBound(i: number): number {
    return Math.abs(this.data.fields.omega[i]!);
  }
  predictOrientation(i: number, h: number, out: Float64Array): void {
    const f = this.data.fields,
      half = 0.5 * (f.angle[i]! + h * f.omega[i]!);
    out[0] = out[1] = 0;
    out[2] = Math.sin(half);
    out[3] = Math.cos(half);
  }
  inverseInertia(i: number): number {
    return this.data.fields.angularLock[i]! & 4 ? 0 : this.data.fields.invInertia[i]!;
  }
  localInertia(i: number): number {
    return this.data.fields.invInertia[i] ? 1 / this.data.fields.invInertia[i]! : 0;
  }
  prepareMass(i: number, mass: number, inertia: number): () => void {
    const f = this.data.fields;
    if (f.motion[i] !== DYNAMIC) throw new RangeError("Mass changes require a dynamic body");
    const im = 1 / positive(mass, "mass"),
      ii = 1 / positive(inertia, "inertia");
    this.data.assertRepresentable("invMass", im, true);
    this.data.assertRepresentable("invInertia", ii, true);
    return () => {
      f.invMass[i] = im;
      f.invInertia[i] = ii;
    };
  }
  angularMomentum(i: number): number {
    const f = this.data.fields;
    return f.invInertia[i] ? f.omega[i]! / f.invInertia[i]! : 0;
  }
  applyTorque(i: number, torque: number): void {
    finite(torque, "torque");
    const f = this.data.fields;
    if (f.motion[i] === DYNAMIC) f.torque[i] = f.torque[i]! + torque;
  }
  applyAngularImpulse(i: number, impulse: number): void {
    finite(impulse, "angular impulse");
    const f = this.data.fields;
    f.omega[i] = f.omega[i]! + impulse * this.inverseInertia(i);
    this.enforceIfLimited(i);
  }
  state(i: number): BodyState2D {
    const f = this.data.fields;
    return {
      position: [f.x[i]!, f.y[i]!],
      velocity: [f.vx[i]!, f.vy[i]!],
      angle: f.angle[i]!,
      angularVelocity: f.omega[i]!,
    };
  }
  applyForce(i: number, force: Vector2, offset: Vector2 = [0, 0]): void {
    checkVector(force, 2, "force");
    checkVector(offset, 2, "offset");
    const f = this.data.fields;
    if (f.motion[i] !== DYNAMIC) return;
    f.fx[i] = f.fx[i]! + force[0];
    f.fy[i] = f.fy[i]! + force[1];
    f.torque[i] = f.torque[i]! + offset[0] * force[1] - offset[1] * force[0];
  }
  applyImpulse(i: number, impulse: Vector2, offset: Vector2 = [0, 0]): void {
    checkVector(impulse, 2, "impulse");
    checkVector(offset, 2, "offset");
    const f = this.data.fields;
    f.vx[i] = f.vx[i]! + f.invMass[i]! * impulse[0];
    f.vy[i] = f.vy[i]! + f.invMass[i]! * impulse[1];
    f.omega[i] =
      f.omega[i]! + this.inverseInertia(i) * (offset[0] * impulse[1] - offset[1] * impulse[0]);
    this.enforceIfLimited(i);
  }
  private kickSpin(i: number, dt: number, angular: number): void {
    const f = this.data.fields;
    f.omega[i] = (f.omega[i]! + dt * f.torque[i]! * this.inverseInertia(i)) * angular;
  }
  integrateAngularVelocities(dt: number): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++)
      if (f.motion[i] === DYNAMIC && !f.sleeping[i])
        this.kickSpin(i, dt, Math.exp(-f.angularDamping[i]! * dt));
  }
  integrateVelocities(dt: number, gravity: Vector2): void {
    const f = this.data.fields;
    for (let i = 0; i < this.size; i++) {
      if (f.motion[i] !== DYNAMIC || f.sleeping[i]) continue;
      const linear = Math.exp(-f.linearDamping[i]! * dt),
        angular = Math.exp(-f.angularDamping[i]! * dt);
      f.vx[i] =
        (f.vx[i]! + dt * (gravity[0] * f.gravityFactor[i]! + f.fx[i]! * f.invMass[i]!)) * linear;
      f.vy[i] =
        (f.vy[i]! + dt * (gravity[1] * f.gravityFactor[i]! + f.fy[i]! * f.invMass[i]!)) * linear;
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
      f.angle[i] = f.angle[i]! + dt * f.omega[i]!;
    }
  }
  clearForces(): void {
    const f = this.data.fields;
    for (const field of [f.fx, f.fy, f.torque]) field.fill(0, 0, this.size);
  }
}
