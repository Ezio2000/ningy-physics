import { ArticulatedPoint } from "../link/point-response.js";
import { linkCollider, type ArticulationCollider } from "../link/collider.js";
import {
  copyStateValue,
  positive,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, rotateVector, Transform3D, Vector3 } from "@ningy/physics-math";
import { LinkState, retract, type ArticulationLink, type JointCoordinates } from "../link/link.js";
import { TreeDynamics, type ArticulationEnvironment } from "../featherstone/tree.js";
import { factorJoint, solveJoint } from "../spatial-vector/spatial.js";
export interface InverseKinematicsOptions {
  readonly tolerance?: number;
  readonly damping?: number;
  readonly iterationLimit?: number;
  readonly maximumStep?: number;
}
export interface IKResult {
  readonly converged: boolean;
  readonly iterations: number;
  readonly error: number;
}
function finiteArray(values: ArrayLike<number>, size: number, name: string): void {
  if (!values || values.length !== size) throw new RangeError("Invalid " + name + " dimension");
  for (let i = 0; i < size; i++)
    if (!Number.isFinite(values[i])) throw new RangeError("Nonfinite " + name);
}
function frameOf(link: LinkState): Transform3D {
  const w = link.world;
  return { position: [w[0]!, w[1]!, w[2]!], orientation: [w[3]!, w[4]!, w[5]!, w[6]!] };
}
/** Parent-before-child rigid tree. Generalized velocity uses body-frame angular rates at spherical and free joints. */
export class Articulation {
  readonly colliders: readonly ArticulationCollider[];
  readonly positions: Float64Array;
  readonly velocities: Float64Array;
  readonly efforts: Float64Array;
  readonly linkCount: number;
  readonly degrees: number;
  private readonly links: LinkState[] = [];
  private readonly identifiers = new Map<string, number>();
  private readonly model: StateValue;
  private readonly tree: TreeDynamics;
  private readonly output: Float64Array;
  private readonly load: Float64Array;
  private readonly stops: {
    link: LinkState;
    response?: Float64Array;
    prepared: boolean;
    impulse: number;
  }[];
  constructor(links: readonly ArticulationLink[]) {
    if (!Array.isArray(links) || links.length === 0)
      throw new RangeError("Expected a rooted articulation tree");
    this.model = copyStateValue(links);
    this.linkCount = links.length;
    let qp = 0,
      vp = 0;
    for (let i = 0; i < links.length; i++) {
      const def: ArticulationLink = links[i]!;
      if (typeof def.name !== "string" || !def.name || this.identifiers.has(def.name))
        throw new Error("Missing or duplicate articulation link name");
      if (
        !Number.isSafeInteger(def.parent) ||
        (i === 0 ? def.parent !== -1 : def.parent < 0 || def.parent >= i)
      )
        throw new RangeError("Parents must precede their children");
      if (def.joint.kind === "free" && i !== 0)
        throw new RangeError("Free joints describe a floating root");
      this.identifiers.set(def.name, i);
      const l = new LinkState(def, qp, vp);
      this.links.push(l);
      qp += l.positionSize;
      vp += l.degrees;
    }
    this.colliders = Object.freeze(
      links.flatMap((l, i) => (l.collider ? [linkCollider(i, l.collider)] : [])),
    );
    this.degrees = vp;
    this.positions = new Float64Array(qp);
    this.velocities = new Float64Array(vp);
    this.efforts = new Float64Array(vp);
    for (const l of this.links) {
      if (l.positionSize >= 4) this.positions[l.q + l.positionSize - 1] = 1;
      else if (l.degrees === 1) this.positions[l.q] = Math.min(l.max, Math.max(l.min, 0));
    }
    this.tree = new TreeDynamics(this.links);
    this.output = new Float64Array(vp);
    this.load = new Float64Array(vp);
    this.stops = this.links
      .filter((l) => Number.isFinite(l.min) || Number.isFinite(l.max))
      .map((link) => ({ link, prepared: false, impulse: 0 }));
  }
  private link(index: number | string): LinkState {
    const i = typeof index === "string" ? this.identifiers.get(index) : index;
    if (i === undefined || !Number.isSafeInteger(i) || i < 0 || i >= this.linkCount)
      throw new RangeError("Unknown articulation link");
    return this.links[i]!;
  }
  coordinates(link: number | string): JointCoordinates {
    const l = this.link(link);
    return { position: l.q, positionSize: l.positionSize, velocity: l.vOffset, degrees: l.degrees };
  }
  private checkPositions(q: Float64Array): void {
    finiteArray(q, this.positions.length, "generalized position");
    for (const l of this.links) {
      if (l.degrees === 1 && (q[l.q]! < l.min || q[l.q]! > l.max))
        throw new RangeError("Joint position outside limits");
      if (l.positionSize >= 4) {
        const i = l.q + l.positionSize - 4;
        if (Math.abs(Math.hypot(q[i]!, q[i + 1]!, q[i + 2]!, q[i + 3]!) - 1) > 1e-9)
          throw new RangeError("Joint orientation must be unit length");
      }
    }
  }
  private environment(env: ArticulationEnvironment): void {
    if (env.gravity) checkVector(env.gravity, 3, "gravity");
    if (env.wrenches) finiteArray(env.wrenches, 6 * this.linkCount, "link wrenches");
  }
  private prepare(env: ArticulationEnvironment): void {
    this.checkPositions(this.positions);
    finiteArray(this.velocities, this.degrees, "generalized velocity");
    this.environment(env);
  }
  /** Independent returned state unless an output buffer is supplied. */
  forwardDynamics(
    env: ArticulationEnvironment = {},
    out: Float64Array = new Float64Array(this.degrees),
  ): Float64Array {
    this.prepare(env);
    finiteArray(this.efforts, this.degrees, "effort");
    if (out.length !== this.degrees) throw new RangeError("Invalid acceleration output");
    this.tree.forward(this.positions, this.velocities, this.efforts, env, out);
    return out;
  }
  inverseDynamics(
    accelerations: ArrayLike<number>,
    env: ArticulationEnvironment = {},
    out: Float64Array = new Float64Array(this.degrees),
  ): Float64Array {
    this.prepare(env);
    finiteArray(accelerations, this.degrees, "acceleration");
    if (out.length !== this.degrees) throw new RangeError("Invalid effort output");
    this.tree.inverse(this.positions, this.velocities, accelerations, env, out);
    return out;
  }
  step(dt: number, env: ArticulationEnvironment = {}): void {
    positive(dt, "time step");
    this.forwardDynamics(env, this.output);
    for (let i = 0; i < this.degrees; i++)
      this.velocities[i] = this.velocities[i]! + dt * this.output[i]!;
    this.solveStops(dt);
    for (const l of this.links) retract(l, this.positions, this.velocities, dt);
  }
  /** A stop applies an internal impulse through M⁻¹. The floating base receives the joint reaction. */
  private solveStops(dt: number): void {
    if (!this.stops.length) return;
    for (const stop of this.stops) {
      stop.prepared = false;
      stop.impulse = 0;
    }
    for (let pass = 0; pass < 24; pass++) {
      let maximum = 0;
      for (const stop of this.stops) {
        const l = stop.link,
          j = l.vOffset,
          q = this.positions[l.q]!,
          v = this.velocities[j]!,
          lower = (l.min - q) / dt,
          upper = (l.max - q) / dt;
        if (!stop.prepared) {
          if (v >= lower && v <= upper) continue;
          this.load.fill(0);
          this.load[j] = 1;
          stop.response ??= new Float64Array(this.degrees);
          this.tree.impulse(this.positions, this.load, stop.response);
          stop.prepared = true;
        }
        const column = stop.response!,
          diagonal = column[j]!,
          free = v - diagonal * stop.impulse;
        const target = Math.min(upper, Math.max(lower, free)),
          next = (target - free) / diagonal,
          change = next - stop.impulse;
        stop.impulse = next;
        maximum = Math.max(maximum, Math.abs(change * diagonal));
        if (change !== 0)
          for (let k = 0; k < this.degrees; k++)
            this.velocities[k] = this.velocities[k]! + change * column[k]!;
      }
      if (maximum < 1e-12) break;
    }
  }
  forwardKinematics(): readonly Transform3D[] {
    this.checkPositions(this.positions);
    this.tree.frames(this.positions);
    return this.links.map(frameOf);
  }
  pose(link: number | string): Transform3D {
    const l = this.link(link);
    this.checkPositions(this.positions);
    this.tree.frames(this.positions);
    return frameOf(l);
  }
  private jacobianAt(
    link: LinkState,
    point: Vector3,
    jac: Float64Array = new Float64Array(3 * this.degrees),
  ): Float64Array {
    jac.fill(0);
    let l: LinkState | undefined = link;
    while (l) {
      const t = frameOf(l),
        offset = Vector3.subtract(point, t.position),
        n = l.degrees;
      for (let j = 0; j < n; j++) {
        const spin = rotateVector(t.orientation, [l.s[j]!, l.s[n + j]!, l.s[2 * n + j]!]),
          linear = rotateVector(t.orientation, [l.s[3 * n + j]!, l.s[4 * n + j]!, l.s[5 * n + j]!]),
          v = Vector3.add(linear, Vector3.cross(spin, offset));
        for (let r = 0; r < 3; r++) jac[r * this.degrees + l.vOffset + j] = v[r]!;
      }
      l = this.links[l.parent];
    }
    return jac;
  }
  /** Allocate reusable work for contact effective mass and equal-and-opposite impulses. */
  createPointResponse(link: number | string, localPoint: Vector3): ArticulatedPoint {
    return new ArticulatedPoint(
      this.velocities,
      (link, local, out) => {
        const p = Transform3D.point(this.pose(link), local);
        this.jacobianAt(this.link(link), p, out);
      },
      (load, out) => this.tree.impulse(this.positions, load, out),
      (delta) => {
        for (const l of this.links) retract(l, this.positions, delta, 1);
      },
    ).prepare(link, localPoint);
  }
  /** World-frame point velocity Jacobian, row-major 3 × degrees. */
  pointJacobian(link: number | string, localPoint: Vector3): Float64Array {
    checkVector(localPoint, 3, "point");
    const l = this.link(link),
      p = Transform3D.point(this.pose(link), localPoint);
    return this.jacobianAt(l, p);
  }
  /** Jᵀ maps the world-space impulse to joint space. ABA solves M Δv = Jᵀ P. */
  applyPointImpulse(link: number | string, localPoint: Vector3, impulse: Vector3): void {
    checkVector(impulse, 3, "impulse");
    finiteArray(this.velocities, this.degrees, "generalized velocity");
    const j = this.pointJacobian(link, localPoint),
      n = this.degrees;
    for (let i = 0; i < n; i++)
      this.load[i] = j[i]! * impulse[0] + j[n + i]! * impulse[1] + j[2 * n + i]! * impulse[2];
    this.tree.impulse(this.positions, this.load, this.output);
    for (let i = 0; i < n; i++) this.velocities[i] = this.velocities[i]! + this.output[i]!;
  }
  /** Move the chain toward a world-space point by damped least squares and a monotone line search. */
  inverseKinematics(
    link: number | string,
    localPoint: Vector3,
    target: Vector3,
    options: InverseKinematicsOptions = {},
  ): IKResult {
    checkVector(localPoint, 3, "point");
    checkVector(target, 3, "target");
    const l = this.link(link),
      n = this.degrees;
    const tolerance = positive(options.tolerance ?? 1e-6, "IK tolerance"),
      damping = positive(options.damping ?? 0.01, "IK damping"),
      maximum = positive(options.maximumStep ?? 0.35, "IK step"),
      limit = options.iterationLimit ?? 100;
    if (!Number.isSafeInteger(limit) || limit < 1)
      throw new RangeError("Invalid IK iteration count");
    this.checkPositions(this.positions);
    const normal = new Float64Array(9),
      delta = new Float64Array(3),
      baseline = new Float64Array(this.positions.length);
    const point = () => {
      this.tree.frames(this.positions);
      return Transform3D.point(frameOf(l), localPoint);
    };
    let current = point(),
      error = Vector3.length(Vector3.subtract(target, current)),
      iterations = 0;
    for (; iterations < limit && error > tolerance; iterations++) {
      const j = this.jacobianAt(l, current);
      for (let r = 0; r < 3; r++)
        for (let c = 0; c <= r; c++) {
          let value = r === c ? damping * damping : 0;
          for (let i = 0; i < n; i++) value += j[r * n + i]! * j[c * n + i]!;
          normal[r * 3 + c] = value;
        }
      delta.set(Vector3.subtract(target, current));
      factorJoint(normal, 3);
      solveJoint(normal, 3, delta);
      let largest = 0;
      for (let i = 0; i < n; i++) {
        const v = j[i]! * delta[0]! + j[n + i]! * delta[1]! + j[2 * n + i]! * delta[2]!;
        this.load[i] = v;
        largest = Math.max(largest, Math.abs(v));
      }
      if (largest === 0) break;
      baseline.set(this.positions);
      let accepted = false;
      for (let step = Math.min(1, maximum / largest), trial = 0; trial < 12; trial++, step *= 0.5) {
        this.positions.set(baseline);
        for (const node of this.links) retract(node, this.positions, this.load, step);
        const candidate = point(),
          distance = Vector3.length(Vector3.subtract(target, candidate));
        if (distance < error) {
          current = candidate;
          error = distance;
          accepted = true;
          break;
        }
      }
      if (!accepted) {
        this.positions.set(baseline);
        break;
      }
    }
    return { converged: error <= tolerance, iterations, error };
  }
  captureState(): StateValue {
    this.prepare({});
    finiteArray(this.efforts, this.degrees, "effort");
    return {
      version: 1,
      links: copyStateValue(this.model),
      positions: [...this.positions],
      velocities: [...this.velocities],
      efforts: [...this.efforts],
    };
  }
  static fromState(input: unknown): Articulation {
    const s = stateRecord(input);
    if (s.version !== 1) throw new Error("Incompatible articulation state");
    const art = new Articulation(stateArray(s.links) as readonly ArticulationLink[]);
    for (const [key, out] of [
      ["positions", art.positions],
      ["velocities", art.velocities],
      ["efforts", art.efforts],
    ] as const) {
      const raw = stateArray(s[key]);
      if (
        raw.length !== out.length ||
        raw.some((v) => typeof v !== "number" || !Number.isFinite(v))
      )
        throw new TypeError("Invalid saved " + key);
      out.set(raw as readonly number[]);
    }
    art.checkPositions(art.positions);
    return art;
  }
}
