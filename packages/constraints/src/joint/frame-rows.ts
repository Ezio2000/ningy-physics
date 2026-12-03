import {
  Vector3,
  Transform3D,
  rotateVector,
  multiplyQuaternion,
  conjugate,
  wrapAngle,
  type Quaternion,
} from "@ningy/physics-math";
import { ConstraintRows, type Jacobian } from "../row/rows.js";
import type { FrameDefinition, JointAxis } from "./frame-parameters.js";
export interface FrameState {
  readonly keyA: number;
  readonly keyB: number;
  definition: FrameDefinition;
  readonly initialA: Quaternion;
  readonly initialB: Quaternion;
  readonly impulses: Float64Array;
  readonly previous: Float64Array;
  readonly turns: Float64Array;
  readonly coordinates: Float64Array;
  force: Vector3;
  torque: Vector3;
  error: number;
}
const zero: Vector3 = [0, 0, 0],
  basis: readonly Vector3[] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
function negative(n: Vector3): Vector3 {
  return [-n[0], -n[1], -n[2]];
}
function logRotation(q: Quaternion): Vector3 {
  const sign = q[3] < 0 ? -1 : 1,
    s = Math.hypot(q[0], q[1], q[2]),
    rate = s > 1e-12 ? (sign * 2 * Math.atan2(s, Math.abs(q[3]))) / s : 2 * sign;
  return [rate * q[0], rate * q[1], rate * q[2]];
}
function unwrapped(state: FrameState, i: number, value: number): number {
  state.turns[i] = state.turns[i]! + wrapAngle(value - state.previous[i]!);
  state.previous[i] = value;
  return state.turns[i]!;
}
const angular = (n: Vector3): Jacobian => ({
  linearA: zero,
  linearB: zero,
  angularA: negative(n),
  angularB: n,
});
const line = (n: Vector3, ra: Vector3, rb: Vector3, delta?: Vector3): Jacobian => ({
  linearA: negative(n),
  linearB: n,
  angularA: Vector3.add(negative(Vector3.cross(ra, n)), delta ? Vector3.cross(n, delta) : zero),
  angularB: Vector3.cross(rb, n),
});
/** Construct Jacobian rows in the current pair of local joint frames. Channels are stable across solver iterations and saves. */
export function frameRows(
  batch: ConstraintRows,
  s: FrameState,
  joint: number,
  a: number,
  b: number,
  pa: Transform3D,
  pb: Transform3D,
  dim: number,
  dt: number,
  bias: number,
  maxBias: number,
): void {
  const d = s.definition,
    ra = rotateVector(pa.orientation, d.anchorA),
    rb = rotateVector(pb.orientation, d.anchorB),
    pA = Vector3.add(pa.position, ra),
    pB = Vector3.add(pb.position, rb),
    delta = Vector3.subtract(pB, pA),
    qa = multiplyQuaternion(pa.orientation, d.frameA),
    qb = multiplyQuaternion(pb.orientation, d.frameB),
    phi = logRotation(multiplyQuaternion(conjugate(qa), qb));
  s.error = 0;
  const clamp = (x: number) => Math.min(maxBias, Math.max(-maxBias, x));
  const row = (
    jac: Jacobian,
    ch: number,
    error: number,
    target: number,
    lower: number,
    upper: number,
    positional: boolean,
    softness = 0,
    normalizedSoftness = 0,
  ) => {
    if (positional) s.error = Math.max(s.error, Math.abs(error));
    batch.append({
      ...jac,
      a,
      b,
      joint,
      channel: ch,
      error,
      target,
      lower,
      upper,
      softness,
      normalizedSoftness,
      impulse: s.impulses[ch]!,
      positional,
    });
  };
  const equation = (jac: Jacobian, ch: number, error: number, lo = -Infinity, hi = Infinity) => {
    if (d.frequency) {
      const omega = 2 * Math.PI * d.frequency,
        den = 2 * d.dampingRatio * omega + dt * omega * omega;
      row(jac, ch, error, (-error * omega * omega) / den, lo, hi, false, 0, 1 / (dt * den));
      s.error = Math.max(s.error, Math.abs(error));
      return;
    }
    const stiffness = d.stiffness || (d.compliance ? 1 / d.compliance : 0);
    if (stiffness) {
      const den = d.damping + dt * stiffness;
      row(jac, ch, error, clamp((-error * stiffness) / den), lo, hi, false, 1 / (dt * den));
      s.error = Math.max(s.error, Math.abs(error));
    } else row(jac, ch, error, clamp((-bias * error) / dt), lo, hi, true);
  };
  const axis = (jac: Jacobian, i: number, x: number, rule: JointAxis) => {
    const ch = 3 * i;
    s.coordinates[i] = x;
    if (rule.mode === "locked") equation(jac, ch, x - (rule.target ?? 0));
    else if (rule.mode === "limited") {
      const lo = x - rule.lower!,
        hi = x - rule.upper!;
      if (lo < 0) equation(jac, ch, lo, 0, Infinity);
      else row(jac, ch, 0, -lo / dt, 0, Infinity, false);
      if (hi > 0) equation(jac, ch + 1, hi, -Infinity, 0);
      else row(jac, ch + 1, 0, -hi / dt, -Infinity, 0, false);
    }
    const drive = rule.drive;
    if (drive) {
      const limit = (drive.maximum ?? Infinity) * dt,
        error = x - (drive.position ?? x),
        k = drive.stiffness ?? (drive.position === undefined ? 0 : 1000),
        damp = drive.damping ?? (k ? 2 * Math.sqrt(k) : 0),
        den = damp + dt * k;
      if (drive.frequency) {
        const w = 2 * Math.PI * drive.frequency,
          den = 2 * (drive.dampingRatio ?? 1) * w + dt * w * w;
        row(
          jac,
          ch + 2,
          error,
          (drive.velocity ?? 0) + (-error * w * w) / den,
          -limit,
          limit,
          false,
          0,
          1 / (dt * den),
        );
        return;
      }
      const target = (drive.velocity ?? 0) + (k ? clamp((-k * error) / den) : 0);
      row(jac, ch + 2, error, target, -limit, limit, false, den ? 1 / (dt * den) : 0);
    }
  };
  if (d.kind === "gear") {
    const key = dim === 2 ? 2 : 0,
      nA = rotateVector(qa, basis[key]!),
      nB = rotateVector(qb, basis[key]!);
    const qaRel = multiplyQuaternion(conjugate(s.initialA), qa),
      qbRel = multiplyQuaternion(conjugate(s.initialB), qb);
    const x = unwrapped(s, 1, 2 * Math.atan2(qaRel[key], qaRel[3])),
      y = unwrapped(s, 2, 2 * Math.atan2(qbRel[key], qbRel[3]));
    s.coordinates[0] = x + d.ratio * y;
    equation(
      { linearA: zero, linearB: zero, angularA: nA, angularB: Vector3.scale(nB, d.ratio) },
      18,
      s.coordinates[0],
    );
    return;
  }
  if (d.kind === "pulley") {
    const vA = Vector3.subtract(pA, d.groundA),
      vB = Vector3.subtract(pB, d.groundB),
      lA = Vector3.length(vA),
      lB = Vector3.length(vB),
      nA = lA ? Vector3.scale(vA, 1 / lA) : basis[1]!,
      nB = lB ? Vector3.scale(vB, d.ratio / lB) : Vector3.scale(basis[1]!, d.ratio);
    s.coordinates[0] = lA + d.ratio * lB;
    equation(
      {
        linearA: nA,
        linearB: nB,
        angularA: Vector3.cross(ra, nA),
        angularB: Vector3.cross(rb, nB),
      },
      18,
      s.coordinates[0] - d.rest,
    );
    return;
  }
  if (d.kind === "rope" || d.kind === "spring") {
    const length = Vector3.length(delta),
      n = length ? Vector3.scale(delta, 1 / length) : rotateVector(qa, basis[0]!),
      jac = line(n, ra, rb),
      error = length - d.rest;
    s.coordinates[0] = length;
    if (d.kind === "rope" && error <= 0) row(jac, 18, 0, -error / dt, -Infinity, 0, false);
    else equation(jac, 18, error, -Infinity, d.kind === "rope" ? 0 : Infinity);
    return;
  }
  const theta = Vector3.length(phi),
    coef =
      theta < 1e-5
        ? 1 / 12 + (theta * theta) / 720
        : (1 - (0.5 * theta) / Math.tan(theta / 2)) / (theta * theta);
  for (let i = 0; i < 3; i++) {
    if (i < dim) {
      const n = rotateVector(qa, basis[i]!);
      axis(line(n, ra, rb, delta), i, Vector3.dot(delta, n), d.axes[i]!);
    }
    if (dim === 2 && i !== 2) continue;
    // J_left(φ)⁻ᵀ maps the derivative of a logarithmic angular coordinate into world angular velocity.
    const e = basis[i]!,
      cross = Vector3.cross(phi, e),
      local = Vector3.add(
        e,
        Vector3.add(Vector3.scale(cross, 0.5), Vector3.scale(Vector3.cross(phi, cross), coef)),
      );
    const spinAxis = rotateVector(qa, local),
      isShaft =
        i === (dim === 2 ? 2 : 0) &&
        (d.kind === "revolute" || d.kind === "cylindrical" || d.kind === "cone-twist");
    axis(angular(spinAxis), 3 + i, isShaft ? unwrapped(s, 0, phi[i]!) : phi[i]!, d.axes[3 + i]!);
  }
  if (d.kind === "universal" || d.kind === "cone-twist") {
    const u = rotateVector(qa, basis[0]!),
      v = rotateVector(qb, basis[d.kind === "universal" ? 1 : 0]!),
      cross = Vector3.cross(u, v),
      dot = Vector3.dot(u, v);
    if (d.kind === "universal") {
      equation(
        { linearA: zero, linearB: zero, angularA: cross, angularB: negative(cross) },
        18,
        dot,
      );
    } else {
      const sin = Vector3.length(cross),
        n = sin > 1e-10 ? Vector3.scale(cross, 1 / sin) : rotateVector(qa, basis[1]!),
        angle = Math.atan2(sin, dot),
        error = angle - d.swingLimit;
      if (error > 0) equation(angular(n), 18, error, -Infinity, 0);
      else row(angular(n), 18, 0, -error / dt, -Infinity, 0, false);
    }
  }
}
