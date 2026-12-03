import { integer, nonnegative, positive } from "@ningy/physics-core";
import {
  Vector3,
  checkVector,
  unitQuaternion,
  axisAngle,
  multiplyQuaternion,
  conjugate,
  type Quaternion,
  Transform3D,
} from "@ningy/physics-math";
import {
  jointParameters,
  angularAxisParameters,
  linearAxisParameters,
  angularDriveParameters,
  linearDriveParameters,
} from "./schema.js";
export const frameJointKinds = [
  "fixed",
  "revolute",
  "prismatic",
  "ball-socket",
  "cylindrical",
  "universal",
  "cone-twist",
  "planar",
  "gear",
  "pulley",
  "rope",
  "spring",
  "d6",
] as const;
export type FrameJointKind = (typeof frameJointKinds)[number];
export const degreesOfFreedom = ["x", "y", "z", "rx", "ry", "rz"] as const;
export type DegreeOfFreedom = (typeof degreesOfFreedom)[number];
export interface AxisDrive {
  readonly velocity?: number;
  readonly position?: number;
  readonly maximum?: number;
  readonly frequency?: number;
  readonly dampingRatio?: number;
  readonly stiffness?: number;
  readonly damping?: number;
}
export interface JointAxis {
  readonly mode?: "free" | "locked" | "limited";
  readonly lower?: number;
  readonly upper?: number;
  readonly target?: number;
  readonly drive?: AxisDrive;
}
export interface FrameJointTuning {
  readonly axes?: Partial<Record<DegreeOfFreedom, JointAxis>>;
  readonly length?: number;
  readonly ratio?: number;
  readonly swingLimit?: number;
  readonly compliance?: number;
  readonly frequency?: number;
  readonly dampingRatio?: number;
  readonly stiffness?: number;
  readonly damping?: number;
  readonly breakForce?: number;
  readonly breakTorque?: number;
  readonly priority?: number;
}
export interface FrameJointOptions<V extends readonly number[] = Vector3> extends FrameJointTuning {
  readonly kind: FrameJointKind;
  readonly anchorA?: V;
  readonly anchorB?: V;
  readonly axis?: V;
  readonly frameA?: Quaternion;
  readonly frameB?: Quaternion;
  readonly groundA?: V;
  readonly groundB?: V;
}
export interface FrameDefinition {
  readonly kind: FrameJointKind;
  readonly anchorA: Vector3;
  readonly anchorB: Vector3;
  readonly frameA: Quaternion;
  readonly frameB: Quaternion;
  readonly groundA: Vector3;
  readonly groundB: Vector3;
  readonly axes: readonly JointAxis[];
  readonly rest: number;
  readonly ratio: number;
  readonly swingLimit: number;
  readonly compliance: number;
  readonly frequency: number;
  readonly dampingRatio: number;
  readonly stiffness: number;
  readonly damping: number;
  readonly breakForce: number;
  readonly breakTorque: number;
  readonly priority: number;
}
const identity: Quaternion = [0, 0, 0, 1],
  zero: Vector3 = [0, 0, 0];
function vector(v: readonly number[] | undefined, dim: number): Vector3 {
  if (!v) return zero;
  checkVector(v, dim, "joint coordinate");
  return [v[0]!, v[1]!, v[2] ?? 0];
}
function directionFrame(v: Vector3, dim: number): Quaternion {
  const d = Vector3.normalize(v);
  if (dim === 2) return axisAngle([0, 0, 1], Math.atan2(d[1], d[0]));
  return d[0] < -1 + 1e-14 ? [0, 1, 0, 0] : unitQuaternion([0, -d[2], d[1], 1 + d[0]]);
}
function initialAxes(kind: FrameJointKind, dim: number): JointAxis[] {
  const locked =
    kind === "fixed"
      ? [0, 1, 2, 3, 4, 5]
      : kind === "revolute"
        ? dim === 2
          ? [0, 1]
          : [0, 1, 2, 4, 5]
        : kind === "prismatic"
          ? [1, 2, 3, 4, 5]
          : kind === "ball-socket" || kind === "cone-twist" || kind === "universal"
            ? [0, 1, 2]
            : kind === "cylindrical"
              ? [1, 2, 4, 5]
              : kind === "planar"
                ? [2, 3, 4]
                : [];
  return degreesOfFreedom.map((_, i) => ({ mode: locked.includes(i) ? "locked" : "free" }));
}
function axis(value: JointAxis, angular: boolean): JointAxis {
  const schema = angular ? angularAxisParameters : linearAxisParameters,
    drives = angular ? angularDriveParameters : linearDriveParameters,
    mode = schema.mode.parse(value.mode ?? "free");
  if (
    mode === "limited" &&
    (value.lower === undefined || value.upper === undefined || value.lower > value.upper)
  )
    throw new RangeError("Invalid joint limits");
  for (const k of ["lower", "upper", "target"] as const)
    if (value[k] !== undefined) schema[k].parse(value[k]);
  const drive = value.drive ? { ...value.drive } : undefined;
  if (drive) {
    const d = drive;
    if (d.velocity === undefined && d.position === undefined)
      throw new RangeError("Motor needs a target");
    for (const k of Object.keys(d) as (keyof AxisDrive)[]) {
      const p = drives[k];
      if (!p) throw new RangeError("Unknown motor parameter " + k);
      if (d[k] !== undefined) d[k] = p.parse(d[k]);
    }
    if (d.maximum === Infinity) delete d.maximum;
  }
  return Object.freeze({
    ...value,
    mode,
    ...(drive ? { drive: Object.freeze(drive) } : {}),
  });
}
export function tuneFrameJoint(
  base: FrameDefinition,
  patch: FrameJointTuning,
  dim: number,
): FrameDefinition {
  const axes = [...base.axes];
  for (const [key, s] of Object.entries(patch.axes ?? {})) {
    const i = degreesOfFreedom.indexOf(key as DegreeOfFreedom);
    if (i < 0 || (dim === 2 && (i === 2 || i === 3 || i === 4)) || !s)
      throw new RangeError("Unsupported joint coordinate " + key);
    axes[i] = axis({ ...axes[i], ...s }, i >= 3);
  }
  const ratio = jointParameters.ratio.parse(patch.ratio ?? base.ratio);
  if (
    ((base.kind === "gear" || base.kind === "pulley") && ratio === 0) ||
    (base.kind === "pulley" && ratio < 0)
  )
    throw new RangeError("Invalid transmission ratio");
  const swing = jointParameters.swingLimit.parse(patch.swingLimit ?? base.swingLimit);
  return {
    ...base,
    axes,
    rest: nonnegative(patch.length ?? base.rest, "constraint length"),
    ratio,
    swingLimit: swing,
    frequency: nonnegative(patch.frequency ?? base.frequency, "spring frequency"),
    dampingRatio: nonnegative(patch.dampingRatio ?? base.dampingRatio, "damping ratio"),
    stiffness: nonnegative(patch.stiffness ?? base.stiffness, "joint stiffness"),
    compliance: nonnegative(patch.compliance ?? base.compliance, "joint compliance"),
    damping: nonnegative(patch.damping ?? base.damping, "joint damping"),
    priority: integer(patch.priority ?? base.priority, 0, 65535, "joint priority"),
    breakForce:
      patch.breakForce === undefined ? base.breakForce : positive(patch.breakForce, "break force"),
    breakTorque:
      patch.breakTorque === undefined
        ? base.breakTorque
        : positive(patch.breakTorque, "break torque"),
  };
}
export function makeFrameJoint(
  o: FrameJointOptions<readonly number[]>,
  a: Transform3D,
  b: Transform3D,
  dim: number,
): FrameDefinition {
  if (!frameJointKinds.includes(o.kind)) throw new RangeError("Unknown frame joint");
  if (dim === 2 && ["universal", "cone-twist", "cylindrical", "planar"].includes(o.kind))
    throw new RangeError("Joint is spatial");
  const anchorA = vector(o.anchorA, dim),
    anchorB =
      o.anchorB || ["gear", "pulley", "rope", "spring"].includes(o.kind)
        ? vector(o.anchorB, dim)
        : Transform3D.point(Transform3D.inverse(b), Transform3D.point(a, anchorA)),
    frameA = o.frameA
      ? unitQuaternion(o.frameA)
      : o.axis
        ? directionFrame(vector(o.axis, dim), dim)
        : identity,
    frameB = o.frameB
      ? unitQuaternion(o.frameB)
      : unitQuaternion(
          multiplyQuaternion(conjugate(b.orientation), multiplyQuaternion(a.orientation, frameA)),
        );
  if (dim === 2 && [frameA, frameB].some((q) => Math.abs(q[0]) + Math.abs(q[1]) > 1e-12))
    throw new RangeError("Planar frame must rotate about Z");
  if (o.kind === "pulley" && (!o.groundA || !o.groundB))
    throw new RangeError("Pulley needs two world supports");
  const groundA = vector(o.groundA, dim),
    groundB = vector(o.groundB, dim),
    pa = Transform3D.point(a, anchorA),
    pb = Transform3D.point(b, anchorB);
  const rest =
    o.kind === "pulley"
      ? Vector3.length(Vector3.subtract(pa, groundA)) +
        (o.ratio ?? 1) * Vector3.length(Vector3.subtract(pb, groundB))
      : Vector3.length(Vector3.subtract(pa, pb));
  return tuneFrameJoint(
    {
      kind: o.kind,
      anchorA,
      anchorB,
      frameA,
      frameB,
      groundA,
      groundB,
      axes: initialAxes(o.kind, dim),
      rest,
      ratio: 1,
      swingLimit: Math.PI / 4,
      compliance: 0,
      frequency: 0,
      dampingRatio: 1,
      stiffness: o.kind === "spring" ? 100 : 0,
      damping: 0,
      breakForce: Infinity,
      breakTorque: Infinity,
      priority: 0,
    },
    o,
    dim,
  );
}
