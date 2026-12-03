import { ValidationError } from "@ningy/physics-core";
import type { Shape3 } from "@ningy/physics-collision";
import type { BodyId, BodyTypeName } from "@ningy/physics-dynamics";
import { Quaternion, type QuaternionLike, Vector3, type Vector3Like } from "@ningy/physics-math";
import type { JointFeatureDescriptor, JointSpring } from "../shared/joint-options.js";
import { requireFinite } from "../shared/validation.js";

/** Vectors accept `[x, y, z]` tuples or any `{ x, y, z }` object. */
export type Vector3Input = readonly [number, number, number] | Vector3Like;

/** Rotations accept `[x, y, z, w]` tuples or any `{ x, y, z, w }` object; they are normalized. */
export type QuaternionInput = readonly [number, number, number, number] | QuaternionLike;

/** Parameters of `createBody`. Damping and similar values become per-body configuration overrides. */
export interface BodyDescriptor3 {
  readonly type?: BodyTypeName;
  /** World position of the body origin (the frame colliders attach to). */
  readonly position?: Vector3Input;
  readonly orientation?: QuaternionInput;
  readonly linearVelocity?: Vector3Input;
  readonly angularVelocity?: Vector3Input;
  /** Configuration group whose overrides apply to this body. */
  readonly group?: string;
  /** Freezes rotation about all (`true`) or selected local axes. */
  readonly lockRotation?:
    boolean | { readonly x?: boolean; readonly y?: boolean; readonly z?: boolean };
  readonly linearDamping?: number;
  readonly angularDamping?: number;
  readonly gravityFactor?: number;
  readonly maxLinearSpeed?: number;
  readonly maxAngularSpeed?: number;
  readonly allowSleep?: boolean;
}

/** Parameters of `createCollider`. Material values become per-collider configuration overrides. */
export interface ColliderDescriptor3 {
  readonly shape: Shape3;
  /** Placement relative to the body origin. */
  readonly position?: Vector3Input;
  readonly orientation?: QuaternionInput;
  readonly density?: number;
  readonly friction?: number;
  readonly restitution?: number;
  readonly isSensor?: boolean;
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
}

const finite = requireFinite;

/** Validates and converts a vector input. */
export function toVector3(input: Vector3Input, path: string, out = new Vector3()): Vector3 {
  if (Array.isArray(input)) {
    if (input.length !== 3) throw new ValidationError(path, "expected [x, y, z]");
    return out.set(
      finite(input[0], `${path}[0]`),
      finite(input[1], `${path}[1]`),
      finite(input[2], `${path}[2]`),
    );
  }
  const v = input as Vector3Like;
  return out.set(finite(v.x, `${path}.x`), finite(v.y, `${path}.y`), finite(v.z, `${path}.z`));
}

/** Validates, converts and normalizes a rotation input. */
export function toQuaternion(
  input: QuaternionInput,
  path: string,
  out = new Quaternion(),
): Quaternion {
  if (Array.isArray(input)) {
    if (input.length !== 4) throw new ValidationError(path, "expected [x, y, z, w]");
    out.set(
      finite(input[0], `${path}[0]`),
      finite(input[1], `${path}[1]`),
      finite(input[2], `${path}[2]`),
      finite(input[3], `${path}[3]`),
    );
  } else {
    const q = input as QuaternionLike;
    out.set(
      finite(q.x, `${path}.x`),
      finite(q.y, `${path}.y`),
      finite(q.z, `${path}.z`),
      finite(q.w, `${path}.w`),
    );
  }
  if (out.length() < 1e-9) throw new ValidationError(path, "rotation must not be zero");
  return out.normalize();
}

interface JointBodies3 {
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
}

/** Pins the bodies together at a world anchor (ball and socket). */
export interface SphericalJointDescriptor3 extends JointBodies3 {
  readonly type: "spherical";
  readonly anchor: Vector3Input;
  readonly collideConnected?: boolean;
}

/**
 * Hinge through `anchor` about `axis` (world values at creation); limits,
 * motor and spring act on the rotation angle about the axis, zero at creation.
 */
export interface RevoluteJointDescriptor3 extends JointBodies3, JointFeatureDescriptor {
  readonly type: "revolute";
  readonly anchor: Vector3Input;
  readonly axis: Vector3Input;
}

/**
 * Slider through `anchor` along `axis` (fixed in body A) without relative
 * rotation; limits, motor and spring act on the translation, zero at creation.
 */
export interface PrismaticJointDescriptor3 extends JointBodies3, JointFeatureDescriptor {
  readonly type: "prismatic";
  readonly anchor: Vector3Input;
  readonly axis: Vector3Input;
}

/** Glues the bodies at `anchor` in their current relative pose, rigidly or through springs. */
export interface FixedJointDescriptor3 extends JointBodies3 {
  readonly type: "fixed";
  readonly anchor: Vector3Input;
  readonly linearSpring?: JointSpring;
  readonly angularSpring?: JointSpring;
  readonly collideConnected?: boolean;
}

/**
 * Keeps two anchors (world points at creation) at `length`. Without spring
 * or limits the length is rigid; `limits` alone make a rope; a spring makes
 * it elastic around `length`.
 */
export interface DistanceJointDescriptor3 extends JointBodies3, JointFeatureDescriptor {
  readonly type: "distance";
  readonly anchorA: Vector3Input;
  readonly anchorB: Vector3Input;
  /** Rest length; defaults to the current anchor distance. */
  readonly length?: number;
}

/** Drags a body point (the target at creation) towards a moving world target. */
export interface MouseJointDescriptor3 {
  readonly type: "mouse";
  readonly body: BodyId;
  readonly target: Vector3Input;
  readonly maxForce: number;
  /** Defaults to 5 Hz, damping ratio 0.7. */
  readonly spring?: JointSpring;
}

/** Parameters of `PhysicsWorld3D.createJoint`, discriminated by `type`. */
export type JointDescriptor3 =
  | SphericalJointDescriptor3
  | RevoluteJointDescriptor3
  | PrismaticJointDescriptor3
  | FixedJointDescriptor3
  | DistanceJointDescriptor3
  | MouseJointDescriptor3;
