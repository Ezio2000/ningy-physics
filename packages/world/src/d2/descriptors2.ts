import { ValidationError } from "@ningy/physics-core";
import type { Shape2 } from "@ningy/physics-collision";
import type { BodyId, BodyTypeName } from "@ningy/physics-dynamics";
import { Vector2, type Vector2Like } from "@ningy/physics-math";
import type { JointFeatureDescriptor, JointSpring } from "../shared/joint-options.js";

/** Planar vectors accept `[x, y]` tuples or any `{ x, y }` object. */
export type Vector2Input = readonly [number, number] | Vector2Like;

/** Parameters of `PhysicsWorld2D.createBody`. */
export interface BodyDescriptor2 {
  readonly type?: BodyTypeName;
  /** World position of the body origin. */
  readonly position?: Vector2Input;
  /** Rotation in radians. */
  readonly angle?: number;
  readonly linearVelocity?: Vector2Input;
  /** Angular velocity in rad/s (counter-clockwise positive). */
  readonly angularVelocity?: number;
  readonly group?: string;
  /** Prevents rotation (infinite rotational inertia). */
  readonly fixedRotation?: boolean;
  readonly linearDamping?: number;
  readonly angularDamping?: number;
  readonly gravityFactor?: number;
  readonly maxLinearSpeed?: number;
  readonly maxAngularSpeed?: number;
  readonly allowSleep?: boolean;
}

/** Parameters of `PhysicsWorld2D.createCollider`. */
export interface ColliderDescriptor2 {
  readonly shape: Shape2;
  /** Placement relative to the body origin. */
  readonly position?: Vector2Input;
  /** Rotation relative to the body in radians. */
  readonly angle?: number;
  readonly density?: number;
  readonly friction?: number;
  readonly restitution?: number;
  readonly isSensor?: boolean;
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
}

export function requireFinite(value: unknown, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new ValidationError(path, `expected a finite number, got ${String(value)}`);
  }
  return value;
}

/** Validates and converts a planar vector input. */
export function toVector2(input: Vector2Input, path: string, out = new Vector2()): Vector2 {
  if (Array.isArray(input)) {
    if (input.length !== 2) throw new ValidationError(path, "expected [x, y]");
    return out.set(requireFinite(input[0], `${path}[0]`), requireFinite(input[1], `${path}[1]`));
  }
  const v = input as Vector2Like;
  return out.set(requireFinite(v.x, `${path}.x`), requireFinite(v.y, `${path}.y`));
}

interface JointBodies2 {
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
}

/**
 * Keeps two anchors (world points at creation) at `length`. Without spring
 * or limits the length is rigid; `limits` alone make a rope
 * (`{ lower: 0, upper: length }`); a spring makes it elastic around `length`.
 */
export interface DistanceJointDescriptor2 extends JointBodies2, JointFeatureDescriptor {
  readonly type: "distance";
  readonly anchorA: Vector2Input;
  readonly anchorB: Vector2Input;
  /** Rest length; defaults to the current anchor distance. */
  readonly length?: number;
}

/** Pins the bodies at a world anchor; limits, motor and spring act on the relative angle. */
export interface RevoluteJointDescriptor2 extends JointBodies2, JointFeatureDescriptor {
  readonly type: "revolute";
  readonly anchor: Vector2Input;
  /** Relative angle θB − θA treated as zero; defaults to the current one. */
  readonly referenceAngle?: number;
}

/**
 * Lets body B slide along `axis` (a world direction at creation, fixed in
 * body A) through `anchor`, without relative rotation; limits, motor and
 * spring act on the translation, which is zero at creation.
 */
export interface PrismaticJointDescriptor2 extends JointBodies2, JointFeatureDescriptor {
  readonly type: "prismatic";
  readonly anchor: Vector2Input;
  readonly axis: Vector2Input;
  readonly referenceAngle?: number;
}

/** Glues the bodies at `anchor`, rigidly or through linear / angular springs. */
export interface WeldJointDescriptor2 extends JointBodies2 {
  readonly type: "weld";
  readonly anchor: Vector2Input;
  readonly referenceAngle?: number;
  readonly linearSpring?: JointSpring;
  readonly angularSpring?: JointSpring;
  readonly collideConnected?: boolean;
}

/**
 * Drags a body point (the target at creation) towards a moving world
 * target with a soft spring whose force is bounded by `maxForce`.
 */
export interface MouseJointDescriptor2 {
  readonly type: "mouse";
  readonly body: BodyId;
  readonly target: Vector2Input;
  readonly maxForce: number;
  /** Defaults to 5 Hz, damping ratio 0.7. */
  readonly spring?: JointSpring;
}

/** Parameters of `PhysicsWorld2D.createJoint`, discriminated by `type`. */
export type JointDescriptor2 =
  | DistanceJointDescriptor2
  | RevoluteJointDescriptor2
  | PrismaticJointDescriptor2
  | WeldJointDescriptor2
  | MouseJointDescriptor2;
