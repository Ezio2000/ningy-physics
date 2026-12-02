import { ValidationError } from "@ningy/physics-core";
import type { Shape2 } from "@ningy/physics-collision";
import type { BodyTypeName } from "@ningy/physics-dynamics";
import { Vector2, type Vector2Like } from "@ningy/physics-math";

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
