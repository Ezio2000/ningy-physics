import { ValidationError } from "@ningy/physics-core";
import {
  JOINT_COLLIDE_CONNECTED,
  JOINT_LIMIT,
  JOINT_MOTOR,
  JOINT_SPRING,
} from "@ningy/physics-constraints";

/** Range of a joint coordinate: angle (rad), translation or length (m). */
export interface JointLimits {
  readonly lower: number;
  readonly upper: number;
}

/** Drives a joint coordinate at `speed` (rad/s or m/s) with at most `maxForce` (N, or N·m for angles). */
export interface JointMotor {
  readonly speed: number;
  readonly maxForce: number;
}

/**
 * Pulls a joint coordinate towards its rest value like a damped spring of
 * frequency `hertz` and damping ratio `dampingRatio` (1 = critical; default 0).
 */
export interface JointSpring {
  readonly hertz: number;
  readonly dampingRatio?: number;
}

/** Optional features shared by distance, revolute and prismatic joints. */
export interface JointFeatureDescriptor {
  readonly limits?: JointLimits;
  readonly motor?: JointMotor;
  readonly spring?: JointSpring;
  /** Lets the two bodies keep colliding with each other (default false). */
  readonly collideConnected?: boolean;
}

/** Column values a joint store takes for the shared features. */
export interface JointFeatureValues {
  flags: number;
  lower: number;
  upper: number;
  motorSpeed: number;
  maxMotorForce: number;
  hertz: number;
  dampingRatio: number;
}

function finite(value: unknown, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new ValidationError(path, `expected a finite number, got ${String(value)}`);
  }
  return value;
}

function nonNegative(value: unknown, path: string): number {
  const result = finite(value, path);
  if (result < 0) throw new ValidationError(path, "expected a non-negative number");
  return result;
}

export function validateLimits(limits: JointLimits, path: string): JointLimits {
  const lower = finite(limits.lower, `${path}.lower`);
  const upper = finite(limits.upper, `${path}.upper`);
  if (lower > upper) throw new ValidationError(path, "expected lower <= upper");
  return { lower, upper };
}

export function validateMotor(motor: JointMotor, path: string): JointMotor {
  return {
    speed: finite(motor.speed, `${path}.speed`),
    maxForce: nonNegative(motor.maxForce, `${path}.maxForce`),
  };
}

export function validateSpring(spring: JointSpring, path: string): Required<JointSpring> {
  return {
    hertz: nonNegative(spring.hertz, `${path}.hertz`),
    dampingRatio: nonNegative(spring.dampingRatio ?? 0, `${path}.dampingRatio`),
  };
}

/** Validates the shared features of a descriptor into store columns. */
export function jointFeatureValues(descriptor: JointFeatureDescriptor): JointFeatureValues {
  const values: JointFeatureValues = {
    flags: descriptor.collideConnected === true ? JOINT_COLLIDE_CONNECTED : 0,
    lower: 0,
    upper: 0,
    motorSpeed: 0,
    maxMotorForce: 0,
    hertz: 0,
    dampingRatio: 0,
  };
  if (descriptor.limits !== undefined) {
    const limits = validateLimits(descriptor.limits, "limits");
    values.flags |= JOINT_LIMIT;
    values.lower = limits.lower;
    values.upper = limits.upper;
  }
  if (descriptor.motor !== undefined) {
    const motor = validateMotor(descriptor.motor, "motor");
    values.flags |= JOINT_MOTOR;
    values.motorSpeed = motor.speed;
    values.maxMotorForce = motor.maxForce;
  }
  if (descriptor.spring !== undefined) {
    const spring = validateSpring(descriptor.spring, "spring");
    values.flags |= JOINT_SPRING;
    values.hertz = spring.hertz;
    values.dampingRatio = spring.dampingRatio;
  }
  return values;
}
