import { ValidationError } from "@ningy/physics-core";
import { CapsuleShape, SphereShape, type Shape3 } from "@ningy/physics-collision";
import type { BodyId } from "@ningy/physics-dynamics";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  type JointId,
  type PhysicsWorld3D,
  type Vector3Input,
  toVector3,
} from "@ningy/physics-world";
import { structureGroup } from "./groups.js";

export type RagdollPart =
  | "pelvis"
  | "torso"
  | "head"
  | "upperArmLeft"
  | "lowerArmLeft"
  | "upperArmRight"
  | "lowerArmRight"
  | "thighLeft"
  | "shinLeft"
  | "thighRight"
  | "shinRight";

export type RagdollJoint =
  | "spine"
  | "neck"
  | "shoulderLeft"
  | "elbowLeft"
  | "shoulderRight"
  | "elbowRight"
  | "hipLeft"
  | "kneeLeft"
  | "hipRight"
  | "kneeRight";

export interface RagdollDescriptor {
  /** Pelvis centre in world space. The figure stands along +Y, facing +Z. */
  readonly position: Vector3Input;
  /** Uniform size factor (1 ≈ 1.8 m tall). */
  readonly scale?: number;
  readonly density?: number;
  readonly friction?: number;
  readonly linearDamping?: number;
  readonly angularDamping?: number;
}

export interface Ragdoll {
  readonly bodies: Readonly<Record<RagdollPart, BodyId>>;
  readonly joints: Readonly<Record<RagdollJoint, JointId>>;
}

/** Part layout at scale 1: centre, capsule axis ("x" or "y"), half height, radius (half height 0 = sphere). */
const PARTS: Readonly<
  Record<RagdollPart, readonly [readonly [number, number, number], "x" | "y", number, number]>
> = {
  pelvis: [[0, 0, 0], "x", 0.08, 0.11],
  torso: [[0, 0.33, 0], "y", 0.1, 0.15],
  head: [[0, 0.7, 0], "y", 0, 0.11],
  upperArmLeft: [[0.33, 0.48, 0], "x", 0.08, 0.055],
  lowerArmLeft: [[0.6, 0.48, 0], "x", 0.08, 0.05],
  upperArmRight: [[-0.33, 0.48, 0], "x", 0.08, 0.055],
  lowerArmRight: [[-0.6, 0.48, 0], "x", 0.08, 0.05],
  thighLeft: [[0.1, -0.33, 0], "y", 0.12, 0.07],
  shinLeft: [[0.1, -0.76, 0], "y", 0.12, 0.06],
  thighRight: [[-0.1, -0.33, 0], "y", 0.12, 0.07],
  shinRight: [[-0.1, -0.76, 0], "y", 0.12, 0.06],
};

/**
 * Builds a humanoid ragdoll from capsules and a sphere head: ball joints at
 * the neck, shoulders and hips, hinges with limits at the spine, elbows
 * and knees (elbows bend forward, knees backward). All parts share one
 * negative collision group, so the ragdoll does not collide with itself.
 */
export function createRagdoll(world: PhysicsWorld3D, descriptor: RagdollDescriptor): Ragdoll {
  const origin = toVector3(descriptor.position, "position");
  const scale = descriptor.scale ?? 1;
  if (!(scale > 0) || !Number.isFinite(scale)) {
    throw new ValidationError("scale", "expected a positive finite number");
  }
  const at = (x: number, y: number, z: number) =>
    new Vector3(origin.x + x * scale, origin.y + y * scale, origin.z + z * scale);
  const alongX = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2);
  const bodies = {} as Record<RagdollPart, BodyId>;
  let group = 0;
  for (const name of Object.keys(PARTS) as RagdollPart[]) {
    const [center, axis, halfHeight, radius] = PARTS[name];
    const body = world.createBody({
      position: at(...center),
      ...(axis === "x" ? { orientation: alongX } : {}),
      ...(descriptor.linearDamping === undefined
        ? {}
        : { linearDamping: descriptor.linearDamping }),
      ...(descriptor.angularDamping === undefined
        ? {}
        : { angularDamping: descriptor.angularDamping }),
    });
    if (group === 0) group = structureGroup(body);
    const shape: Shape3 =
      halfHeight === 0
        ? new SphereShape(radius * scale)
        : new CapsuleShape(halfHeight * scale, radius * scale);
    world.createCollider(body, {
      shape,
      group,
      ...(descriptor.density === undefined ? {} : { density: descriptor.density }),
      ...(descriptor.friction === undefined ? {} : { friction: descriptor.friction }),
    });
    bodies[name] = body;
  }
  const ball = (a: RagdollPart, b: RagdollPart, anchor: Vector3) =>
    world.createJoint({ type: "spherical", bodyA: bodies[a], bodyB: bodies[b], anchor });
  const hinge = (
    a: RagdollPart,
    b: RagdollPart,
    anchor: Vector3,
    axis: readonly [number, number, number],
    lower: number,
    upper: number,
  ) =>
    world.createJoint({
      type: "revolute",
      bodyA: bodies[a],
      bodyB: bodies[b],
      anchor,
      axis,
      limits: { lower, upper },
    });
  const joints: Record<RagdollJoint, JointId> = {
    spine: hinge("pelvis", "torso", at(0, 0.12, 0), [1, 0, 0], -0.4, 0.8),
    neck: ball("torso", "head", at(0, 0.58, 0)),
    shoulderLeft: ball("torso", "upperArmLeft", at(0.2, 0.48, 0)),
    // Rotation about +Y turns +X towards −Z, so a forward bend is negative.
    elbowLeft: hinge("upperArmLeft", "lowerArmLeft", at(0.465, 0.48, 0), [0, 1, 0], -2.4, 0),
    shoulderRight: ball("torso", "upperArmRight", at(-0.2, 0.48, 0)),
    elbowRight: hinge("upperArmRight", "lowerArmRight", at(-0.465, 0.48, 0), [0, 1, 0], 0, 2.4),
    hipLeft: ball("pelvis", "thighLeft", at(0.1, -0.12, 0)),
    // Rotation about +X turns −Y towards −Z: the shin swings backwards.
    kneeLeft: hinge("thighLeft", "shinLeft", at(0.1, -0.545, 0), [1, 0, 0], 0, 2.4),
    hipRight: ball("pelvis", "thighRight", at(-0.1, -0.12, 0)),
    kneeRight: hinge("thighRight", "shinRight", at(-0.1, -0.545, 0), [1, 0, 0], 0, 2.4),
  };
  return { bodies, joints };
}
