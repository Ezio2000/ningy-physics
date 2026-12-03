import { ValidationError, StrictMath } from "@ningy/physics-core";
import { CapsuleShape, CapsuleShape2 } from "@ningy/physics-collision";
import type { BodyId } from "@ningy/physics-dynamics";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  type JointId,
  type PhysicsWorld2D,
  type PhysicsWorld3D,
  type Vector2Input,
  type Vector3Input,
  toVector2,
  toVector3,
} from "@ningy/physics-world";
import { structureGroup } from "./groups.js";

/** Bodies and joints of a built structure, in creation order. */
export interface Chain {
  readonly bodies: readonly BodyId[];
  readonly joints: readonly JointId[];
}

interface ChainCommon {
  /** Number of links (≥ 1). */
  readonly links: number;
  /** Capsule radius; must be below half the link length. */
  readonly radius: number;
  readonly density?: number;
  readonly friction?: number;
  /** Body the first link is jointed to at `start` (e.g. a static anchor). */
  readonly attachStart?: BodyId;
  /** Body the last link is jointed to at `end`. */
  readonly attachEnd?: BodyId;
  /**
   * Collision group of the links. The default is a negative group unique to
   * the chain, so links never collide with each other (only with the rest
   * of the world).
   */
  readonly group?: number;
  readonly linearDamping?: number;
  readonly angularDamping?: number;
}

/** A straight 3D chain of capsule links from `start` to `end`. */
export interface ChainDescriptor3 extends ChainCommon {
  readonly start: Vector3Input;
  readonly end: Vector3Input;
  /** Ball joints (default) or hinges about `axis`. */
  readonly joint?: "spherical" | "revolute";
  readonly axis?: Vector3Input;
}

/** A straight 2D chain of capsule links joined by revolute joints. */
export interface ChainDescriptor2 extends ChainCommon {
  readonly start: Vector2Input;
  readonly end: Vector2Input;
}

function linkLength(common: ChainCommon, length: number): number {
  if (!Number.isInteger(common.links) || common.links < 1) {
    throw new ValidationError("links", "expected a positive integer");
  }
  const segment = length / common.links;
  if (!(common.radius > 0) || common.radius * 2 >= segment) {
    throw new ValidationError("radius", "expected a positive radius below half the link length");
  }
  return segment;
}

/**
 * Builds a 3D chain: `links` capsules laid along start → end, each jointed
 * to the next at their shared end point (and optionally to `attachStart` /
 * `attachEnd`). Long chains with heavy ends converge better with sub-steps
 * (see the package README).
 */
export function createChain3(world: PhysicsWorld3D, descriptor: ChainDescriptor3): Chain {
  const start = toVector3(descriptor.start, "start");
  const end = toVector3(descriptor.end, "end");
  const direction = end.clone().sub(start);
  const length = direction.normalize();
  if (length === 0) throw new ValidationError("end", "the chain needs a non-zero length");
  const segment = linkLength(descriptor, length);
  const orientation = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), direction);
  const shape = new CapsuleShape(segment / 2 - descriptor.radius, descriptor.radius);
  const bodies: BodyId[] = [];
  let group = descriptor.group ?? 0;
  const joints: JointId[] = [];
  const point = (i: number) => start.clone().addScaled(direction, i * segment);
  const joint = (bodyA: BodyId, bodyB: BodyId, anchor: Vector3) =>
    world.createJoint(
      descriptor.joint === "revolute"
        ? { type: "revolute", bodyA, bodyB, anchor, axis: descriptor.axis ?? [0, 0, 1] }
        : { type: "spherical", bodyA, bodyB, anchor },
    );
  for (let i = 0; i < descriptor.links; i++) {
    const body = world.createBody({
      position: point(i + 0.5),
      orientation,
      ...(descriptor.linearDamping === undefined
        ? {}
        : { linearDamping: descriptor.linearDamping }),
      ...(descriptor.angularDamping === undefined
        ? {}
        : { angularDamping: descriptor.angularDamping }),
    });
    if (i === 0 && descriptor.group === undefined) group = structureGroup(body);
    world.createCollider(body, {
      shape,
      group,
      ...(descriptor.density === undefined ? {} : { density: descriptor.density }),
      ...(descriptor.friction === undefined ? {} : { friction: descriptor.friction }),
    });
    const previous = i === 0 ? descriptor.attachStart : bodies[i - 1];
    if (previous !== undefined) joints.push(joint(previous, body, point(i)));
    bodies.push(body);
  }
  if (descriptor.attachEnd !== undefined) {
    joints.push(joint(bodies[bodies.length - 1]!, descriptor.attachEnd, end));
  }
  return { bodies, joints };
}

/** Builds a 2D chain of capsule links joined by revolute joints; see {@link createChain3}. */
export function createChain2(world: PhysicsWorld2D, descriptor: ChainDescriptor2): Chain {
  const start = toVector2(descriptor.start, "start");
  const end = toVector2(descriptor.end, "end");
  const dx = end.x - start.x;
  const dy = end.y - start.y;
  const length = StrictMath.hypot(dx, dy);
  if (length === 0) throw new ValidationError("end", "the chain needs a non-zero length");
  const segment = linkLength(descriptor, length);
  const ux = dx / length;
  const uy = dy / length;
  // The capsule's core lies along local Y; turn Y onto the chain direction.
  const angle = StrictMath.atan2(uy, ux) - Math.PI / 2;
  const shape = new CapsuleShape2(segment / 2 - descriptor.radius, descriptor.radius);
  const bodies: BodyId[] = [];
  let group = descriptor.group ?? 0;
  const joints: JointId[] = [];
  const point = (i: number): [number, number] => [
    start.x + ux * i * segment,
    start.y + uy * i * segment,
  ];
  for (let i = 0; i < descriptor.links; i++) {
    const body = world.createBody({
      position: point(i + 0.5),
      angle,
      ...(descriptor.linearDamping === undefined
        ? {}
        : { linearDamping: descriptor.linearDamping }),
      ...(descriptor.angularDamping === undefined
        ? {}
        : { angularDamping: descriptor.angularDamping }),
    });
    if (i === 0 && descriptor.group === undefined) group = structureGroup(body);
    world.createCollider(body, {
      shape,
      group,
      ...(descriptor.density === undefined ? {} : { density: descriptor.density }),
      ...(descriptor.friction === undefined ? {} : { friction: descriptor.friction }),
    });
    const previous = i === 0 ? descriptor.attachStart : bodies[i - 1];
    if (previous !== undefined) {
      joints.push(
        world.createJoint({ type: "revolute", bodyA: previous, bodyB: body, anchor: point(i) }),
      );
    }
    bodies.push(body);
  }
  if (descriptor.attachEnd !== undefined) {
    joints.push(
      world.createJoint({
        type: "revolute",
        bodyA: bodies[bodies.length - 1]!,
        bodyB: descriptor.attachEnd,
        anchor: [end.x, end.y],
      }),
    );
  }
  return { bodies, joints };
}
