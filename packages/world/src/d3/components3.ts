import { ColliderStore3 } from "@ningy/physics-collision";
import { type BodyId, RigidBodyStore3 } from "@ningy/physics-dynamics";
import { type ComponentType, type EventType, defineEvent } from "@ningy/physics-ecs";
import type { ColliderId } from "./descriptors3.js";

/**
 * ECS component of rigid bodies. A physics world registers its own
 * `RigidBodyStore3` for it, so queries such as `{ all: [RigidBody3, Player] }`
 * join physics bodies with user components.
 */
export const RigidBody3: ComponentType<RigidBodyStore3> = {
  name: "RigidBody3",
  createStorage: () => new RigidBodyStore3(),
};

/** ECS component of colliders; see {@link RigidBody3}. */
export const Collider3: ComponentType<ColliderStore3> = {
  name: "Collider3",
  createStorage: () => new ColliderStore3(),
};

/** Payload of contact begin / end events. */
export interface ContactEvent3 {
  readonly colliderA: ColliderId;
  readonly colliderB: ColliderId;
  readonly bodyA: BodyId;
  readonly bodyB: BodyId;
  readonly isSensor: boolean;
}

export const ContactBegan3: EventType<ContactEvent3> =
  defineEvent<ContactEvent3>("contact-began-3d");
export const ContactEnded3: EventType<ContactEvent3> =
  defineEvent<ContactEvent3>("contact-ended-3d");
