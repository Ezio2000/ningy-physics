import { ColliderStore3 } from "@ningy/physics-collision";
import { JointStore3 } from "@ningy/physics-constraints";
import { RigidBodyStore3 } from "@ningy/physics-dynamics";
import { type ComponentType, type EventType, defineEvent } from "@ningy/physics-ecs";
import type { ContactEventData } from "../shared/physics-world-base.js";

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

/** ECS component of 3D joints. */
export const Joint3: ComponentType<JointStore3> = {
  name: "Joint3",
  createStorage: () => new JointStore3(),
};

export const ContactBegan3: EventType<ContactEventData> =
  defineEvent<ContactEventData>("contact-began-3d");
export const ContactEnded3: EventType<ContactEventData> =
  defineEvent<ContactEventData>("contact-ended-3d");
