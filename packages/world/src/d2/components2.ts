import { ColliderStore2 } from "@ningy/physics-collision";
import { RigidBodyStore2 } from "@ningy/physics-dynamics";
import { type ComponentType, type EventType, defineEvent } from "@ningy/physics-ecs";
import type { ContactEventData } from "../shared/physics-world-base.js";

/** ECS component of 2D rigid bodies; a 2D world registers its `RigidBodyStore2` for it. */
export const RigidBody2: ComponentType<RigidBodyStore2> = {
  name: "RigidBody2",
  createStorage: () => new RigidBodyStore2(),
};

/** ECS component of 2D colliders. */
export const Collider2: ComponentType<ColliderStore2> = {
  name: "Collider2",
  createStorage: () => new ColliderStore2(),
};

export const ContactBegan2: EventType<ContactEventData> =
  defineEvent<ContactEventData>("contact-began-2d");
export const ContactEnded2: EventType<ContactEventData> =
  defineEvent<ContactEventData>("contact-ended-2d");
