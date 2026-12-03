import type { Handle } from "../handle/handle.js";

/**
 * Identity of an object in an ECS world. Defined here rather than in the ECS
 * package so domain stores (bodies, colliders, joints) can key their rows by
 * entity without depending on the ECS implementation.
 */
export type Entity = Handle<"entity">;
