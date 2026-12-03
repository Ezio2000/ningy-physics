import type { Handle } from "@ningy/physics-core";

/** Identity of a persistent contact (2D or 3D). */
export type ContactId = Handle<"contact">;

/** Contact flag: the manifold is non-empty (sensors: the shapes overlap). */
export const CONTACT_TOUCHING = 1;
/** Contact flag: at least one collider is a sensor; no manifold is kept. */
export const CONTACT_SENSOR = 2;
