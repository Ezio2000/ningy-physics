import type { Entity } from "@ningy/physics-core";

declare const bodyBrand: unique symbol;

/**
 * Identity of a rigid body. A body is an ECS entity, so user components can
 * be attached to it; the brand prevents passing arbitrary entities where a
 * body is required.
 */
export type BodyId = Entity & { readonly [bodyBrand]: true };

/** Motion type names used by the public API. */
export type BodyTypeName = "static" | "kinematic" | "dynamic";

/** Numeric motion type codes stored in the `type` column. */
export const BODY_STATIC = 0;
export const BODY_KINEMATIC = 1;
export const BODY_DYNAMIC = 2;

export function bodyTypeCode(name: BodyTypeName): number {
  return name === "static" ? BODY_STATIC : name === "kinematic" ? BODY_KINEMATIC : BODY_DYNAMIC;
}

export function bodyTypeName(code: number): BodyTypeName {
  return code === BODY_STATIC ? "static" : code === BODY_KINEMATIC ? "kinematic" : "dynamic";
}

/** Bits of the `flags` column. */
export const BODY_AWAKE = 1;
export const BODY_ALLOW_SLEEP = 2;

/** Bits of the `locks` column: rotation about the body's local axes is frozen. */
export const LOCK_ROTATION_X = 1;
export const LOCK_ROTATION_Y = 2;
export const LOCK_ROTATION_Z = 4;
