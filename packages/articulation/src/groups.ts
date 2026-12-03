import { handleIndex } from "@ningy/physics-core";

/**
 * Negative collision group of a self-filtering structure (colliders sharing
 * a negative group never collide), derived from the entity index of the
 * structure's first body: unique among living structures, deterministic,
 * and below the small group numbers users pick by hand.
 */
export function structureGroup(firstBody: number): number {
  return -(0x1000000 + handleIndex(firstBody));
}
