/**
 * Collision filtering in the Box2D convention:
 * - Two colliders in the same non-zero group always collide when the group
 *   is positive and never collide when it is negative.
 * - Otherwise each collider's layer must be accepted by the other's mask.
 */
export function shouldCollide(
  layerA: number,
  maskA: number,
  groupA: number,
  layerB: number,
  maskB: number,
  groupB: number,
): boolean {
  if (groupA === groupB && groupA !== 0) return groupA > 0;
  return (layerA & maskB) !== 0 && (layerB & maskA) !== 0;
}

/** Layer, mask and group of a collider; defaults collide with everything. */
export interface CollisionFilter {
  readonly layer?: number;
  readonly mask?: number;
  readonly group?: number;
}

export const DEFAULT_LAYER = 1;
export const DEFAULT_MASK = 0xffffffff;
