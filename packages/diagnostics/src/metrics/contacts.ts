import { CONTACT_SENSOR, CONTACT_TOUCHING } from "@ningy/physics-collision";

/** Contact columns both dimensions share; `world.contacts.contacts` satisfies it. */
export interface ContactRows {
  readonly size: number;
  readonly columns: {
    readonly flags: Uint8Array;
    readonly pointCount: Uint8Array;
    readonly separation: Float64Array;
  };
}

/** Points per contact row in the separation column. */
function pointsPerRow(contacts: ContactRows): number {
  return contacts.size === 0
    ? 0
    : contacts.columns.separation.length / contacts.columns.flags.length;
}

/**
 * Deepest penetration (≥ 0) over touching, non-sensor contact points:
 * −min(separation). A resting stack stays near the penetration slop.
 */
export function maxPenetration(world: {
  readonly contacts: { readonly contacts: ContactRows };
}): number {
  const contacts = world.contacts.contacts;
  const c = contacts.columns;
  const stride = pointsPerRow(contacts);
  let deepest = 0;
  for (let row = 0; row < contacts.size; row++) {
    if ((c.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
    for (let p = 0; p < c.pointCount[row]!; p++) {
      deepest = Math.max(deepest, -c.separation[row * stride + p]!);
    }
  }
  return deepest;
}
