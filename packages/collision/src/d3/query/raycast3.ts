import { StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import { Quaternion, Vector3, type Vector3Like } from "@ningy/physics-math";
import type { BroadPhase } from "../../shared/broadphase/broad-phase.js";
import type { ColliderStore3 } from "../collider/collider-store3.js";

/** Closest ray hit against colliders. */
export interface RaycastHit3 {
  readonly collider: Entity;
  readonly body: Entity;
  /** Distance along the normalized ray direction. */
  readonly distance: number;
  readonly point: Vector3;
  /** Surface normal at the hit; zero when the ray starts inside the collider. */
  readonly normal: Vector3;
}

export interface RaycastOptions {
  /** Layers the ray can hit (bit mask against collider layers). Default: all. */
  readonly mask?: number;
  /** Whether sensors can be hit. Default: false. */
  readonly includeSensors?: boolean;
  /** Called for candidate colliders; return false to skip one (e.g. the caster's own body). */
  readonly filter?: (collider: Entity, body: Entity) => boolean;
}

const LOCAL_ORIGIN = new Vector3();
const LOCAL_DIRECTION = new Vector3();
const LOCAL_NORMAL = new Vector3();
const ROTATION = new Quaternion();

/**
 * Casts the ray `origin + t·direction` up to `maxDistance` and returns the
 * closest hit. The broad phase prunes candidates; each candidate shape is
 * tested in its local frame, and the search interval shrinks with every hit.
 * Returns `undefined` when nothing is hit. `direction` need not be unit length.
 */
export function raycastColliders3(
  broadPhase: BroadPhase,
  colliders: ColliderStore3,
  origin: Vector3Like,
  direction: Vector3Like,
  maxDistance: number,
  options: RaycastOptions = {},
): RaycastHit3 | undefined {
  const length = StrictMath.hypot(direction.x, direction.y, direction.z);
  if (length === 0 || !(maxDistance >= 0)) return undefined;
  const d = new Vector3(direction.x / length, direction.y / length, direction.z / length);
  const mask = options.mask ?? 0xffffffff;
  let best = maxDistance;
  let hitCollider = -1;
  const hitNormal = new Vector3();
  const c = colliders.columns;
  broadPhase.raycast(origin, d, maxDistance, (user, bound) => {
    const entity = user as Entity;
    const row = colliders.rowOf(entity);
    if ((c.layer[row]! & mask) === 0) return bound;
    if (colliders.isSensor(row) && options.includeSensors !== true) return bound;
    if (options.filter !== undefined && !options.filter(entity, c.body[row]! as Entity))
      return bound;
    ROTATION.fromArray(c.orientation, row * 4);
    LOCAL_ORIGIN.set(
      origin.x - c.position[row * 3]!,
      origin.y - c.position[row * 3 + 1]!,
      origin.z - c.position[row * 3 + 2]!,
    );
    LOCAL_ORIGIN.applyQuaternionInverse(ROTATION);
    LOCAL_DIRECTION.copy(d).applyQuaternionInverse(ROTATION);
    const t = colliders.shape(row).raycast(LOCAL_ORIGIN, LOCAL_DIRECTION, bound, LOCAL_NORMAL);
    if (t < 0 || t > best) return bound;
    best = t;
    hitCollider = entity;
    hitNormal.copy(LOCAL_NORMAL).applyQuaternion(ROTATION);
    return t;
  });
  if (hitCollider < 0) return undefined;
  const collider = hitCollider as Entity;
  return {
    collider,
    body: c.body[colliders.rowOf(collider)]! as Entity,
    distance: best,
    point: new Vector3(origin.x, origin.y, origin.z).addScaled(d, best),
    normal: hitNormal,
  };
}
