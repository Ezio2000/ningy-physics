import { StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import { Vector2, type Vector2Like } from "@ningy/physics-math";
import type { BroadPhase } from "../../shared/broadphase/broad-phase.js";
import type { RaycastOptions } from "../../d3/query/raycast3.js";
import type { ColliderStore2 } from "../collider/collider-store2.js";

/** Closest 2D ray hit against colliders. */
export interface RaycastHit2 {
  readonly collider: Entity;
  readonly body: Entity;
  /** Distance along the normalized ray direction. */
  readonly distance: number;
  readonly point: Vector2;
  /** Surface normal at the hit; zero when the ray starts inside the collider. */
  readonly normal: Vector2;
}

const LOCAL_ORIGIN = new Vector2();
const LOCAL_DIRECTION = new Vector2();
const LOCAL_NORMAL = new Vector2();

/** Planar counterpart of `raycastColliders3`; same options and conventions. */
export function raycastColliders2(
  broadPhase: BroadPhase,
  colliders: ColliderStore2,
  origin: Vector2Like,
  direction: Vector2Like,
  maxDistance: number,
  options: RaycastOptions = {},
): RaycastHit2 | undefined {
  const length = StrictMath.hypot(direction.x, direction.y);
  if (length === 0 || !(maxDistance >= 0)) return undefined;
  const dx = direction.x / length;
  const dy = direction.y / length;
  const mask = options.mask ?? 0xffffffff;
  let best = maxDistance;
  let hitCollider = -1;
  const hitNormal = new Vector2();
  const c = colliders.columns;
  broadPhase.raycast(
    { x: origin.x, y: origin.y, z: 0 },
    { x: dx, y: dy, z: 0 },
    maxDistance,
    (user, bound) => {
      const entity = user as Entity;
      const row = colliders.rowOf(entity);
      if ((c.layer[row]! & mask) === 0) return bound;
      if (colliders.isSensor(row) && options.includeSensors !== true) return bound;
      if (options.filter !== undefined && !options.filter(entity, c.body[row]! as Entity))
        return bound;
      const cos = c.rotation[row * 2]!;
      const sin = c.rotation[row * 2 + 1]!;
      const ox = origin.x - c.position[row * 2]!;
      const oy = origin.y - c.position[row * 2 + 1]!;
      LOCAL_ORIGIN.set(cos * ox + sin * oy, -sin * ox + cos * oy);
      LOCAL_DIRECTION.set(cos * dx + sin * dy, -sin * dx + cos * dy);
      const t = colliders.shape(row).raycast(LOCAL_ORIGIN, LOCAL_DIRECTION, bound, LOCAL_NORMAL);
      if (t < 0 || t > best) return bound;
      best = t;
      hitCollider = entity;
      hitNormal.set(
        cos * LOCAL_NORMAL.x - sin * LOCAL_NORMAL.y,
        sin * LOCAL_NORMAL.x + cos * LOCAL_NORMAL.y,
      );
      return t;
    },
  );
  if (hitCollider < 0) return undefined;
  const collider = hitCollider as Entity;
  return {
    collider,
    body: c.body[colliders.rowOf(collider)]! as Entity,
    distance: best,
    point: new Vector2(origin.x + dx * best, origin.y + dy * best),
    normal: hitNormal,
  };
}
