import type {
  PhysicsWorld3D,
  BodyId,
  QueryFilter,
  ShapeQueryHit,
  SurfaceHit,
} from "@ningy/physics-world";
import type { Capsule3D } from "@ningy/physics-geometry";
import { Vector3, type Quaternion } from "@ningy/physics-math";
import type { CharacterSettings } from "../controller/settings.js";
export const move = (p: Vector3, v: Vector3, s: number) => Vector3.add(p, Vector3.scale(v, s));
export const tangent = (v: Vector3, n: Vector3) => move(v, n, -Vector3.dot(v, n));
export interface CharacterGround {
  readonly body: BodyId;
  readonly point: Vector3;
  readonly normal: Vector3;
}
export class CapsuleMotion {
  readonly filter: QueryFilter;
  constructor(
    private readonly world: PhysicsWorld3D,
    private readonly shape: Capsule3D,
    private readonly orientation: Quaternion,
    readonly up: Vector3,
    body: BodyId,
    mask: number,
  ) {
    this.filter = { exclude: body, mask, sensors: "exclude" };
  }
  private hits(p: Vector3, delta: Vector3): ShapeQueryHit<Vector3>[] {
    return this.world.queries.shapeCast(
      this.shape,
      { position: p, orientation: this.orientation },
      delta,
      this.filter,
      "all",
    );
  }
  private blocking(p: Vector3, d: Vector3): ShapeQueryHit<Vector3> | undefined {
    const tolerance = 1e-9 * Vector3.length(d);
    return this.hits(p, d).find((h) => Vector3.dot(d, h.normal) < -tolerance);
  }
  ground(p: Vector3, range: number, slope: number): ShapeQueryHit<Vector3> | undefined {
    return this.hits(p, Vector3.scale(this.up, -range)).find(
      (h) => Vector3.dot(h.normal, this.up) >= slope && h.separation >= -this.shape.radius,
    );
  }
  recover(start: Vector3, config: CharacterSettings): Vector3 {
    let p = start;
    for (let i = 0; i < config.iterations; i++) {
      const h = this.world.queries.shapeDistance(
        this.shape,
        { position: p, orientation: this.orientation },
        -1e-8,
        this.filter,
      );
      if (!h) break;
      p = move(p, h.normal, config.skin - h.separation);
    }
    return p;
  }
  private stepUp(
    p: Vector3,
    horizontal: Vector3,
    cfg: CharacterSettings,
    walkable: number,
  ): Vector3 | undefined {
    if (cfg.stepOffset <= cfg.skin || Vector3.length(horizontal) <= cfg.skin) return;
    const up = Vector3.scale(this.up, cfg.stepOffset);
    if (this.blocking(p, up)) return;
    const raised = Vector3.add(p, up);
    if (this.blocking(raised, horizontal)) return;
    const above = Vector3.add(raised, horizontal),
      range = cfg.stepOffset + cfg.probeDistance,
      ground = this.ground(above, range, walkable);
    if (ground) {
      const landing = move(above, this.up, -Math.max(0, ground.distance - cfg.skin)),
        rise = Vector3.dot(Vector3.subtract(landing, p), this.up);
      if (rise > cfg.skin && rise <= cfg.stepOffset + cfg.skin) return landing;
    }
    // A rounded toe reaches a riser before the capsule axis is above its walkable top.
    const end = Vector3.add(p, horizontal),
      atToe = move(end, Vector3.normalize(horizontal), this.shape.radius + 2 * cfg.skin);
    const start = move(
      atToe,
      this.up,
      cfg.stepOffset + cfg.skin - this.shape.halfSegment - this.shape.radius,
    );
    const top = this.world.queries.raycast(
      start,
      Vector3.scale(this.up, -1),
      cfg.stepOffset + cfg.skin,
      this.filter,
    );
    if (!top || Vector3.dot(top.normal, this.up) < walkable) return;
    const rise = cfg.stepOffset + cfg.skin - top.distance;
    if (rise <= cfg.skin || rise > cfg.stepOffset + cfg.skin) return;
    const reachable = move(p, this.up, rise + cfg.skin);
    if (this.blocking(reachable, horizontal)) return;
    return Vector3.add(reachable, horizontal);
  }
  slide(
    start: Vector3,
    delta: Vector3,
    grounded: boolean,
    cfg: CharacterSettings,
    onHit: (h: SurfaceHit<Vector3>) => void,
  ): Vector3 {
    let p = start,
      d = delta;
    const walkable = Math.cos(cfg.slopeLimit);
    for (let i = 0; i < cfg.iterations && Vector3.length(d) > 1e-9; i++) {
      const hit = this.blocking(p, d);
      if (!hit) return Vector3.add(p, d);
      const upDot = Vector3.dot(hit.normal, this.up);
      if (grounded && upDot < walkable) {
        const stepped = this.stepUp(p, tangent(d, this.up), cfg, walkable);
        if (stepped) return stepped;
      }
      onHit(hit);
      const closing = -Vector3.dot(d, hit.normal),
        fraction = Math.max(0, hit.fraction - cfg.skin / closing);
      p = move(p, d, fraction);
      d = Vector3.scale(d, 1 - fraction);
      // Removing only the horizontal inward component prevents forward input from climbing a steep wall.
      let normal = hit.normal;
      if (grounded && upDot > 0 && upDot < walkable) {
        const flat = tangent(normal, this.up);
        if (Vector3.length(flat) > 1e-7) normal = Vector3.normalize(flat);
      }
      const inward = Vector3.dot(d, normal);
      if (inward < 0) d = move(d, normal, -inward);
    }
    return p;
  }
}
