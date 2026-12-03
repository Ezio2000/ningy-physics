import { expandedAabb, sweptAabb } from "@ningy/physics-geometry";
import type { QueryRegion } from "@ningy/physics-collision";
import { integer } from "@ningy/physics-core";
import { Vector3, checkVector } from "@ningy/physics-math";
import type { BodyType } from "@ningy/physics-dynamics";
import {
  aggregateDistance,
  aggregateCast,
  aggregateRay,
  PointSupport,
  castConvex,
  planeWitness,
  type ColliderStore,
  type ConvexSupport,
  type ConvexWitness,
  type ConvexCastHit,
} from "@ningy/physics-collision";
import type { BodyId } from "./physics-world.js";
export type HitMode = "any" | "closest" | "all";
export interface QueryFilter {
  readonly mask?: number;
  readonly sensors?: "include" | "exclude" | "only";
  readonly bodyTypes?: readonly BodyType[];
  readonly exclude?: BodyId;
  readonly acceptSubshape?: (body: BodyId, subshape: number) => boolean;
  readonly accept?: (body: BodyId) => boolean;
}
export interface SurfaceHit<V> {
  readonly body: BodyId;
  readonly subshape: number;
  readonly separation: number;
  readonly normal: V;
  readonly point: V;
  readonly queryPoint: V;
  readonly feature: number;
}
export interface RayQueryHit<V> extends SurfaceHit<V> {
  readonly distance: number;
}
export interface ShapeQueryHit<V> extends RayQueryHit<V> {
  readonly fraction: number;
}
type Hits<T, M extends HitMode> = M extends "all" ? T[] : T | undefined;
export type QueryRequest<V, S, P> =
  | { readonly kind: "ray"; origin: V; direction: V; limit?: number; filter?: QueryFilter }
  | { readonly kind: "cast"; shape: S; pose: P; displacement: V; filter?: QueryFilter }
  | { readonly kind: "nearest"; point: V; limit?: number; filter?: QueryFilter };
interface QueryContext {
  readonly store: ColliderStore;
  sync(): void;
  body(key: number): BodyId;
  bodyType(body: BodyId): BodyType;
}
const all: QueryFilter = {};
/** World-space scene queries. Normals point outward from the hit collider. Ties use the stable entity index. */
export class WorldQueries<V extends readonly number[], Shape, Pose> {
  private batching = false;
  constructor(
    private readonly context: QueryContext,
    private readonly proxy: (shape: Shape, pose: Pose) => ConvexSupport,
    private readonly vector: (x: number, y: number, z: number) => V,
  ) {}
  private ready(): void {
    if (!this.batching) this.context.sync();
  }
  private packed(p: V, name: string): Vector3 {
    checkVector(p, this.context.store.dimension, name);
    return [p[0]!, p[1]!, p[2] ?? 0];
  }
  private point(p: V): PointSupport {
    const [x, y, z] = this.packed(p, "point");
    return new PointSupport(this.context.store.dimension, x, y, z);
  }
  private collect<T extends { readonly body: BodyId }, M extends HitMode>(
    filter: QueryFilter,
    mode: M,
    visit: (row: number, body: BodyId) => T | T[] | undefined,
    rank: (hit: T) => number,
    region: QueryRegion,
  ): Hits<T, M> {
    if (mode !== "closest" && mode !== "any" && mode !== "all")
      throw new RangeError("Invalid query mode");
    const mask = integer(filter.mask ?? 0xffffffff, 0, 0xffffffff, "query mask"),
      sensor = filter.sensors ?? "include";
    if (sensor !== "include" && sensor !== "exclude" && sensor !== "only")
      throw new RangeError("Unknown sensor selection");
    this.ready();
    const store = this.context.store,
      f = store.data.fields,
      found: T[] = [];
    let best: T | undefined;
    store.sceneIndex.visit(
      store,
      region,
      (i) => {
        if (
          !(f.layer[i]! & mask) ||
          (sensor === "exclude" && f.sensor[i]) ||
          (sensor === "only" && !f.sensor[i])
        )
          return true;
        const id = this.context.body(store.index.keyAt(i));
        if (filter.exclude === id) return true;
        if (
          (filter.bodyTypes && !filter.bodyTypes.includes(this.context.bodyType(id))) ||
          (filter.accept && !filter.accept(id))
        )
          return true;
        if (!store.aggregateAt(i) && filter.acceptSubshape && !filter.acceptSubshape(id, 0))
          return true;
        const hit = visit(i, id);
        if (!hit) return true;
        if (Array.isArray(hit)) {
          for (const entry of hit) found.push(entry);
          return true;
        }
        if (mode === "any") {
          best = hit;
          return false;
        }
        if (mode === "all") found.push(hit);
        else if (
          !best ||
          rank(hit) < rank(best) ||
          (rank(hit) === rank(best) && id.index < best.body.index)
        )
          best = hit;
        return true;
      },
      () => (best ? rank(best) : Infinity),
    );
    return (
      mode === "all" ? found.sort((a, b) => rank(a) - rank(b) || a.body.index - b.body.index) : best
    ) as Hits<T, M>;
  }
  private filterLeaves(filter: QueryFilter, body: BodyId) {
    return {
      ...(filter.mask !== undefined ? { mask: filter.mask } : {}),
      ...(filter.acceptSubshape ? { accept: (i: number) => filter.acceptSubshape!(body, i) } : {}),
    };
  }
  private distanceRow(
    p: ConvexSupport,
    row: number,
    limit: number,
    filter: QueryFilter,
    body: BodyId,
  ): ConvexWitness | undefined {
    const store = this.context.store;
    const composite = store.aggregateAt(row);
    if (composite)
      return aggregateDistance(
        p,
        composite,
        limit,
        store.convexQuery,
        this.filterLeaves(filter, body),
      );
    return store.data.fields.radius[row]
      ? store.convexQuery.distance(p, store.convexAt(row))
      : planeWitness(p, store.planeAt(row));
  }
  private surface(body: BodyId, h: ConvexWitness): SurfaceHit<V> {
    const n = h.normal;
    return {
      body,
      subshape: h.subshapeB ?? 0,
      separation: h.distance,
      normal: this.vector(-n[0], -n[1], -n[2]),
      point: this.vector(...h.pointB),
      queryPoint: this.vector(...h.pointA),
      feature: h.featureB,
    };
  }
  private castRow(
    p: ConvexSupport,
    row: number,
    delta: Vector3,
    filter: QueryFilter,
    body: BodyId,
  ): ConvexCastHit | undefined {
    const store = this.context.store,
      f = store.data.fields;
    if (f.radius[row]) {
      const center = [f.x[row]! - p.x, f.y[row]! - p.y, f.z[row]! - p.z],
        extent = [f.extentX[row]!, f.extentY[row]!, f.extentZ[row]!];
      let first = 0,
        last = 1;
      for (let i = 0; i < store.dimension; i++) {
        const dir = delta[i]!,
          radius = extent[i]! + p.radius + store.convexQuery.tolerance,
          dist = center[i]!;
        if (dir === 0) {
          if (Math.abs(dist) > radius) return;
          continue;
        }
        const u = (dist - radius) / dir,
          v = (dist + radius) / dir;
        first = Math.max(first, Math.min(u, v));
        last = Math.min(last, Math.max(u, v));
        if (first > last) return;
      }
      const composite = store.aggregateAt(row);
      if (composite)
        return aggregateCast(
          p,
          composite,
          delta,
          store.convexQuery,
          this.filterLeaves(filter, body),
        );
      return castConvex(p, store.convexAt(row), delta, store.convexQuery);
    }
    const plane = store.planeAt(row),
      w = planeWitness(p, plane);
    if (w.distance <= store.convexQuery.tolerance) return { fraction: 0, contact: w };
    const speed = -Vector3.dot(delta, plane.normal);
    if (!(speed > 0)) return;
    const t = w.distance / speed;
    if (t > 1) return;
    const a = Vector3.add(w.pointA, Vector3.scale(delta, t));
    return { fraction: t, contact: { ...w, distance: 0, lowerBound: 0, pointA: a, pointB: a } };
  }
  raycast<M extends HitMode = "closest">(
    origin: V,
    direction: V,
    limit = Infinity,
    filter: QueryFilter = all,
    mode: M = "closest" as M,
  ): Hits<RayQueryHit<V>, M> {
    if (!(limit >= 0)) throw new RangeError("Invalid ray limit");
    const point = this.point(origin),
      d = Vector3.normalize(this.packed(direction, "direction")),
      s = this.context.store;
    return this.collect(
      filter,
      mode,
      (row, body) => {
        let cap = limit;
        if (!Number.isFinite(cap)) {
          const f = s.data.fields;
          if (f.radius[row]) {
            cap =
              Math.max(
                0,
                (f.x[row]! - point.x) * d[0] +
                  (f.y[row]! - point.y) * d[1] +
                  (f.z[row]! - point.z) * d[2] +
                  f.radius[row]!,
              ) + s.convexQuery.tolerance;
          } else {
            const plane = s.planeAt(row),
              height = Vector3.dot(plane.normal, [
                point.x - plane.position[0],
                point.y - plane.position[1],
                point.z - plane.position[2],
              ]),
              approach = -Vector3.dot(d, plane.normal);
            if (height > 0 && approach <= 0) return;
            cap = height > 0 ? height / approach : 0;
          }
        }
        const asset = s.aggregateAt(row);
        if (asset && mode === "all") {
          const results: RayQueryHit<V>[] = [];
          aggregateRay(
            [point.x, point.y, point.z],
            d,
            cap,
            asset,
            s.convexQuery,
            this.filterLeaves(filter, body),
            (h) => results.push({ ...this.surface(body, h.contact), distance: h.fraction * cap }),
          );
          return results;
        }
        const hit = asset
          ? aggregateRay(
              [point.x, point.y, point.z],
              d,
              cap,
              asset,
              s.convexQuery,
              this.filterLeaves(filter, body),
            )
          : this.castRow(point, row, Vector3.scale(d, cap), filter, body);
        if (hit) return { ...this.surface(body, hit.contact), distance: hit.fraction * cap };
        return undefined;
      },
      (h) => h.distance,
      { kind: "ray", origin: [point.x, point.y, point.z], direction: d, limit },
    );
  }
  shapeCast<M extends HitMode = "closest">(
    shape: Shape,
    pose: Pose,
    displacement: V,
    filter: QueryFilter = all,
    mode: M = "closest" as M,
  ): Hits<ShapeQueryHit<V>, M> {
    const p = this.proxy(shape, pose),
      delta = this.packed(displacement, "displacement"),
      length = Vector3.length(delta);
    return this.collect(
      filter,
      mode,
      (row, body) => {
        const asset = this.context.store.aggregateAt(row);
        if (asset && mode === "all") {
          const results: ShapeQueryHit<V>[] = [];
          aggregateCast(
            p,
            asset,
            delta,
            this.context.store.convexQuery,
            this.filterLeaves(filter, body),
            (h) =>
              results.push({
                ...this.surface(body, h.contact),
                fraction: h.fraction,
                distance: h.fraction * length,
              }),
          );
          return results;
        }
        const hit = this.castRow(p, row, delta, filter, body);
        if (hit)
          return {
            ...this.surface(body, hit.contact),
            distance: length * hit.fraction,
            fraction: hit.fraction,
          };
        return undefined;
      },
      (h) => h.fraction,
      {
        kind: "bounds",
        bounds: sweptAabb(
          expandedAabb(
            { minX: p.x, minY: p.y, minZ: p.z, maxX: p.x, maxY: p.y, maxZ: p.z },
            p.radius + this.context.store.convexQuery.tolerance,
          ),
          delta,
        ),
      },
    );
  }
  private distances<M extends HitMode>(
    p: ConvexSupport,
    limit: number,
    filter: QueryFilter,
    mode: M,
  ): Hits<SurfaceHit<V>, M> {
    if (Number.isNaN(limit)) throw new RangeError("Invalid query limit");
    return this.collect(
      filter,
      mode,
      (row, body) => {
        const asset = this.context.store.aggregateAt(row);
        if (asset && mode === "all") {
          const results: SurfaceHit<V>[] = [];
          aggregateDistance(
            p,
            asset,
            limit,
            this.context.store.convexQuery,
            this.filterLeaves(filter, body),
            (h) => results.push(this.surface(body, h)),
          );
          return results;
        }
        const h = this.distanceRow(p, row, limit, filter, body);
        if (h && h.distance <= limit) return this.surface(body, h);
        return undefined;
      },
      (h) => h.separation,
      { kind: "nearest", center: [p.x, p.y, p.z], radius: p.radius, limit },
    );
  }
  shapeDistance<M extends HitMode = "closest">(
    shape: Shape,
    pose: Pose,
    limit = Infinity,
    filter: QueryFilter = all,
    mode: M = "closest" as M,
  ): Hits<SurfaceHit<V>, M> {
    return this.distances(this.proxy(shape, pose), limit, filter, mode);
  }
  overlap(shape: Shape, pose: Pose, filter: QueryFilter = all): SurfaceHit<V>[] {
    return this.distances(this.proxy(shape, pose), 0, filter, "all");
  }
  pointQuery(point: V, filter: QueryFilter = all): SurfaceHit<V>[] {
    return this.distances(this.point(point), 0, filter, "all");
  }
  nearest(point: V, limit = Infinity, filter: QueryFilter = all): SurfaceHit<V> | undefined {
    return this.distances(this.point(point), limit, filter, "closest");
  }
  /** AABB against each collider's world-aligned bounds, plus half-space interiors. */
  aabb(minimum: V, maximum: V, filter: QueryFilter = all): BodyId[] {
    const lo = this.packed(minimum, "minimum"),
      hi = this.packed(maximum, "maximum"),
      store = this.context.store;
    if (lo.some((v, i) => v > hi[i]!)) throw new RangeError("Reversed AABB");
    const support = { x: 0, y: 0, z: 0, feature: 0 };
    return this.collect(
      filter,
      "all",
      (row, body) => {
        if (!store.data.fields.radius[row]) {
          const plane = store.planeAt(row);
          let gap = 0;
          for (let i = 0; i < 3; i++)
            gap +=
              plane.normal[i]! * ((plane.normal[i]! >= 0 ? lo[i]! : hi[i]!) - plane.position[i]!);
          if (gap > 0) return;
        } else {
          const aggregate = store.aggregateAt(row);
          if (aggregate) {
            let any = false;
            aggregate.visit(
              { minX: lo[0], minY: lo[1], minZ: lo[2], maxX: hi[0], maxY: hi[1], maxZ: hi[2] },
              () => {
                any = true;
                return false;
              },
              this.filterLeaves(filter, body),
            );
            return any ? { body } : undefined;
          }
          const p = store.convexAt(row),
            center = [p.x, p.y, p.z];
          for (let i = 0; i < store.dimension; i++) {
            const x = Number(i === 0),
              y = Number(i === 1),
              z = Number(i === 2);
            p.support(x, y, z, support);
            if (center[i]! + x * support.x + y * support.y + z * support.z + p.margin < lo[i]!)
              return;
            p.support(-x, -y, -z, support);
            if (center[i]! + x * support.x + y * support.y + z * support.z - p.margin > hi[i]!)
              return;
          }
        }
        return { body };
      },
      (h) => h.body.index,
      {
        kind: "bounds",
        bounds: { minX: lo[0], minY: lo[1], minZ: lo[2], maxX: hi[0], maxY: hi[1], maxZ: hi[2] },
      },
    ).map((h) => h.body);
  }
  /** Read a batch against one synchronized pose snapshot. Query predicates must be read-only. */
  batch(
    requests: readonly QueryRequest<V, Shape, Pose>[],
  ): (SurfaceHit<V> | RayQueryHit<V> | ShapeQueryHit<V> | undefined)[] {
    this.ready();
    const previous = this.batching;
    this.batching = true;
    try {
      return requests.map((q) => {
        switch (q.kind) {
          case "ray":
            return this.raycast(q.origin, q.direction, q.limit, q.filter);
          case "cast":
            return this.shapeCast(q.shape, q.pose, q.displacement, q.filter);
          case "nearest":
            return this.nearest(q.point, q.limit, q.filter);
        }
      });
    } finally {
      this.batching = previous;
    }
  }
}
