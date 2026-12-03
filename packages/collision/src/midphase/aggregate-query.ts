import { PointSupport } from "../narrowphase/convex-contact.js";
import { ConvexProxy } from "../narrowphase/support.js";
import {
  rayTriangle,
  triangleNormal,
  expandedAabb,
  sweptAabb,
  type Aabb,
} from "@ningy/physics-geometry";
import { Vector3, Transform3D, conjugate, rotateVector } from "@ningy/physics-math";
import { castConvex, type ConvexCastHit } from "../ccd/convex-cast.js";
import type { ConvexQuery, ConvexWitness } from "../narrowphase/gjk.js";
import type { ConvexSupport } from "../narrowphase/support.js";
import { convexBounds, CompoundCollider, type SubshapeFilter } from "./compound-collider.js";
/** Traverse only atoms that can improve the requested signed distance. */
export function aggregateDistance(
  p: ConvexSupport,
  asset: CompoundCollider,
  limit: number,
  query: ConvexQuery,
  filter?: SubshapeFilter,
  each?: (hit: ConvexWitness) => void,
): ConvexWitness | undefined {
  const bounds = convexBounds(p);
  let best: ConvexWitness | undefined;
  const area: Aabb | undefined = Number.isFinite(limit)
    ? expandedAabb(bounds, Math.max(0, limit))
    : undefined;
  if (p.radius === 0 && !each) {
    const position: Vector3 = [p.x, p.y, p.z];
    asset.visitGeometry(
      area,
      (shape, pose, base) => {
        let h: ConvexWitness | undefined,
          id = base;
        if (shape.kind === "mesh" || shape.kind === "heightfield") {
          const bound = best ? Math.min(best.distance, limit) : limit;
          if (bound < 0) return;
          const n = shape.nearest(
            Transform3D.point(Transform3D.inverse(pose), position),
            bound,
            filter?.accept ? (i) => filter.accept!(base + i) : undefined,
          );
          if (!n) return;
          const target = Transform3D.point(pose, n.point),
            normal =
              n.distance > 0
                ? Vector3.scale(Vector3.subtract(target, position), 1 / n.distance)
                : Vector3.scale(rotateVector(pose.orientation, n.normal), -1);
          h = {
            distance: n.distance,
            lowerBound: n.distance,
            normal,
            pointA: position,
            pointB: target,
            featureA: 0,
            featureB: 0,
            iterations: 0,
            penetrationIterations: 0,
            converged: true,
          };
          id += n.triangle;
        } else if (!filter?.accept || filter.accept(id))
          h = query.distance(p, ConvexProxy.spatial(shape, pose));
        if (
          h &&
          h.distance <= limit &&
          (!best ||
            h.distance < best.distance ||
            (h.distance === best.distance && id < best.subshapeB!))
        )
          best = { ...h, subshapeB: id };
      },
      filter,
    );
    return best;
  }
  asset.visit(
    area,
    (shape, id) => {
      const h = query.distance(p, shape);
      if (h.distance <= limit && each) each({ ...h, subshapeB: id });
      if (
        h.distance <= limit &&
        (!best ||
          h.distance < best.distance ||
          (h.distance === best.distance && id < best.subshapeB!))
      )
        best = { ...h, subshapeB: id };
    },
    filter,
  );
  return best;
}

export function aggregateCast(
  p: ConvexSupport,
  asset: CompoundCollider,
  delta: Vector3,
  query: ConvexQuery,
  filter?: SubshapeFilter,
  each?: (hit: ConvexCastHit) => void,
): ConvexCastHit | undefined {
  const area = expandedAabb(sweptAabb(convexBounds(p), delta), query.tolerance);
  let best: ConvexCastHit | undefined;
  asset.visit(
    area,
    (shape, id) => {
      const h = castConvex(p, shape, delta, query);
      if (h && each) each({ fraction: h.fraction, contact: { ...h.contact, subshapeB: id } });
      if (
        h &&
        (!best ||
          h.fraction < best.fraction ||
          (h.fraction === best.fraction && id < best.contact.subshapeB!))
      )
        best = { fraction: h.fraction, contact: { ...h.contact, subshapeB: id } };
    },
    filter,
  );
  return best;
}

/** Exact native BVH/grid rays for surfaces; convex children use a point sweep. */
export function aggregateRay(
  origin: Vector3,
  dir: Vector3,
  limit: number,
  asset: CompoundCollider,
  query: ConvexQuery,
  filter?: SubshapeFilter,
  each?: (hit: ConvexCastHit) => void,
): ConvexCastHit | undefined {
  const point = new PointSupport(3, ...origin),
    delta = Vector3.scale(dir, limit),
    area = expandedAabb(sweptAabb(convexBounds(point), delta), query.tolerance);
  let best: ConvexCastHit | undefined;
  const record = (hit: ConvexCastHit, id: number) => {
    const result = { fraction: hit.fraction, contact: { ...hit.contact, subshapeB: id } };
    each?.(result);
    if (
      !best ||
      hit.fraction < best.fraction ||
      (hit.fraction === best.fraction && id < best.contact.subshapeB!)
    )
      best = result;
  };
  asset.visitGeometry(
    area,
    (shape, pose, base, localBounds) => {
      if (shape.kind === "mesh" || shape.kind === "heightfield") {
        const from = Transform3D.point(Transform3D.inverse(pose), origin),
          d = rotateVector(conjugate(pose.orientation), dir);
        const surface = (t: number, n: Vector3, index: number) => {
          const normal = rotateVector(pose.orientation, n),
            p = Vector3.add(origin, Vector3.scale(dir, t));
          record(
            {
              fraction: limit ? t / limit : 0,
              contact: {
                distance: 0,
                lowerBound: 0,
                normal: Vector3.dot(dir, normal) < 0 ? Vector3.scale(normal, -1) : normal,
                pointA: p,
                pointB: p,
                featureA: 0,
                featureB: 0,
                converged: true,
                iterations: 0,
                penetrationIterations: 0,
              },
            },
            base + index,
          );
        };
        const accept = filter?.accept ? (i: number) => filter.accept!(base + i) : undefined;
        if (each) {
          shape.query(localBounds, (id, tri) => {
            if (accept && !accept(id)) return;
            const t = rayTriangle(from, d, ...tri, limit);
            if (t !== undefined) surface(t, triangleNormal(tri), id);
          });
        } else {
          const h = shape.raycast(from, d, limit, accept);
          if (h) surface(h.distance, h.normal, h.triangle);
        }
      } else if (!filter?.accept || filter.accept(base)) {
        const hit = castConvex(point, ConvexProxy.spatial(shape, pose), delta, query);
        if (hit) record(hit, base);
      }
    },
    filter,
  );
  return best;
}
