import { StrictMath } from "@ningy/physics-core";
import {
  BoxShape,
  CapsuleShape,
  ConvexHullShape,
  type Shape3,
  SphereShape,
} from "@ningy/physics-collision";
import { DistanceOutput3, gjkDistance3 } from "@ningy/physics-geometry";

/** Signed distance and outward unit normal of a query. */
export interface SurfaceDistance {
  distance: number;
  nx: number;
  ny: number;
  nz: number;
}

const LOCAL = new Float64Array(3);
const POINT_PROXY = { points: new Float64Array(3), count: 1, radius: 0 };
const POINT_TRANSFORM = new Float64Array([0, 0, 0, 0, 0, 0, 1]);
const SHAPE_TRANSFORM = new Float64Array(7);
const DISTANCE = new DistanceOutput3();

/** LOCAL = R(q)ᵀ·(p − c). */
function toLocal(
  c: Float64Array,
  co: number,
  q: Float64Array,
  qo: number,
  px: number,
  py: number,
  pz: number,
): void {
  const x = px - c[co]!;
  const y = py - c[co + 1]!;
  const z = pz - c[co + 2]!;
  const qx = -q[qo]!;
  const qy = -q[qo + 1]!;
  const qz = -q[qo + 2]!;
  const qw = q[qo + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  LOCAL[0] = x + qw * tx + qy * tz - qz * ty;
  LOCAL[1] = y + qw * ty + qz * tx - qx * tz;
  LOCAL[2] = z + qw * tz + qx * ty - qy * tx;
}

/** out.n ← R(q)·(x, y, z). */
function rotateNormal(
  q: Float64Array,
  qo: number,
  x: number,
  y: number,
  z: number,
  out: SurfaceDistance,
): void {
  const qx = q[qo]!;
  const qy = q[qo + 1]!;
  const qz = q[qo + 2]!;
  const qw = q[qo + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out.nx = x + qw * tx + qy * tz - qz * ty;
  out.ny = y + qw * ty + qz * tx - qx * tz;
  out.nz = z + qw * tz + qx * ty - qy * tx;
}

/**
 * Signed distance from world point p to the surface of `shape` placed at
 * (position, orientation) (negative inside), with the outward normal at
 * the closest surface point. Analytic for spheres, capsules and boxes;
 * hulls use the deepest face inside and GJK outside; other shapes use GJK
 * on their proxy (positive distances only).
 */
export function pointShapeDistance(
  shape: Shape3,
  position: Float64Array,
  po: number,
  orientation: Float64Array,
  qo: number,
  px: number,
  py: number,
  pz: number,
  out: SurfaceDistance,
): void {
  toLocal(position, po, orientation, qo, px, py, pz);
  const lx = LOCAL[0]!;
  const ly = LOCAL[1]!;
  const lz = LOCAL[2]!;
  if (shape instanceof SphereShape) {
    const length = StrictMath.hypot(lx, ly, lz);
    out.distance = length - shape.radius;
    if (length > 1e-12) rotateNormal(orientation, qo, lx / length, ly / length, lz / length, out);
    else rotateNormal(orientation, qo, 0, 1, 0, out);
    return;
  }
  if (shape instanceof CapsuleShape) {
    const cy = Math.max(-shape.halfHeight, Math.min(shape.halfHeight, ly));
    const dy = ly - cy;
    const length = StrictMath.hypot(lx, dy, lz);
    out.distance = length - shape.radius;
    if (length > 1e-12) rotateNormal(orientation, qo, lx / length, dy / length, lz / length, out);
    else rotateNormal(orientation, qo, 1, 0, 0, out);
    return;
  }
  if (shape instanceof BoxShape) {
    const h = shape.halfExtents;
    const qx = Math.max(-h.x, Math.min(h.x, lx));
    const qy = Math.max(-h.y, Math.min(h.y, ly));
    const qz = Math.max(-h.z, Math.min(h.z, lz));
    const dx = lx - qx;
    const dy = ly - qy;
    const dz = lz - qz;
    const outside = StrictMath.hypot(dx, dy, dz);
    if (outside > 0) {
      out.distance = outside;
      rotateNormal(orientation, qo, dx / outside, dy / outside, dz / outside, out);
      return;
    }
    // Inside: the nearest face.
    const fx = h.x - Math.abs(lx);
    const fy = h.y - Math.abs(ly);
    const fz = h.z - Math.abs(lz);
    if (fx <= fy && fx <= fz) {
      out.distance = -fx;
      rotateNormal(orientation, qo, lx < 0 ? -1 : 1, 0, 0, out);
    } else if (fy <= fz) {
      out.distance = -fy;
      rotateNormal(orientation, qo, 0, ly < 0 ? -1 : 1, 0, out);
    } else {
      out.distance = -fz;
      rotateNormal(orientation, qo, 0, 0, lz < 0 ? -1 : 1, out);
    }
    return;
  }
  if (shape instanceof ConvexHullShape) {
    const planes = shape.hull.planes;
    let best = -Infinity;
    let face = 0;
    for (let f = 0; f < shape.hull.faceCount; f++) {
      const d =
        planes[f * 4]! * lx +
        planes[f * 4 + 1]! * ly +
        planes[f * 4 + 2]! * lz -
        planes[f * 4 + 3]!;
      if (d > best) {
        best = d;
        face = f;
      }
    }
    if (best <= 0) {
      out.distance = best;
      rotateNormal(
        orientation,
        qo,
        planes[face * 4]!,
        planes[face * 4 + 1]!,
        planes[face * 4 + 2]!,
        out,
      );
      return;
    }
  }
  // GJK between the point and the shape's proxy.
  POINT_TRANSFORM[0] = px;
  POINT_TRANSFORM[1] = py;
  POINT_TRANSFORM[2] = pz;
  SHAPE_TRANSFORM.set(position.subarray(po, po + 3), 0);
  SHAPE_TRANSFORM.set(orientation.subarray(qo, qo + 4), 3);
  gjkDistance3(POINT_PROXY, POINT_TRANSFORM, shape.proxy, SHAPE_TRANSFORM, DISTANCE);
  const d = DISTANCE.distance;
  if (d > 1e-12) {
    out.distance = d - shape.proxy.radius;
    out.nx = (px - DISTANCE.pointB[0]!) / d;
    out.ny = (py - DISTANCE.pointB[1]!) / d;
    out.nz = (pz - DISTANCE.pointB[2]!) / d;
  } else {
    // Inside a custom shape's core: no reliable direction; report contact along +up.
    out.distance = -shape.proxy.radius;
    out.nx = 0;
    out.ny = 1;
    out.nz = 0;
  }
}
