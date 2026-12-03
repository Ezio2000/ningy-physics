import {
  closestPointOnSegment,
  closestPointsSegmentBox,
  closestPointsSegmentSegment,
} from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
import type { BoxShape, CapsuleShape, Shape3 } from "../../shape/shapes3.js";
import type { NarrowPhaseSettings } from "../dispatch/contact-dispatcher3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";
import { capsuleSegment } from "./sphere-contacts.js";

/** Module-private temporaries; generators are not re-entrant. */
const P0 = new Vector3();
const P1 = new Vector3();
const Q0 = new Vector3();
const Q1 = new Vector3();
const C1 = new Vector3();
const C2 = new Vector3();
const DA = new Vector3();
const DB = new Vector3();
const N = new Vector3();
const T = new Vector3();
const S0 = new Vector3();
const S1 = new Vector3();
const ON_SEGMENT = new Vector3();
const ON_BOX = new Vector3();
const CLIP = new Vector3();

/** sin² of the angle below which segments or faces count as parallel (≈ 2.6°). */
const PARALLEL_SIN_SQUARED = 0.002;

/**
 * Capsule pair. Nearly parallel overlapping cores produce two points at the
 * ends of their common interval, so a capsule lying on another rests on a
 * line instead of rocking on one point.
 */
export function collideCapsuleCapsule(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const ca = a as CapsuleShape;
  const cb = b as CapsuleShape;
  capsuleSegment(ca, poseA, P0, P1);
  capsuleSegment(cb, poseB, Q0, Q1);
  const radii = ca.radius + cb.radius;
  const distanceSquared = closestPointsSegmentSegment(P0, P1, Q0, Q1, C1, C2);
  const reach = radii + settings.speculativeDistance;
  if (distanceSquared > reach * reach) return;
  const da = DA.subVectors(P1, P0);
  const db = DB.subVectors(Q1, Q0);
  const n = out.normal;
  const distance = Math.sqrt(distanceSquared);
  if (distance > 1e-9) {
    n.subVectors(C2, C1).scale(1 / distance);
  } else {
    // Intersecting cores: separate along the common perpendicular, oriented A → B.
    n.crossVectors(da, db);
    if (n.normalize() === 0) {
      // Parallel cores: any direction perpendicular to A's axis.
      n.set(-da.y, da.x, 0);
      if (n.normalize() === 0) n.set(0, 1, 0);
    }
    if (n.dot(T.subVectors(poseB.position, poseA.position)) < 0) n.negate();
  }
  const cross = T.crossVectors(da, db).lengthSquared();
  const isParallel = cross < PARALLEL_SIN_SQUARED * da.lengthSquared() * db.lengthSquared();
  if (isParallel) {
    // Common interval along A's axis of B's endpoints projected onto it.
    const lengthSquared = da.lengthSquared();
    const t0 = T.subVectors(Q0, P0).dot(da) / lengthSquared;
    const t1 = T.subVectors(Q1, P0).dot(da) / lengthSquared;
    const lo = Math.max(0, Math.min(t0, t1));
    const hi = Math.min(1, Math.max(t0, t1));
    if (hi - lo > 1e-3) {
      addCapsulePoint(P0, da, lo, Q0, Q1, ca.radius, cb.radius, n, out, 1);
      addCapsulePoint(P0, da, hi, Q0, Q1, ca.radius, cb.radius, n, out, 2);
      return;
    }
  }
  out.add(
    C1.x + n.x * ca.radius,
    C1.y + n.y * ca.radius,
    C1.z + n.z * ca.radius,
    C2.x - n.x * cb.radius,
    C2.y - n.y * cb.radius,
    C2.z - n.z * cb.radius,
    distance - radii,
    0,
  );
}

function addCapsulePoint(
  p0: Vector3,
  da: Vector3,
  t: number,
  q0: Vector3,
  q1: Vector3,
  ra: number,
  rb: number,
  n: Vector3,
  out: ManifoldBuilder3,
  id: number,
): void {
  const onA = S0.copy(p0).addScaled(da, t);
  const onB = S1;
  closestPointOnSegment(onA, q0, q1, onB);
  const separation = T.subVectors(onB, onA).dot(n) - ra - rb;
  out.add(
    onA.x + n.x * ra,
    onA.y + n.y * ra,
    onA.z + n.z * ra,
    onB.x - n.x * rb,
    onB.y - n.y * rb,
    onB.z - n.z * rb,
    separation,
    id,
  );
}

/**
 * Capsule (A) against box (B), computed in the box frame.
 *
 * - Core segment outside the box: exact closest points give the normal and
 *   distance. If the segment lies nearly parallel to the box face it is
 *   resting on, it is clipped to that face's rectangle for a two-point
 *   manifold.
 * - Core segment entering the box: separating-axis test over the three face
 *   normals and the three segment × edge axes picks the axis of least
 *   penetration; face axes clip the segment against the face, edge axes use
 *   the closest points between the segment and the box edge.
 */
export function collideCapsuleBox(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const capsule = a as CapsuleShape;
  const h = (b as BoxShape).halfExtents;
  const m = poseB.matrix;
  const r = capsule.radius;
  capsuleSegment(capsule, poseA, P0, P1);
  const s0 = m.transformVectorTransposed(S0.subVectors(P0, poseB.position), S0);
  const s1 = m.transformVectorTransposed(S1.subVectors(P1, poseB.position), S1);
  const distanceSquared = closestPointsSegmentBox(s0, s1, h, ON_SEGMENT, ON_BOX);
  const localNormal = N;
  const reach = r + settings.speculativeDistance;
  if (distanceSquared > 0) {
    if (distanceSquared > reach * reach) return;
    const distance = Math.sqrt(distanceSquared);
    localNormal.subVectors(ON_BOX, ON_SEGMENT).scale(1 / distance);
    // Face of the box facing the capsule: largest component of −n.
    const axis = T.copy(localNormal).maxAxis();
    const component = localNormal.getComponent(axis);
    const direction = DA.subVectors(s1, s0);
    const along = direction.getComponent(axis);
    if (
      component * component > 0.98 &&
      along * along < PARALLEL_SIN_SQUARED * direction.lengthSquared()
    ) {
      const sign = component > 0 ? -1 : 1;
      if (clipSegmentToFace(s0, direction, h, axis, sign, r, poseB, out)) return;
    }
    emitLocal(ON_SEGMENT, ON_BOX, localNormal, r, distance - r, poseB, out, 0);
    return;
  }
  // Deep case: separating axis test with the capsule core.
  const direction = DA.subVectors(s1, s0);
  let bestSeparation = -Infinity;
  let bestAxis = 0;
  for (let axis = 0; axis < 3; axis++) {
    const extent = h.getComponent(axis);
    const a0 = s0.getComponent(axis);
    const a1 = s1.getComponent(axis);
    const separation = Math.max(Math.min(a0, a1) - extent, -extent - Math.max(a0, a1));
    if (separation > bestSeparation) {
      bestSeparation = separation;
      bestAxis = axis;
      // The box lies opposite the side holding the segment's midpoint.
      localNormal.setZero().setComponent(axis, a0 + a1 > 0 ? -1 : 1);
    }
  }
  let edgeAxis = -1;
  for (let axis = 0; axis < 3; axis++) {
    const l = T.setZero().setComponent(axis, 1).crossVectors(direction, T);
    if (l.normalize() < 1e-6 * direction.length()) continue;
    const boxRadius = h.x * Math.abs(l.x) + h.y * Math.abs(l.y) + h.z * Math.abs(l.z);
    const a0 = s0.dot(l);
    const a1 = s1.dot(l);
    const separation = Math.max(Math.min(a0, a1) - boxRadius, -boxRadius - Math.max(a0, a1));
    if (separation > bestSeparation + settings.edgeAxisTolerance) {
      bestSeparation = separation;
      edgeAxis = axis;
      localNormal.copy(l);
      if (a0 + a1 > 0) localNormal.negate();
    }
  }
  if (bestSeparation - r > settings.speculativeDistance) return;
  if (edgeAxis < 0) {
    const sign = localNormal.getComponent(bestAxis) > 0 ? -1 : 1;
    if (clipSegmentToFace(s0, direction, h, bestAxis, sign, r, poseB, out)) return;
    // The core crosses the box beside the face rectangle: use its point inside the box.
    emitFacePoint(ON_SEGMENT, h, bestAxis, sign, r, poseB, out, 6);
    return;
  }
  // Edge axis: the box edge along `edgeAxis` that is extreme toward the capsule (−n).
  const e0 = Q0;
  const e1 = Q1;
  for (let k = 0; k < 3; k++) {
    const extent = h.getComponent(k);
    const value = localNormal.getComponent(k) > 0 ? -extent : extent;
    e0.setComponent(k, k === edgeAxis ? -extent : value);
    e1.setComponent(k, k === edgeAxis ? extent : value);
  }
  closestPointsSegmentSegment(s0, s1, e0, e1, C1, C2);
  const separation = T.subVectors(C2, C1).dot(localNormal) - r;
  emitLocal(C1, C2, localNormal, r, separation, poseB, out, 8 + edgeAxis);
}

/**
 * Clips the core segment `s0 + t·d` to the rectangle of the box face with
 * outward normal `sign·e_axis` and emits up to two points. Returns false when
 * the segment misses the rectangle.
 */
function clipSegmentToFace(
  s0: Vector3,
  d: Vector3,
  h: Readonly<Vector3>,
  axis: number,
  sign: number,
  radius: number,
  pose: Pose3,
  out: ManifoldBuilder3,
): boolean {
  let lo = 0;
  let hi = 1;
  for (let k = 0; k < 3; k++) {
    if (k === axis) continue;
    const start = s0.getComponent(k);
    const delta = d.getComponent(k);
    const extent = h.getComponent(k);
    if (Math.abs(delta) < 1e-12) {
      if (start < -extent || start > extent) return false;
      continue;
    }
    let ta = (-extent - start) / delta;
    let tb = (extent - start) / delta;
    if (ta > tb) {
      const t = ta;
      ta = tb;
      tb = t;
    }
    lo = Math.max(lo, ta);
    hi = Math.min(hi, tb);
    if (lo > hi) return false;
  }
  emitFacePoint(CLIP.copy(s0).addScaled(d, lo), h, axis, sign, radius, pose, out, 4);
  if (hi - lo > 1e-6)
    emitFacePoint(CLIP.copy(s0).addScaled(d, hi), h, axis, sign, radius, pose, out, 5);
  return true;
}

/**
 * Emits the contact of box-frame core point `core` against the face plane
 * with outward normal `sign·e_axis`: separation = signed distance to the
 * plane minus the capsule radius.
 */
function emitFacePoint(
  core: Vector3,
  h: Readonly<Vector3>,
  axis: number,
  sign: number,
  radius: number,
  pose: Pose3,
  out: ManifoldBuilder3,
  id: number,
): void {
  const face = sign * h.getComponent(axis);
  const onBox = C2.copy(core).setComponent(axis, face);
  const normal = T.setZero().setComponent(axis, -sign);
  const separation = sign * (core.getComponent(axis) - face) - radius;
  emitLocal(core, onBox, normal, radius, separation, pose, out, id);
}

/** Converts a box-frame contact (core point, box point, normal A→B) to world space and emits it. */
function emitLocal(
  onSegment: Vector3,
  onBox: Vector3,
  localNormal: Vector3,
  radius: number,
  separation: number,
  pose: Pose3,
  out: ManifoldBuilder3,
  id: number,
): void {
  const m = pose.matrix;
  const p = pose.position;
  const n = m.transformVector(localNormal, out.normal);
  const a = m.transformVector(onSegment, P0).add(p).addScaled(n, radius);
  const b = m.transformVector(onBox, P1).add(p);
  out.add(a.x, a.y, a.z, b.x, b.y, b.z, separation, id);
}
