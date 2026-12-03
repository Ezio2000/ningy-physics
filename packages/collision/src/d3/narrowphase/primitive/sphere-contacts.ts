import { closestPointOnSegment } from "@ningy/physics-geometry";
import { Vector3, type Vector3Like } from "@ningy/physics-math";
import type { BoxShape, CapsuleShape, Shape3, SphereShape } from "../../shape/shapes3.js";
import type { NarrowPhaseSettings } from "../dispatch/contact-dispatcher3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";

/** Module-private temporaries; generators are not re-entrant. */
const A = new Vector3();
const B = new Vector3();
const LOCAL = new Vector3();
const CLOSEST = new Vector3();

/**
 * Contact of two spheres (centres `ca`, `cb`). A coincident pair gets an
 * arbitrary but fixed normal (+Y) so the solver still separates them.
 */
export function addSpherePair(
  ca: Vector3Like,
  ra: number,
  cb: Vector3Like,
  rb: number,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
  id: number,
): void {
  const dx = cb.x - ca.x;
  const dy = cb.y - ca.y;
  const dz = cb.z - ca.z;
  const distanceSquared = dx * dx + dy * dy + dz * dz;
  const reach = ra + rb + settings.speculativeDistance;
  if (distanceSquared > reach * reach) return;
  const distance = Math.sqrt(distanceSquared);
  const n = out.normal;
  if (distance > 1e-12) n.set(dx / distance, dy / distance, dz / distance);
  else n.set(0, 1, 0);
  out.add(
    ca.x + n.x * ra,
    ca.y + n.y * ra,
    ca.z + n.z * ra,
    cb.x - n.x * rb,
    cb.y - n.y * rb,
    cb.z - n.z * rb,
    distance - ra - rb,
    id,
  );
}

export function collideSphereSphere(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  addSpherePair(
    poseA.position,
    (a as SphereShape).radius,
    poseB.position,
    (b as SphereShape).radius,
    settings,
    out,
    0,
  );
}

/** Sphere against the capsule's core segment, then as two spheres. */
export function collideSphereCapsule(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const capsule = b as CapsuleShape;
  capsuleSegment(capsule, poseB, A, B);
  closestPointOnSegment(poseA.position, A, B, CLOSEST);
  addSpherePair(
    poseA.position,
    (a as SphereShape).radius,
    CLOSEST,
    capsule.radius,
    settings,
    out,
    0,
  );
}

/**
 * Sphere against box. Outside the box the contact is the closest box point;
 * with the centre inside, the sphere is pushed out through the face of least
 * penetration, so deep contacts keep a well-defined normal.
 */
export function collideSphereBox(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const radius = (a as SphereShape).radius;
  const h = (b as BoxShape).halfExtents;
  const m = poseB.matrix;
  const p = m.transformVectorTransposed(LOCAL.subVectors(poseA.position, poseB.position), LOCAL);
  const q = CLOSEST.set(
    Math.max(-h.x, Math.min(h.x, p.x)),
    Math.max(-h.y, Math.min(h.y, p.y)),
    Math.max(-h.z, Math.min(h.z, p.z)),
  );
  const dx = p.x - q.x;
  const dy = p.y - q.y;
  const dz = p.z - q.z;
  const distanceSquared = dx * dx + dy * dy + dz * dz;
  let separation: number;
  const n = out.normal;
  if (distanceSquared > 0) {
    const distance = Math.sqrt(distanceSquared);
    separation = distance - radius;
    if (separation > settings.speculativeDistance) return;
    // Normal from sphere (A) to box (B) is from the centre toward the box surface.
    n.set(-dx / distance, -dy / distance, -dz / distance);
  } else {
    // Centre inside: leave through the nearest face.
    const gx = h.x - Math.abs(p.x);
    const gy = h.y - Math.abs(p.y);
    const gz = h.z - Math.abs(p.z);
    if (gx <= gy && gx <= gz) {
      const s = p.x < 0 ? -1 : 1;
      q.x = s * h.x;
      n.set(-s, 0, 0);
      separation = -gx - radius;
    } else if (gy <= gz) {
      const s = p.y < 0 ? -1 : 1;
      q.y = s * h.y;
      n.set(0, -s, 0);
      separation = -gy - radius;
    } else {
      const s = p.z < 0 ? -1 : 1;
      q.z = s * h.z;
      n.set(0, 0, -s);
      separation = -gz - radius;
    }
  }
  m.transformVector(n, n);
  m.transformVector(q, q).add(poseB.position);
  const c = poseA.position;
  out.add(c.x + n.x * radius, c.y + n.y * radius, c.z + n.z * radius, q.x, q.y, q.z, separation, 0);
}

/** World endpoints of a capsule's core segment (local ±Y). */
export function capsuleSegment(
  capsule: CapsuleShape,
  pose: Pose3,
  bottom: Vector3,
  top: Vector3,
): void {
  const h = capsule.halfHeight;
  const m = pose.matrix;
  const ax = m.m01 * h;
  const ay = m.m11 * h;
  const az = m.m21 * h;
  const c = pose.position;
  bottom.set(c.x - ax, c.y - ay, c.z - az);
  top.set(c.x + ax, c.y + ay, c.z + az);
}
