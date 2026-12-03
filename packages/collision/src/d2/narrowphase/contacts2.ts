import { StrictMath } from "@ningy/physics-core";
import { SegmentDistance2, segmentDistance2 } from "@ningy/physics-geometry";
import { Vector2 } from "@ningy/physics-math";
import type { NarrowPhaseSettings } from "../../shared/narrowphase/contact-dispatcher.js";
import {
  type CapsuleShape2,
  MAX_POLYGON_VERTICES,
  type CircleShape2,
  type RoundedPolygon2,
  type Shape2,
} from "../shape/shapes2.js";
import type { ManifoldBuilder2, Pose2 } from "./manifold-builder2.js";

/**
 * Geometric tolerance of 2D contact generation (Box2D's linear slop). A
 * reference edge of B replaces A's only when it separates more by
 * 0.1·slop, and separated polygons closer than that are clipped instead of
 * treated as vertex–vertex, so normals between nearly touching vertices are
 * never normalized from a near-zero vector.
 */
export const LINEAR_SLOP2 = 0.005;

/** Module-private scratch; generators are not re-entrant. */
const LOCAL_B_VERTICES = new Float64Array(2 * MAX_POLYGON_VERTICES);
const LOCAL_B_NORMALS = new Float64Array(2 * MAX_POLYGON_VERTICES);
const SEGMENTS = new SegmentDistance2();
const V11 = new Vector2();
const V12 = new Vector2();
const V21 = new Vector2();
const V22 = new Vector2();

function makeId(a: number, b: number): number {
  return ((a & 0xff) << 8) | (b & 0xff);
}

/** Emits a contact given in A's local frame, converted to world space with A's pose. */
function emitLocal(
  pose: Pose2,
  nx: number,
  ny: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
  separation: number,
  id: number,
  out: ManifoldBuilder2,
): void {
  const c = pose.cos;
  const s = pose.sin;
  const p = pose.position;
  out.normal.set(c * nx - s * ny, s * nx + c * ny);
  out.add(
    p.x + c * ax - s * ay,
    p.y + s * ax + c * ay,
    p.x + c * bx - s * by,
    p.y + s * bx + c * by,
    separation,
    id,
  );
}

export function collideCircles2(
  a: Shape2,
  poseA: Pose2,
  b: Shape2,
  poseB: Pose2,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder2,
): void {
  const ra = (a as CircleShape2).radius;
  const rb = (b as CircleShape2).radius;
  const dx = poseB.position.x - poseA.position.x;
  const dy = poseB.position.y - poseA.position.y;
  const distance = StrictMath.hypot(dx, dy);
  if (distance - ra - rb > settings.speculativeDistance) return;
  const nx = distance > 1e-12 ? dx / distance : 0;
  const ny = distance > 1e-12 ? dy / distance : 1;
  out.normal.set(nx, ny);
  const pa = poseA.position;
  const pb = poseB.position;
  out.add(pa.x + nx * ra, pa.y + ny * ra, pb.x - nx * rb, pb.y - ny * rb, distance - ra - rb, 0);
}

/**
 * Capsule (A) against circle (B): the closest point of the core segment to
 * the circle centre, then a disc pair.
 */
export function collideCapsuleCircle2(
  a: Shape2,
  poseA: Pose2,
  b: Shape2,
  poseB: Pose2,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder2,
): void {
  const capsule = a as CapsuleShape2;
  const ra = capsule.radius;
  const rb = (b as CircleShape2).radius;
  // Circle centre in A's frame; the core segment is x = 0, y ∈ [−h, h].
  const tx = poseB.position.x - poseA.position.x;
  const ty = poseB.position.y - poseA.position.y;
  const cx = poseA.cos * tx + poseA.sin * ty;
  const cy = -poseA.sin * tx + poseA.cos * ty;
  const qy = Math.max(-capsule.halfHeight, Math.min(capsule.halfHeight, cy));
  const dx = cx;
  const dy = cy - qy;
  const distance = StrictMath.hypot(dx, dy);
  if (distance - ra - rb > settings.speculativeDistance) return;
  const nx = distance > 1e-12 ? dx / distance : 1;
  const ny = distance > 1e-12 ? dy / distance : 0;
  emitLocal(
    poseA,
    nx,
    ny,
    ra * nx,
    qy + ra * ny,
    cx - rb * nx,
    cy - rb * ny,
    distance - ra - rb,
    0,
    out,
  );
}

/**
 * Convex polygon (A) against circle (B), after Box2D's
 * b2CollidePolygonAndCircle: the edge of maximum separation selects a face
 * region; outside the polygon, a centre beyond either end of that edge is in
 * a vertex region and uses the vertex-to-centre direction as normal.
 */
export function collidePolygonCircle2(
  a: Shape2,
  poseA: Pose2,
  b: Shape2,
  poseB: Pose2,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder2,
): void {
  const polygon = a as Shape2 & RoundedPolygon2;
  const circleRadius = (b as CircleShape2).radius;
  const rp = polygon.radius;
  const radius = rp + circleRadius;
  // Circle centre in A's frame.
  const dx = poseB.position.x - poseA.position.x;
  const dy = poseB.position.y - poseA.position.y;
  const cx = poseA.cos * dx + poseA.sin * dy;
  const cy = -poseA.sin * dx + poseA.cos * dy;
  const v = polygon.vertices;
  const n = polygon.normals;
  let edge = 0;
  let separation = -Infinity;
  for (let i = 0; i < polygon.count; i++) {
    const s = n[2 * i]! * (cx - v[2 * i]!) + n[2 * i + 1]! * (cy - v[2 * i + 1]!);
    if (s > separation) {
      separation = s;
      edge = i;
    }
  }
  if (separation - radius > settings.speculativeDistance) return;
  const next = edge + 1 < polygon.count ? edge + 1 : 0;
  const v1x = v[2 * edge]!;
  const v1y = v[2 * edge + 1]!;
  const v2x = v[2 * next]!;
  const v2y = v[2 * next + 1]!;
  const u1 = (cx - v1x) * (v2x - v1x) + (cy - v1y) * (v2y - v1y);
  const u2 = (cx - v2x) * (v1x - v2x) + (cy - v2y) * (v1y - v2y);
  if ((u1 < 0 || u2 < 0) && separation > 1e-12) {
    // Vertex region: the centre lies beyond an end of the edge, outside the polygon.
    const vx = u1 < 0 ? v1x : v2x;
    const vy = u1 < 0 ? v1y : v2y;
    const distance = StrictMath.hypot(cx - vx, cy - vy);
    if (distance - radius > settings.speculativeDistance) return;
    const nx = (cx - vx) / distance;
    const ny = (cy - vy) / distance;
    emitLocal(
      poseA,
      nx,
      ny,
      vx + rp * nx,
      vy + rp * ny,
      cx - circleRadius * nx,
      cy - circleRadius * ny,
      distance - radius,
      makeId(u1 < 0 ? edge : next, 0),
      out,
    );
    return;
  }
  // Face region (the centre may be inside the polygon).
  const nx = n[2 * edge]!;
  const ny = n[2 * edge + 1]!;
  const depth = separation - rp;
  emitLocal(
    poseA,
    nx,
    ny,
    cx - depth * nx,
    cy - depth * ny,
    cx - circleRadius * nx,
    cy - circleRadius * ny,
    separation - radius,
    makeId(edge, 0),
    out,
  );
}

/**
 * Edge of `poly1` whose outward normal separates `poly2` the most: for each
 * edge, the smallest signed distance of poly2's vertices along its normal.
 * Returns the edge index and writes the separation to `result[0]`.
 */
function findMaxSeparation(
  v1: ArrayLike<number>,
  n1: ArrayLike<number>,
  count1: number,
  v2: ArrayLike<number>,
  count2: number,
  result: Float64Array,
): number {
  let bestEdge = 0;
  let best = -Infinity;
  for (let i = 0; i < count1; i++) {
    const nx = n1[2 * i]!;
    const ny = n1[2 * i + 1]!;
    const ox = v1[2 * i]!;
    const oy = v1[2 * i + 1]!;
    let smallest = Infinity;
    for (let j = 0; j < count2; j++) {
      const d = nx * (v2[2 * j]! - ox) + ny * (v2[2 * j + 1]! - oy);
      if (d < smallest) smallest = d;
    }
    if (smallest > best) {
      best = smallest;
      bestEdge = i;
    }
  }
  result[0] = best;
  return bestEdge;
}

/** Edge of a polygon whose normal is most anti-parallel to `(dx, dy)`. */
function incidentEdge(normals: ArrayLike<number>, count: number, dx: number, dy: number): number {
  let edge = 0;
  let minDot = Infinity;
  for (let i = 0; i < count; i++) {
    const d = dx * normals[2 * i]! + dy * normals[2 * i + 1]!;
    if (d < minDot) {
      minDot = d;
      edge = i;
    }
  }
  return edge;
}

const SEPARATION = new Float64Array(1);

/**
 * Rounded convex polygons (including capsules), after Box2D v3's
 * b2CollidePolygons, computed in A's local frame:
 *
 * 1. SAT over both polygons' edge normals; beyond the speculative distance
 *    plus both radii there is no contact.
 * 2. B's edge becomes the reference only if it separates more by 0.1·slop.
 * 3. Separated shapes, or two segments (capsule cores) whose SAT cannot see
 *    a gap along their common line: the closest features of the reference
 *    and incident edges decide. Vertex–vertex closest points give a single contact along
 *    the vertex direction (rounded corners); anything else is an edge case.
 * 4. Edge case: the incident edge is clipped to the reference edge's extent,
 *    giving up to two points whose separations account for both radii.
 */
export function collidePolygons2(
  a: Shape2,
  poseA: Pose2,
  b: Shape2,
  poseB: Pose2,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder2,
): void {
  const polyA = a as Shape2 & RoundedPolygon2;
  const polyB = b as Shape2 & RoundedPolygon2;
  // B in A's frame: R = R_Aᵀ R_B, d = R_Aᵀ (pB − pA).
  const rc = poseA.cos * poseB.cos + poseA.sin * poseB.sin;
  const rs = poseA.cos * poseB.sin - poseA.sin * poseB.cos;
  const tx = poseB.position.x - poseA.position.x;
  const ty = poseB.position.y - poseA.position.y;
  const dx = poseA.cos * tx + poseA.sin * ty;
  const dy = -poseA.sin * tx + poseA.cos * ty;
  const countA = polyA.count;
  const countB = polyB.count;
  const vA = polyA.vertices;
  const nA = polyA.normals;
  const vB = LOCAL_B_VERTICES;
  const nB = LOCAL_B_NORMALS;
  for (let j = 0; j < countB; j++) {
    const x = polyB.vertices[2 * j]!;
    const y = polyB.vertices[2 * j + 1]!;
    vB[2 * j] = rc * x - rs * y + dx;
    vB[2 * j + 1] = rs * x + rc * y + dy;
    const nx = polyB.normals[2 * j]!;
    const ny = polyB.normals[2 * j + 1]!;
    nB[2 * j] = rc * nx - rs * ny;
    nB[2 * j + 1] = rs * nx + rc * ny;
  }
  let edgeA = findMaxSeparation(vA, nA, countA, vB, countB, SEPARATION);
  const separationA = SEPARATION[0]!;
  let edgeB = findMaxSeparation(vB, nB, countB, vA, countA, SEPARATION);
  const separationB = SEPARATION[0]!;
  const radius = polyA.radius + polyB.radius;
  const limit = settings.speculativeDistance + radius;
  if (separationA > limit || separationB > limit) return;
  const flip = separationB > separationA + 0.1 * LINEAR_SLOP2;
  if (flip) edgeA = incidentEdge(nA, countA, nB[2 * edgeB]!, nB[2 * edgeB + 1]!);
  else edgeB = incidentEdge(nB, countB, nA[2 * edgeA]!, nA[2 * edgeA + 1]!);
  const i11 = edgeA;
  const i12 = edgeA + 1 < countA ? edgeA + 1 : 0;
  const i21 = edgeB;
  const i22 = edgeB + 1 < countB ? edgeB + 1 : 0;
  // SAT over edge normals is complete unless both shapes are segments
  // (capsule cores): those have no normal along their length, so collinear
  // disjoint cores report zero separation and the core distance decides.
  const isSegmentPair = countA === 2 && countB === 2;
  if (isSegmentPair || Math.max(separationA, separationB) > 0.1 * LINEAR_SLOP2) {
    V11.set(vA[2 * i11]!, vA[2 * i11 + 1]!);
    V12.set(vA[2 * i12]!, vA[2 * i12 + 1]!);
    V21.set(vB[2 * i21]!, vB[2 * i21 + 1]!);
    V22.set(vB[2 * i22]!, vB[2 * i22 + 1]!);
    const result = segmentDistance2(V11, V12, V21, V22, SEGMENTS);
    const f1 = result.fraction1;
    const f2 = result.fraction2;
    // The slop keeps the vertex direction normalizable; separated SAT
    // results always exceed it.
    const minDistance = 0.1 * LINEAR_SLOP2;
    if (
      (f1 === 0 || f1 === 1) &&
      (f2 === 0 || f2 === 1) &&
      result.distanceSquared > minDistance * minDistance
    ) {
      // Vertex–vertex: the rounded corners touch along the vertex direction.
      const pa = f1 === 0 ? V11 : V12;
      const pb = f2 === 0 ? V21 : V22;
      const distance = Math.sqrt(result.distanceSquared);
      if (distance > limit) return;
      const nx = (pb.x - pa.x) / distance;
      const ny = (pb.y - pa.y) / distance;
      const ra = polyA.radius;
      const rb = polyB.radius;
      emitLocal(
        poseA,
        nx,
        ny,
        pa.x + ra * nx,
        pa.y + ra * ny,
        pb.x - rb * nx,
        pb.y - rb * ny,
        distance - radius,
        makeId(f1 === 0 ? i11 : i12, f2 === 0 ? i21 : i22),
        out,
      );
      return;
    }
  }
  clipPolygons(
    vA,
    nA,
    countA,
    polyA.radius,
    vB,
    nB,
    countB,
    polyB.radius,
    edgeA,
    edgeB,
    flip,
    settings,
    poseA,
    out,
  );
}

/**
 * Clips the incident edge against the reference edge's extent (Box2D v3
 * b2ClipPolygons). The reference is A's `edgeA` unless `flip`, in which case
 * it is B's `edgeB`. Witnesses: incident core point minus its radius along
 * the normal, and its projection onto the reference edge plus the
 * reference radius.
 */
function clipPolygons(
  vA: ArrayLike<number>,
  nA: ArrayLike<number>,
  countA: number,
  radiusA: number,
  vB: ArrayLike<number>,
  nB: ArrayLike<number>,
  countB: number,
  radiusB: number,
  edgeA: number,
  edgeB: number,
  flip: boolean,
  settings: NarrowPhaseSettings,
  poseA: Pose2,
  out: ManifoldBuilder2,
): void {
  const v1 = flip ? vB : vA;
  const n1 = flip ? nB : nA;
  const count1 = flip ? countB : countA;
  const r1 = flip ? radiusB : radiusA;
  const v2 = flip ? vA : vB;
  const count2 = flip ? countA : countB;
  const r2 = flip ? radiusA : radiusB;
  const i11 = flip ? edgeB : edgeA;
  const i12 = i11 + 1 < count1 ? i11 + 1 : 0;
  const i21 = flip ? edgeA : edgeB;
  const i22 = i21 + 1 < count2 ? i21 + 1 : 0;
  const nx = n1[2 * i11]!;
  const ny = n1[2 * i11 + 1]!;
  const x11 = v1[2 * i11]!;
  const y11 = v1[2 * i11 + 1]!;
  const x21 = v2[2 * i21]!;
  const y21 = v2[2 * i21 + 1]!;
  const x22 = v2[2 * i22]!;
  const y22 = v2[2 * i22 + 1]!;
  // Tangent along the reference edge; the incident edge runs the opposite way.
  const tx = -ny;
  const ty = nx;
  const lower1 = 0;
  const upper1 = (v1[2 * i12]! - x11) * tx + (v1[2 * i12 + 1]! - y11) * ty;
  const upper2 = (x21 - x11) * tx + (y21 - y11) * ty;
  const lower2 = (x22 - x11) * tx + (y22 - y11) * ty;
  const span = upper2 - lower2;
  let lowerX = x22;
  let lowerY = y22;
  if (lower2 < lower1 && span > 1e-12) {
    const t = (lower1 - lower2) / span;
    lowerX = x22 + t * (x21 - x22);
    lowerY = y22 + t * (y21 - y22);
  }
  let upperX = x21;
  let upperY = y21;
  if (upper2 > upper1 && span > 1e-12) {
    const t = (upper1 - lower2) / span;
    upperX = x22 + t * (x21 - x22);
    upperY = y22 + t * (y21 - y22);
  }
  const limit = settings.speculativeDistance;
  const lowerId = flip ? makeId(i22, i11) : makeId(i11, i22);
  const upperId = flip ? makeId(i21, i12) : makeId(i12, i21);
  emitClipPoint(lowerX, lowerY, lowerId, x11, y11, nx, ny, r1, r2, flip, limit, poseA, out);
  emitClipPoint(upperX, upperY, upperId, x11, y11, nx, ny, r1, r2, flip, limit, poseA, out);
}

/**
 * Emits incident core point (px, py) against the reference line through
 * (x11, y11) with normal n, if its separation is within `limit`.
 */
function emitClipPoint(
  px: number,
  py: number,
  id: number,
  x11: number,
  y11: number,
  nx: number,
  ny: number,
  r1: number,
  r2: number,
  flip: boolean,
  limit: number,
  poseA: Pose2,
  out: ManifoldBuilder2,
): void {
  const depth = (px - x11) * nx + (py - y11) * ny;
  const separation = depth - r1 - r2;
  if (separation > limit) return;
  const on1x = px - (depth - r1) * nx;
  const on1y = py - (depth - r1) * ny;
  const on2x = px - r2 * nx;
  const on2y = py - r2 * ny;
  if (flip) emitLocal(poseA, -nx, -ny, on2x, on2y, on1x, on1y, separation, id, out);
  else emitLocal(poseA, nx, ny, on1x, on1y, on2x, on2y, separation, id, out);
}
