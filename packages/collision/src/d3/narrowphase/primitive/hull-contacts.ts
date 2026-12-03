import { StrictMath } from "@ningy/physics-core";
import {
  type ConvexHull3,
  DistanceOutput3,
  PenetrationOutput3,
  closestPointsSegmentSegment,
  epaPenetration3,
  gjkDistance3,
} from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
import type { CapsuleShape, Shape3, SphereShape } from "../../shape/shapes3.js";
import type { NarrowPhaseSettings } from "../dispatch/contact-dispatcher3.js";
import { MAX_HULL_VERTICES } from "./hull-limits.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";

/** Shapes that expose a polyhedron: boxes and convex hulls. */
interface PolyhedralShape extends Shape3 {
  readonly hull: ConvexHull3;
}

// Module-private scratch, sized for MAX_HULL_VERTICES; generators are not re-entrant.
const VERTICES_A = new Float64Array(MAX_HULL_VERTICES * 3);
const VERTICES_B = new Float64Array(MAX_HULL_VERTICES * 3);
const PLANES_A = new Float64Array(MAX_HULL_VERTICES * 8);
const PLANES_B = new Float64Array(MAX_HULL_VERTICES * 8);
const CENTROID_A = new Float64Array(3);
const CENTROID_B = new Float64Array(3);
const POLYGON = new Float64Array(64 * 3);
const POLYGON_ID = new Int32Array(64);
const CLIPPED = new Float64Array(64 * 3);
const CLIPPED_ID = new Int32Array(64);
const TRANSFORM_A = new Float64Array(7);
const TRANSFORM_B = new Float64Array(7);
const DISTANCE = new DistanceOutput3();
const PENETRATION = new PenetrationOutput3();
const E0 = new Vector3();
const E1 = new Vector3();
const F0 = new Vector3();
const F1 = new Vector3();
const W0 = new Vector3();
const W1 = new Vector3();

/** Incident vertices this close outside a reference side plane are kept (see box–box). */
const CLIP_TOLERANCE = 1e-6;
/** A face axis wins over a slightly better B face unless B's separates more by this. */
const FACE_PREFERENCE = 1e-4;

/** Hull vertices and face planes of `shape` in world space. */
function loadHull(
  hull: ConvexHull3,
  pose: Pose3,
  vertices: Float64Array,
  planes: Float64Array,
  centroid: Float64Array,
): void {
  const m = pose.matrix;
  const p = pose.position;
  const v = hull.vertices;
  for (let i = 0; i < v.length; i += 3) {
    const x = v[i]!;
    const y = v[i + 1]!;
    const z = v[i + 2]!;
    vertices[i] = p.x + m.m00 * x + m.m01 * y + m.m02 * z;
    vertices[i + 1] = p.y + m.m10 * x + m.m11 * y + m.m12 * z;
    vertices[i + 2] = p.z + m.m20 * x + m.m21 * y + m.m22 * z;
  }
  const q = hull.planes;
  for (let f = 0; f < hull.faceCount; f++) {
    const x = q[f * 4]!;
    const y = q[f * 4 + 1]!;
    const z = q[f * 4 + 2]!;
    const nx = m.m00 * x + m.m01 * y + m.m02 * z;
    const ny = m.m10 * x + m.m11 * y + m.m12 * z;
    const nz = m.m20 * x + m.m21 * y + m.m22 * z;
    planes[f * 4] = nx;
    planes[f * 4 + 1] = ny;
    planes[f * 4 + 2] = nz;
    planes[f * 4 + 3] = q[f * 4 + 3]! + nx * p.x + ny * p.y + nz * p.z;
  }
  const c = hull.centroid;
  centroid[0] = p.x + m.m00 * c[0]! + m.m01 * c[1]! + m.m02 * c[2]!;
  centroid[1] = p.y + m.m10 * c[0]! + m.m11 * c[1]! + m.m12 * c[2]!;
  centroid[2] = p.z + m.m20 * c[0]! + m.m21 * c[1]! + m.m22 * c[2]!;
}

/** Face of `hull` (world planes) whose plane the other vertex set penetrates least. */
function queryFaces(
  hull: ConvexHull3,
  planes: Float64Array,
  other: ConvexHull3,
  otherVertices: Float64Array,
): { separation: number; face: number } {
  let best = -Infinity;
  let bestFace = 0;
  const count = other.vertexCount;
  for (let f = 0; f < hull.faceCount; f++) {
    const nx = planes[f * 4]!;
    const ny = planes[f * 4 + 1]!;
    const nz = planes[f * 4 + 2]!;
    let min = Infinity;
    for (let i = 0; i < count; i++) {
      const d =
        nx * otherVertices[i * 3]! +
        ny * otherVertices[i * 3 + 1]! +
        nz * otherVertices[i * 3 + 2]!;
      if (d < min) min = d;
    }
    const separation = min - planes[f * 4 + 3]!;
    if (separation > best) {
      best = separation;
      bestFace = f;
    }
  }
  FACE_RESULT.separation = best;
  FACE_RESULT.face = bestFace;
  return FACE_RESULT;
}
const FACE_RESULT = { separation: 0, face: 0 };

/**
 * Edge pairs whose Gauss-map arcs intersect form faces of the Minkowski
 * difference; only those can be separating axes (Gregorius, GDC 2013). The
 * arc of an edge of A joins its two face normals; B's arcs are negated.
 */
function queryEdges(
  hullA: ConvexHull3,
  planesA: Float64Array,
  verticesA: Float64Array,
  hullB: ConvexHull3,
  planesB: Float64Array,
  verticesB: Float64Array,
  limit: number,
): void {
  EDGE_RESULT.separation = -Infinity;
  EDGE_RESULT.edgeA = -1;
  EDGE_RESULT.edgeB = -1;
  const ea = hullA.edges;
  const eb = hullB.edges;
  for (let i = 0; i < hullA.edgeCount; i++) {
    const fa = ea[i * 4 + 2]! * 4;
    const fb = ea[i * 4 + 3]! * 4;
    const ax = planesA[fa]!;
    const ay = planesA[fa + 1]!;
    const az = planesA[fa + 2]!;
    const bx = planesA[fb]!;
    const by = planesA[fb + 1]!;
    const bz = planesA[fb + 2]!;
    // b × a spans the plane of arc AB.
    const bax = by * az - bz * ay;
    const bay = bz * ax - bx * az;
    const baz = bx * ay - by * ax;
    const p0 = ea[i * 4]! * 3;
    const p1 = ea[i * 4 + 1]! * 3;
    const e1x = verticesA[p1]! - verticesA[p0]!;
    const e1y = verticesA[p1 + 1]! - verticesA[p0 + 1]!;
    const e1z = verticesA[p1 + 2]! - verticesA[p0 + 2]!;
    for (let j = 0; j < hullB.edgeCount; j++) {
      const fc = eb[j * 4 + 2]! * 4;
      const fd = eb[j * 4 + 3]! * 4;
      const cx = -planesB[fc]!;
      const cy = -planesB[fc + 1]!;
      const cz = -planesB[fc + 2]!;
      const dx = -planesB[fd]!;
      const dy = -planesB[fd + 1]!;
      const dz = -planesB[fd + 2]!;
      const dcx = dy * cz - dz * cy;
      const dcy = dz * cx - dx * cz;
      const dcz = dx * cy - dy * cx;
      const cba = cx * bax + cy * bay + cz * baz;
      const dba = dx * bax + dy * bay + dz * baz;
      const adc = ax * dcx + ay * dcy + az * dcz;
      const bdc = bx * dcx + by * dcy + bz * dcz;
      if (!(cba * dba < 0 && adc * bdc < 0 && cba * bdc > 0)) continue;
      const q0 = eb[j * 4]! * 3;
      const q1 = eb[j * 4 + 1]! * 3;
      const e2x = verticesB[q1]! - verticesB[q0]!;
      const e2y = verticesB[q1 + 1]! - verticesB[q0 + 1]!;
      const e2z = verticesB[q1 + 2]! - verticesB[q0 + 2]!;
      let nx = e1y * e2z - e1z * e2y;
      let ny = e1z * e2x - e1x * e2z;
      let nz = e1x * e2y - e1y * e2x;
      const length = StrictMath.hypot(nx, ny, nz);
      // Parallel edges: the face queries cover this direction.
      if (length < 1e-6 * StrictMath.hypot(e1x, e1y, e1z) * StrictMath.hypot(e2x, e2y, e2z))
        continue;
      nx /= length;
      ny /= length;
      nz /= length;
      // Orient away from A.
      if (
        nx * (verticesA[p0]! - CENTROID_A[0]!) +
          ny * (verticesA[p0 + 1]! - CENTROID_A[1]!) +
          nz * (verticesA[p0 + 2]! - CENTROID_A[2]!) <
        0
      ) {
        nx = -nx;
        ny = -ny;
        nz = -nz;
      }
      const separation =
        nx * (verticesB[q0]! - verticesA[p0]!) +
        ny * (verticesB[q0 + 1]! - verticesA[p0 + 1]!) +
        nz * (verticesB[q0 + 2]! - verticesA[p0 + 2]!);
      if (separation > EDGE_RESULT.separation) {
        EDGE_RESULT.separation = separation;
        EDGE_RESULT.edgeA = i;
        EDGE_RESULT.edgeB = j;
        EDGE_RESULT.normal[0] = nx;
        EDGE_RESULT.normal[1] = ny;
        EDGE_RESULT.normal[2] = nz;
        if (separation > limit) return;
      }
    }
  }
}
const EDGE_RESULT = { separation: 0, edgeA: -1, edgeB: -1, normal: new Float64Array(3) };

/**
 * Contact of two polyhedra (boxes or convex hulls) by the separating axis
 * theorem: face normals of both, then the edge pairs that pass the
 * Gauss-map test. As for boxes, the best face axis wins unless an edge axis
 * separates more by `edgeAxisTolerance`. Face case: the incident face (the
 * other hull's face most anti-parallel to the reference normal) is clipped
 * against the reference face's side planes; edge case: closest points of the
 * two edges. Ids encode the reference face and the clipped features so warm
 * starting survives across steps.
 */
export function collideHullHull(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const hullA = (a as PolyhedralShape).hull;
  const hullB = (b as PolyhedralShape).hull;
  loadHull(hullA, poseA, VERTICES_A, PLANES_A, CENTROID_A);
  loadHull(hullB, poseB, VERTICES_B, PLANES_B, CENTROID_B);
  const limit = settings.speculativeDistance;
  const facesA = queryFaces(hullA, PLANES_A, hullB, VERTICES_B);
  const separationA = facesA.separation;
  const faceA = facesA.face;
  if (separationA > limit) return;
  const facesB = queryFaces(hullB, PLANES_B, hullA, VERTICES_A);
  const separationB = facesB.separation;
  const faceB = facesB.face;
  if (separationB > limit) return;
  queryEdges(hullA, PLANES_A, VERTICES_A, hullB, PLANES_B, VERTICES_B, limit);
  if (EDGE_RESULT.separation > limit) return;
  const faceSeparation = Math.max(separationA, separationB);
  if (
    EDGE_RESULT.edgeA >= 0 &&
    EDGE_RESULT.separation > faceSeparation + settings.edgeAxisTolerance
  ) {
    addEdgeContact(hullA, hullB, out);
    return;
  }
  if (separationB > separationA + FACE_PREFERENCE) {
    clipFaces(hullB, PLANES_B, VERTICES_B, faceB, hullA, PLANES_A, VERTICES_A, limit, true, out);
  } else {
    clipFaces(hullA, PLANES_A, VERTICES_A, faceA, hullB, PLANES_B, VERTICES_B, limit, false, out);
  }
}

function addEdgeContact(hullA: ConvexHull3, hullB: ConvexHull3, out: ManifoldBuilder3): void {
  const { edgeA, edgeB, normal, separation } = EDGE_RESULT;
  const ea = hullA.edges;
  const eb = hullB.edges;
  E0.fromArray(VERTICES_A, ea[edgeA * 4]! * 3);
  E1.fromArray(VERTICES_A, ea[edgeA * 4 + 1]! * 3);
  F0.fromArray(VERTICES_B, eb[edgeB * 4]! * 3);
  F1.fromArray(VERTICES_B, eb[edgeB * 4 + 1]! * 3);
  closestPointsSegmentSegment(E0, E1, F0, F1, W0, W1);
  out.normal.set(normal[0]!, normal[1]!, normal[2]!);
  out.add(W0.x, W0.y, W0.z, W1.x, W1.y, W1.z, separation, 0x40000000 | (edgeA << 12) | edgeB);
}

/**
 * Clips the incident face of `incident` against reference face `face` of
 * `reference` and adds the points below the speculative distance. When the
 * reference hull is B (`isFlipped`), A and B are swapped in the output.
 */
function clipFaces(
  reference: ConvexHull3,
  referencePlanes: Float64Array,
  referenceVertices: Float64Array,
  face: number,
  incident: ConvexHull3,
  incidentPlanes: Float64Array,
  incidentVertices: Float64Array,
  limit: number,
  isFlipped: boolean,
  out: ManifoldBuilder3,
): void {
  const nx = referencePlanes[face * 4]!;
  const ny = referencePlanes[face * 4 + 1]!;
  const nz = referencePlanes[face * 4 + 2]!;
  const offset = referencePlanes[face * 4 + 3]!;
  // Incident face: most anti-parallel to the reference normal.
  let incidentFace = 0;
  let minDot = Infinity;
  for (let f = 0; f < incident.faceCount; f++) {
    const d =
      nx * incidentPlanes[f * 4]! +
      ny * incidentPlanes[f * 4 + 1]! +
      nz * incidentPlanes[f * 4 + 2]!;
    if (d < minDot) {
      minDot = d;
      incidentFace = f;
    }
  }
  let count = 0;
  const start = incident.faceStart[incidentFace]!;
  const end = incident.faceStart[incidentFace + 1]!;
  for (let k = start; k < end && count < 64; k++) {
    const v = incident.faceVertices[k]! * 3;
    POLYGON[count * 3] = incidentVertices[v]!;
    POLYGON[count * 3 + 1] = incidentVertices[v + 1]!;
    POLYGON[count * 3 + 2] = incidentVertices[v + 2]!;
    // Vertex feature: incident face and loop position.
    POLYGON_ID[count] = (incidentFace << 8) | (k - start);
    count++;
  }
  // Side planes of the reference face: s = edge × n points outward.
  const rStart = reference.faceStart[face]!;
  const rEnd = reference.faceStart[face + 1]!;
  const sides = rEnd - rStart;
  for (let k = 0; k < sides && count > 0; k++) {
    const i0 = reference.faceVertices[rStart + k]! * 3;
    const i1 = reference.faceVertices[rStart + ((k + 1) % sides)]! * 3;
    const ex = referenceVertices[i1]! - referenceVertices[i0]!;
    const ey = referenceVertices[i1 + 1]! - referenceVertices[i0 + 1]!;
    const ez = referenceVertices[i1 + 2]! - referenceVertices[i0 + 2]!;
    let sx = ey * nz - ez * ny;
    let sy = ez * nx - ex * nz;
    let sz = ex * ny - ey * nx;
    const length = StrictMath.hypot(sx, sy, sz);
    sx /= length;
    sy /= length;
    sz /= length;
    const side =
      sx * referenceVertices[i0]! +
      sy * referenceVertices[i0 + 1]! +
      sz * referenceVertices[i0 + 2]!;
    count = clipPolygon(count, sx, sy, sz, side + CLIP_TOLERANCE, k);
  }
  out.normal.set(isFlipped ? -nx : nx, isFlipped ? -ny : ny, isFlipped ? -nz : nz);
  const flip = isFlipped ? 0x80000000 : 0;
  for (let i = 0; i < count; i++) {
    const px = POLYGON[i * 3]!;
    const py = POLYGON[i * 3 + 1]!;
    const pz = POLYGON[i * 3 + 2]!;
    const separation = nx * px + ny * py + nz * pz - offset;
    if (separation > limit) continue;
    // Point on the reference face below the incident point.
    const rx = px - separation * nx;
    const ry = py - separation * ny;
    const rz = pz - separation * nz;
    const id = flip | ((face & 0x3ff) << 20) | (POLYGON_ID[i]! & 0xfffff);
    if (isFlipped) out.add(px, py, pz, rx, ry, rz, separation, id);
    else out.add(rx, ry, rz, px, py, pz, separation, id);
  }
}

/**
 * Sutherland–Hodgman step: keeps the part of POLYGON with s·p ≤ offset.
 * Intersection points get ids from the crossing incident edge and the
 * reference side, so they stay stable while the same features cross.
 */
function clipPolygon(
  count: number,
  sx: number,
  sy: number,
  sz: number,
  offset: number,
  side: number,
): number {
  let kept = 0;
  for (let i = 0; i < count; i++) {
    const j = (i + 1) % count;
    const di = sx * POLYGON[i * 3]! + sy * POLYGON[i * 3 + 1]! + sz * POLYGON[i * 3 + 2]! - offset;
    const dj = sx * POLYGON[j * 3]! + sy * POLYGON[j * 3 + 1]! + sz * POLYGON[j * 3 + 2]! - offset;
    if (di <= 0 && kept < 64) {
      CLIPPED[kept * 3] = POLYGON[i * 3]!;
      CLIPPED[kept * 3 + 1] = POLYGON[i * 3 + 1]!;
      CLIPPED[kept * 3 + 2] = POLYGON[i * 3 + 2]!;
      CLIPPED_ID[kept++] = POLYGON_ID[i]!;
    }
    if (di * dj < 0 && kept < 64) {
      const t = di / (di - dj);
      for (let k = 0; k < 3; k++) {
        CLIPPED[kept * 3 + k] =
          POLYGON[i * 3 + k]! + t * (POLYGON[j * 3 + k]! - POLYGON[i * 3 + k]!);
      }
      CLIPPED_ID[kept++] = 0x80000 | ((POLYGON_ID[i]! & 0xff) << 8) | (side & 0xff);
    }
  }
  POLYGON.set(CLIPPED.subarray(0, kept * 3));
  POLYGON_ID.set(CLIPPED_ID.subarray(0, kept));
  return kept;
}

// ---------------------------------------------------- rounded shapes vs hull

function loadTransform(pose: Pose3, out: Float64Array): void {
  out[0] = pose.position.x;
  out[1] = pose.position.y;
  out[2] = pose.position.z;
  out[3] = pose.rotation.x;
  out[4] = pose.rotation.y;
  out[5] = pose.rotation.z;
  out[6] = pose.rotation.w;
}

/**
 * Sphere (A) against a polyhedron (B). Outside: GJK gives the exact closest
 * point of the hull to the centre. Inside: the face whose plane the centre
 * is closest to (deepest face) gives the normal.
 */
export function collideSphereHull(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const radius = (a as SphereShape).radius;
  const hull = (b as PolyhedralShape).hull;
  loadHull(hull, poseB, VERTICES_B, PLANES_B, CENTROID_B);
  const c = poseA.position;
  let best = -Infinity;
  let bestFace = 0;
  for (let f = 0; f < hull.faceCount; f++) {
    const d =
      PLANES_B[f * 4]! * c.x +
      PLANES_B[f * 4 + 1]! * c.y +
      PLANES_B[f * 4 + 2]! * c.z -
      PLANES_B[f * 4 + 3]!;
    if (d > best) {
      best = d;
      bestFace = f;
    }
  }
  const reach = radius + settings.speculativeDistance;
  if (best > reach) return;
  if (best <= 0) {
    // Centre inside: push out through the nearest face.
    const nx = PLANES_B[bestFace * 4]!;
    const ny = PLANES_B[bestFace * 4 + 1]!;
    const nz = PLANES_B[bestFace * 4 + 2]!;
    out.normal.set(-nx, -ny, -nz);
    out.add(
      c.x - radius * nx,
      c.y - radius * ny,
      c.z - radius * nz,
      c.x - best * nx,
      c.y - best * ny,
      c.z - best * nz,
      best - radius,
      bestFace,
    );
    return;
  }
  loadTransform(poseA, TRANSFORM_A);
  loadTransform(poseB, TRANSFORM_B);
  gjkDistance3((a as SphereShape).proxy, TRANSFORM_A, b.proxy, TRANSFORM_B, DISTANCE);
  const distance = DISTANCE.distance;
  if (distance > reach || distance === 0) return;
  const nx = (DISTANCE.pointB[0]! - c.x) / distance;
  const ny = (DISTANCE.pointB[1]! - c.y) / distance;
  const nz = (DISTANCE.pointB[2]! - c.z) / distance;
  out.normal.set(nx, ny, nz);
  out.add(
    c.x + radius * nx,
    c.y + radius * ny,
    c.z + radius * nz,
    DISTANCE.pointB[0]!,
    DISTANCE.pointB[1]!,
    DISTANCE.pointB[2]!,
    distance - radius,
    bestFace,
  );
}

/**
 * Capsule (A) against a polyhedron (B). The normal comes from GJK on the
 * capsule's core segment, or from EPA when the segment enters the hull.
 * When the hull face facing the capsule is aligned with that normal and the
 * segment lies along the face, the segment is clipped to the face for a
 * two-point manifold (a capsule resting on its side); otherwise one point.
 */
export function collideCapsuleHull(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const capsule = a as CapsuleShape;
  const hull = (b as PolyhedralShape).hull;
  const radius = capsule.radius;
  loadTransform(poseA, TRANSFORM_A);
  loadTransform(poseB, TRANSFORM_B);
  gjkDistance3(capsule.proxy, TRANSFORM_A, b.proxy, TRANSFORM_B, DISTANCE);
  const reach = radius + settings.speculativeDistance;
  let nx: number;
  let ny: number;
  let nz: number;
  let separation: number;
  let ax: number;
  let ay: number;
  let az: number;
  let bx: number;
  let by: number;
  let bz: number;
  if (DISTANCE.distance > 0) {
    const distance = DISTANCE.distance;
    if (distance > reach) return;
    nx = (DISTANCE.pointB[0]! - DISTANCE.pointA[0]!) / distance;
    ny = (DISTANCE.pointB[1]! - DISTANCE.pointA[1]!) / distance;
    nz = (DISTANCE.pointB[2]! - DISTANCE.pointA[2]!) / distance;
    separation = distance - radius;
    ax = DISTANCE.pointA[0]!;
    ay = DISTANCE.pointA[1]!;
    az = DISTANCE.pointA[2]!;
    bx = DISTANCE.pointB[0]!;
    by = DISTANCE.pointB[1]!;
    bz = DISTANCE.pointB[2]!;
  } else {
    if (!epaPenetration3(capsule.proxy, TRANSFORM_A, b.proxy, TRANSFORM_B, PENETRATION)) return;
    nx = PENETRATION.normal[0]!;
    ny = PENETRATION.normal[1]!;
    nz = PENETRATION.normal[2]!;
    separation = -PENETRATION.depth - radius;
    ax = PENETRATION.pointA[0]!;
    ay = PENETRATION.pointA[1]!;
    az = PENETRATION.pointA[2]!;
    bx = PENETRATION.pointB[0]!;
    by = PENETRATION.pointB[1]!;
    bz = PENETRATION.pointB[2]!;
  }
  // Segment end points in world space.
  const m = poseA.matrix;
  const h = capsule.halfHeight;
  const p = poseA.position;
  const s0x = p.x - m.m01 * h;
  const s0y = p.y - m.m11 * h;
  const s0z = p.z - m.m21 * h;
  const s1x = p.x + m.m01 * h;
  const s1y = p.y + m.m11 * h;
  const s1z = p.z + m.m21 * h;
  loadHull(hull, poseB, VERTICES_B, PLANES_B, CENTROID_B);
  // Hull face facing the capsule: most anti-parallel to n.
  let face = 0;
  let minDot = Infinity;
  for (let f = 0; f < hull.faceCount; f++) {
    const d = nx * PLANES_B[f * 4]! + ny * PLANES_B[f * 4 + 1]! + nz * PLANES_B[f * 4 + 2]!;
    if (d < minDot) {
      minDot = d;
      face = f;
    }
  }
  const fx = PLANES_B[face * 4]!;
  const fy = PLANES_B[face * 4 + 1]!;
  const fz = PLANES_B[face * 4 + 2]!;
  const along = Math.abs(fx * m.m01 + fy * m.m11 + fz * m.m21);
  if (minDot < -0.99 && along < 0.1) {
    POLYGON[0] = s0x;
    POLYGON[1] = s0y;
    POLYGON[2] = s0z;
    POLYGON[3] = s1x;
    POLYGON[4] = s1y;
    POLYGON[5] = s1z;
    POLYGON_ID[0] = 0;
    POLYGON_ID[1] = 1;
    let count = 2;
    const start = hull.faceStart[face]!;
    const end = hull.faceStart[face + 1]!;
    const sides = end - start;
    for (let k = 0; k < sides && count > 0; k++) {
      const i0 = hull.faceVertices[start + k]! * 3;
      const i1 = hull.faceVertices[start + ((k + 1) % sides)]! * 3;
      const ex = VERTICES_B[i1]! - VERTICES_B[i0]!;
      const ey = VERTICES_B[i1 + 1]! - VERTICES_B[i0 + 1]!;
      const ez = VERTICES_B[i1 + 2]! - VERTICES_B[i0 + 2]!;
      let sx = ey * fz - ez * fy;
      let sy = ez * fx - ex * fz;
      let sz = ex * fy - ey * fx;
      const length = StrictMath.hypot(sx, sy, sz);
      sx /= length;
      sy /= length;
      sz /= length;
      const offset =
        sx * VERTICES_B[i0]! + sy * VERTICES_B[i0 + 1]! + sz * VERTICES_B[i0 + 2]! + CLIP_TOLERANCE;
      count = clipSegment(count, sx, sy, sz, offset, k);
    }
    if (count > 0) {
      out.normal.set(-fx, -fy, -fz);
      const planeOffset = PLANES_B[face * 4 + 3]!;
      for (let i = 0; i < count; i++) {
        const qx = POLYGON[i * 3]!;
        const qy = POLYGON[i * 3 + 1]!;
        const qz = POLYGON[i * 3 + 2]!;
        const distance = fx * qx + fy * qy + fz * qz - planeOffset;
        if (distance - radius > settings.speculativeDistance) continue;
        out.add(
          qx - radius * fx,
          qy - radius * fy,
          qz - radius * fz,
          qx - distance * fx,
          qy - distance * fy,
          qz - distance * fz,
          distance - radius,
          (face << 8) | POLYGON_ID[i]!,
        );
      }
      return;
    }
  }
  out.normal.set(nx, ny, nz);
  out.add(
    ax + radius * nx,
    ay + radius * ny,
    az + radius * nz,
    bx,
    by,
    bz,
    separation,
    0x10000 | face,
  );
}

/** Clips the segment POLYGON[0..count) (count ≤ 2) to s·p ≤ offset. */
function clipSegment(
  count: number,
  sx: number,
  sy: number,
  sz: number,
  offset: number,
  side: number,
): number {
  if (count < 2) {
    if (count === 1) {
      const d = sx * POLYGON[0]! + sy * POLYGON[1]! + sz * POLYGON[2]! - offset;
      return d <= 0 ? 1 : 0;
    }
    return 0;
  }
  const d0 = sx * POLYGON[0]! + sy * POLYGON[1]! + sz * POLYGON[2]! - offset;
  const d1 = sx * POLYGON[3]! + sy * POLYGON[4]! + sz * POLYGON[5]! - offset;
  if (d0 > 0 && d1 > 0) return 0;
  if (d0 > 0 || d1 > 0) {
    const t = d0 / (d0 - d1);
    const outside = d0 > 0 ? 0 : 1;
    for (let k = 0; k < 3; k++) {
      POLYGON[outside * 3 + k] = POLYGON[k]! + t * (POLYGON[3 + k]! - POLYGON[k]!);
    }
    POLYGON_ID[outside] = 0x100 | side;
  }
  return 2;
}

/**
 * Single-point contact of any two convex shapes from their proxies: GJK
 * when the cores are apart, EPA when they overlap. A building block for
 * custom shape types registered with the dispatcher; the built-in pairs
 * use dedicated generators with full manifolds.
 */
export function collideConvexGjk(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  const ra = a.proxy.radius;
  const rb = b.proxy.radius;
  loadTransform(poseA, TRANSFORM_A);
  loadTransform(poseB, TRANSFORM_B);
  gjkDistance3(a.proxy, TRANSFORM_A, b.proxy, TRANSFORM_B, DISTANCE);
  if (DISTANCE.distance > 0) {
    const distance = DISTANCE.distance;
    if (distance - ra - rb > settings.speculativeDistance) return;
    const nx = (DISTANCE.pointB[0]! - DISTANCE.pointA[0]!) / distance;
    const ny = (DISTANCE.pointB[1]! - DISTANCE.pointA[1]!) / distance;
    const nz = (DISTANCE.pointB[2]! - DISTANCE.pointA[2]!) / distance;
    out.normal.set(nx, ny, nz);
    out.add(
      DISTANCE.pointA[0]! + ra * nx,
      DISTANCE.pointA[1]! + ra * ny,
      DISTANCE.pointA[2]! + ra * nz,
      DISTANCE.pointB[0]! - rb * nx,
      DISTANCE.pointB[1]! - rb * ny,
      DISTANCE.pointB[2]! - rb * nz,
      distance - ra - rb,
      0,
    );
    return;
  }
  if (!epaPenetration3(a.proxy, TRANSFORM_A, b.proxy, TRANSFORM_B, PENETRATION)) return;
  const n = PENETRATION.normal;
  out.normal.set(n[0]!, n[1]!, n[2]!);
  out.add(
    PENETRATION.pointA[0]! + ra * n[0]!,
    PENETRATION.pointA[1]! + ra * n[1]!,
    PENETRATION.pointA[2]! + ra * n[2]!,
    PENETRATION.pointB[0]! - rb * n[0]!,
    PENETRATION.pointB[1]! - rb * n[1]!,
    PENETRATION.pointB[2]! - rb * n[2]!,
    -PENETRATION.depth - ra - rb,
    0,
  );
}
