import { closestPointsSegmentSegment } from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
import type { BoxShape, Shape3 } from "../../shape/shapes3.js";
import type { NarrowPhaseSettings } from "../dispatch/contact-dispatcher3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";

/** Module-private scratch; the generator is not re-entrant. */
const AXES_A = new Float64Array(9);
const AXES_B = new Float64Array(9);
const H_A = new Float64Array(3);
const H_B = new Float64Array(3);
const C = new Float64Array(9);
const D_A = new Float64Array(3);
/** Incident face corners as (±u, ±v) multipliers in cyclic order. */
const CORNER_U = [1, -1, -1, 1] as const;
const CORNER_V = [1, 1, -1, -1] as const;
const ABS_C = new Float64Array(9);
const POLY_IN = new Float64Array(4 * 8);
const POLY_OUT = new Float64Array(4 * 8);
const E0 = new Vector3();
const E1 = new Vector3();
const F0 = new Vector3();
const F1 = new Vector3();
const W0 = new Vector3();
const W1 = new Vector3();

/** Guards |C| against exactly parallel axes producing degenerate edge axes. */
const PARALLEL_EPSILON = 1e-9;

/**
 * Incident vertices within this distance outside a reference side plane are
 * kept as vertices. Equal-sized aligned boxes put corners exactly on the
 * side planes; without the tolerance rounding noise alternates between
 * vertex and intersection points, changing feature ids every step.
 */
const CLIP_TOLERANCE = 1e-6;

/**
 * Box–box contact by the separating axis theorem and polygon clipping.
 *
 * 1. Fifteen candidate axes: three face normals of each box and nine edge
 *    cross products. Box radii along an axis follow from C = R_Aᵀ R_B, so all
 *    tests reuse one 3×3 matrix (Gottschalk et al. 1996).
 * 2. If any axis separates by more than the speculative distance the boxes
 *    do not touch.
 * 3. The best face axis wins unless an edge axis separates more by at least
 *    `edgeAxisTolerance`; preferring faces avoids flickering between face
 *    and edge manifolds in resting stacks.
 * 4. Face case: the incident face (the other box's face most anti-parallel
 *    to the reference normal) is clipped against the reference face's four
 *    side planes (Sutherland–Hodgman); points below the speculative distance
 *    become contacts. Edge case: closest points of the two supporting edges.
 */
export function collideBoxBox(
  a: Shape3,
  poseA: Pose3,
  b: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
): void {
  loadAxes(poseA, AXES_A);
  loadAxes(poseB, AXES_B);
  loadExtents((a as BoxShape).halfExtents, H_A);
  loadExtents((b as BoxShape).halfExtents, H_B);
  const dx = poseB.position.x - poseA.position.x;
  const dy = poseB.position.y - poseA.position.y;
  const dz = poseB.position.z - poseA.position.z;
  // C[i][j] = a_i · b_j; dA = d expressed in A's frame.
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const value =
        AXES_A[i * 3]! * AXES_B[j * 3]! +
        AXES_A[i * 3 + 1]! * AXES_B[j * 3 + 1]! +
        AXES_A[i * 3 + 2]! * AXES_B[j * 3 + 2]!;
      C[i * 3 + j] = value;
      ABS_C[i * 3 + j] = Math.abs(value) + PARALLEL_EPSILON;
    }
  }
  const dA0 = dx * AXES_A[0]! + dy * AXES_A[1]! + dz * AXES_A[2]!;
  const dA1 = dx * AXES_A[3]! + dy * AXES_A[4]! + dz * AXES_A[5]!;
  const dA2 = dx * AXES_A[6]! + dy * AXES_A[7]! + dz * AXES_A[8]!;
  const dA = D_A;
  dA[0] = dA0;
  dA[1] = dA1;
  dA[2] = dA2;
  const limit = settings.speculativeDistance;

  let faceSeparation = -Infinity;
  let faceAxis = -1; // 0–2: A's face i, 3–5: B's face j
  for (let i = 0; i < 3; i++) {
    const rb = H_B[0]! * ABS_C[i * 3]! + H_B[1]! * ABS_C[i * 3 + 1]! + H_B[2]! * ABS_C[i * 3 + 2]!;
    const separation = Math.abs(dA[i]!) - (H_A[i]! + rb);
    if (separation > limit) return;
    if (separation > faceSeparation) {
      faceSeparation = separation;
      faceAxis = i;
    }
  }
  for (let j = 0; j < 3; j++) {
    const ra = H_A[0]! * ABS_C[j]! + H_A[1]! * ABS_C[3 + j]! + H_A[2]! * ABS_C[6 + j]!;
    const t = dA0 * C[j]! + dA1 * C[3 + j]! + dA2 * C[6 + j]!;
    const separation = Math.abs(t) - (ra + H_B[j]!);
    if (separation > limit) return;
    if (separation > faceSeparation) {
      faceSeparation = separation;
      faceAxis = 3 + j;
    }
  }
  let edgeSeparation = -Infinity;
  let edgeI = -1;
  let edgeJ = -1;
  for (let i = 0; i < 3; i++) {
    const i1 = (i + 1) % 3;
    const i2 = (i + 2) % 3;
    for (let j = 0; j < 3; j++) {
      const j1 = (j + 1) % 3;
      const j2 = (j + 2) % 3;
      const c = C[i * 3 + j]!;
      const length = Math.sqrt(Math.max(0, 1 - c * c));
      if (length < 1e-6) continue;
      const ra = H_A[i1]! * ABS_C[i2 * 3 + j]! + H_A[i2]! * ABS_C[i1 * 3 + j]!;
      const rb = H_B[j1]! * ABS_C[i * 3 + j2]! + H_B[j2]! * ABS_C[i * 3 + j1]!;
      const t = Math.abs(dA[i2]! * C[i1 * 3 + j]! - dA[i1]! * C[i2 * 3 + j]!);
      const separation = (t - (ra + rb)) / length;
      if (separation > limit) return;
      if (separation > edgeSeparation) {
        edgeSeparation = separation;
        edgeI = i;
        edgeJ = j;
      }
    }
  }

  if (edgeI >= 0 && edgeSeparation > faceSeparation + settings.edgeAxisTolerance) {
    edgeContact(poseA, poseB, edgeI, edgeJ, dx, dy, dz, out);
    return;
  }
  if (faceAxis < 3) {
    const sign = dA[faceAxis]! >= 0 ? 1 : -1;
    faceContact(poseA, AXES_A, H_A, poseB, AXES_B, H_B, faceAxis, sign, false, limit, out);
  } else {
    const j = faceAxis - 3;
    const t = dA0 * C[j]! + dA1 * C[3 + j]! + dA2 * C[6 + j]!;
    // Reference normal of B points from B toward A.
    const sign = t >= 0 ? -1 : 1;
    faceContact(poseB, AXES_B, H_B, poseA, AXES_A, H_A, j, sign, true, limit, out);
  }
}

function loadAxes(pose: Pose3, axes: Float64Array): void {
  const m = pose.matrix;
  axes[0] = m.m00;
  axes[1] = m.m10;
  axes[2] = m.m20;
  axes[3] = m.m01;
  axes[4] = m.m11;
  axes[5] = m.m21;
  axes[6] = m.m02;
  axes[7] = m.m12;
  axes[8] = m.m22;
}

function loadExtents(h: Readonly<Vector3>, out: Float64Array): void {
  out[0] = h.x;
  out[1] = h.y;
  out[2] = h.z;
}

/**
 * Clips the incident box's face against the reference face of `ref` with
 * outward normal `sign·axis_k`. `isFlipped` is true when the reference box is
 * B, in which case witnesses and the normal are swapped back to A → B.
 */
function faceContact(
  ref: Pose3,
  refAxes: Float64Array,
  refH: Float64Array,
  inc: Pose3,
  incAxes: Float64Array,
  incH: Float64Array,
  k: number,
  sign: number,
  isFlipped: boolean,
  limit: number,
  out: ManifoldBuilder3,
): void {
  const nx = sign * refAxes[k * 3]!;
  const ny = sign * refAxes[k * 3 + 1]!;
  const nz = sign * refAxes[k * 3 + 2]!;
  // Incident face: the incident axis most parallel to n, facing against it.
  let incidentAxis = 0;
  let bestDot = -1;
  for (let a = 0; a < 3; a++) {
    const d = Math.abs(nx * incAxes[a * 3]! + ny * incAxes[a * 3 + 1]! + nz * incAxes[a * 3 + 2]!);
    if (d > bestDot) {
      bestDot = d;
      incidentAxis = a;
    }
  }
  const incidentDot =
    nx * incAxes[incidentAxis * 3]! +
    ny * incAxes[incidentAxis * 3 + 1]! +
    nz * incAxes[incidentAxis * 3 + 2]!;
  const incidentSign = incidentDot > 0 ? -1 : 1;
  const u = (incidentAxis + 1) % 3;
  const v = (incidentAxis + 2) % 3;
  const ip = inc.position;
  const fx = ip.x + incidentSign * incH[incidentAxis]! * incAxes[incidentAxis * 3]!;
  const fy = ip.y + incidentSign * incH[incidentAxis]! * incAxes[incidentAxis * 3 + 1]!;
  const fz = ip.z + incidentSign * incH[incidentAxis]! * incAxes[incidentAxis * 3 + 2]!;
  const ux = incH[u]! * incAxes[u * 3]!;
  const uy = incH[u]! * incAxes[u * 3 + 1]!;
  const uz = incH[u]! * incAxes[u * 3 + 2]!;
  const vx = incH[v]! * incAxes[v * 3]!;
  const vy = incH[v]! * incAxes[v * 3 + 1]!;
  const vz = incH[v]! * incAxes[v * 3 + 2]!;
  // Four corners in cyclic order; each stores x, y, z, feature id.
  for (let c = 0; c < 4; c++) {
    const su = CORNER_U[c]!;
    const sv = CORNER_V[c]!;
    POLY_IN[c * 4] = fx + su * ux + sv * vx;
    POLY_IN[c * 4 + 1] = fy + su * uy + sv * vy;
    POLY_IN[c * 4 + 2] = fz + su * uz + sv * vz;
    POLY_IN[c * 4 + 3] = c;
  }
  // Clip against the four side planes of the reference face.
  let count = 4;
  let input = POLY_IN;
  let output = POLY_OUT;
  const rp = ref.position;
  for (let side = 0; side < 4; side++) {
    const axis = (k + 1 + (side >> 1)) % 3;
    const s = side & 1 ? -1 : 1;
    const px = s * refAxes[axis * 3]!;
    const py = s * refAxes[axis * 3 + 1]!;
    const pz = s * refAxes[axis * 3 + 2]!;
    const offset = px * rp.x + py * rp.y + pz * rp.z + refH[axis]! + CLIP_TOLERANCE;
    count = clipPolygon(input, count, output, px, py, pz, offset, side);
    if (count === 0) return;
    const t = input;
    input = output;
    output = t;
  }
  const faceOffset = nx * rp.x + ny * rp.y + nz * rp.z + refH[k]!;
  out.normal.set(isFlipped ? -nx : nx, isFlipped ? -ny : ny, isFlipped ? -nz : nz);
  const faceCode =
    ((isFlipped ? 1 : 0) | (k << 1) | ((sign > 0 ? 1 : 0) << 3) | (incidentAxis << 4)) << 20;
  for (let i = 0; i < count; i++) {
    const x = input[i * 4]!;
    const y = input[i * 4 + 1]!;
    const z = input[i * 4 + 2]!;
    const separation = nx * x + ny * y + nz * z - faceOffset;
    if (separation > limit) continue;
    // Witness on the reference face: the incident point projected onto its plane.
    const rx = x - separation * nx;
    const ry = y - separation * ny;
    const rz = z - separation * nz;
    const id = faceCode | (input[i * 4 + 3]! & 0xfffff);
    if (isFlipped) out.add(x, y, z, rx, ry, rz, separation, id);
    else out.add(rx, ry, rz, x, y, z, separation, id);
  }
}

/**
 * Sutherland–Hodgman step: keeps the part of polygon `input` with
 * `p·x ≤ offset`. Vertices keep their feature id; new intersection vertices
 * get an id built from the clipping plane and the edge's start vertex, which
 * is stable while the same features overlap.
 */
function clipPolygon(
  input: Float64Array,
  count: number,
  output: Float64Array,
  px: number,
  py: number,
  pz: number,
  offset: number,
  plane: number,
): number {
  let written = 0;
  let prev = count - 1;
  let prevDistance =
    px * input[prev * 4]! + py * input[prev * 4 + 1]! + pz * input[prev * 4 + 2]! - offset;
  for (let i = 0; i < count; i++) {
    const distance = px * input[i * 4]! + py * input[i * 4 + 1]! + pz * input[i * 4 + 2]! - offset;
    if (prevDistance <= 0 !== distance <= 0 && written < 8) {
      const t = prevDistance / (prevDistance - distance);
      for (let k = 0; k < 3; k++) {
        output[written * 4 + k] =
          input[prev * 4 + k]! + t * (input[i * 4 + k]! - input[prev * 4 + k]!);
      }
      output[written * 4 + 3] =
        ((plane + 1) << 8) | ((input[prev * 4 + 3]! & 0xf) << 4) | (input[i * 4 + 3]! & 0xf);
      written++;
    }
    if (distance <= 0 && written < 8) {
      for (let k = 0; k < 4; k++) output[written * 4 + k] = input[i * 4 + k]!;
      written++;
    }
    prev = i;
    prevDistance = distance;
  }
  return written;
}

/**
 * Edge–edge contact for axis a_i × b_j: closest points between A's edge
 * along a_i and B's edge along b_j that are extreme along ±n.
 */
function edgeContact(
  poseA: Pose3,
  poseB: Pose3,
  i: number,
  j: number,
  dx: number,
  dy: number,
  dz: number,
  out: ManifoldBuilder3,
): void {
  const n = out.normal.set(
    AXES_A[i * 3 + 1]! * AXES_B[j * 3 + 2]! - AXES_A[i * 3 + 2]! * AXES_B[j * 3 + 1]!,
    AXES_A[i * 3 + 2]! * AXES_B[j * 3]! - AXES_A[i * 3]! * AXES_B[j * 3 + 2]!,
    AXES_A[i * 3]! * AXES_B[j * 3 + 1]! - AXES_A[i * 3 + 1]! * AXES_B[j * 3]!,
  );
  n.normalize();
  if (n.x * dx + n.y * dy + n.z * dz < 0) n.negate();
  supportEdge(poseA, AXES_A, H_A, i, n.x, n.y, n.z, E0, E1);
  supportEdge(poseB, AXES_B, H_B, j, -n.x, -n.y, -n.z, F0, F1);
  closestPointsSegmentSegment(E0, E1, F0, F1, W0, W1);
  const separation = (W1.x - W0.x) * n.x + (W1.y - W0.y) * n.y + (W1.z - W0.z) * n.z;
  out.add(W0.x, W0.y, W0.z, W1.x, W1.y, W1.z, separation, 0x8000000 | (i * 3 + j));
}

/** Endpoints of the box edge parallel to axis `e` that is extreme in direction (sx, sy, sz). */
function supportEdge(
  pose: Pose3,
  axes: Float64Array,
  h: Float64Array,
  e: number,
  sx: number,
  sy: number,
  sz: number,
  start: Vector3,
  end: Vector3,
): void {
  let cx = pose.position.x;
  let cy = pose.position.y;
  let cz = pose.position.z;
  for (let k = 0; k < 3; k++) {
    if (k === e) continue;
    const s =
      sx * axes[k * 3]! + sy * axes[k * 3 + 1]! + sz * axes[k * 3 + 2]! >= 0 ? h[k]! : -h[k]!;
    cx += s * axes[k * 3]!;
    cy += s * axes[k * 3 + 1]!;
    cz += s * axes[k * 3 + 2]!;
  }
  const ex = h[e]! * axes[e * 3]!;
  const ey = h[e]! * axes[e * 3 + 1]!;
  const ez = h[e]! * axes[e * 3 + 2]!;
  start.set(cx - ex, cy - ey, cz - ez);
  end.set(cx + ex, cy + ey, cz + ez);
}
