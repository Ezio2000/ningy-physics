import { StrictMath } from "@ningy/physics-core";
import {
  TOI_FAILED,
  TOI_HIT,
  TOI_OVERLAPPED,
  TOI_SEPARATED,
  type TimeOfImpactOutput,
} from "../../shared/time-of-impact.js";

/**
 * Planar counterpart of the 3D GJK and time-of-impact queries: proxies are
 * core points (packed xy) swept by a radius; transforms are
 * `Float64Array`s `[px, py, cos, sin]`. Pure and allocation-free with
 * module scratch, hence not re-entrant.
 */
export interface ConvexProxy2 {
  readonly points: Float64Array;
  readonly count: number;
  readonly radius: number;
}

/** Result of {@link gjkDistance2}. */
export class DistanceOutput2 {
  /** Core distance (radii excluded); 0 when the cores overlap. */
  distance = 0;
  readonly pointA = new Float64Array(2);
  readonly pointB = new Float64Array(2);
  iterations = 0;
}

const SUPPORT = new Float64Array(4);

/** World support point of a proxy core in direction (dx, dy) into out[o..]; returns its index. */
export function supportProxy2(
  proxy: ConvexProxy2,
  t: Float64Array,
  dx: number,
  dy: number,
  out: Float64Array,
  o: number,
): number {
  const c = t[2]!;
  const s = t[3]!;
  // Direction in the local frame: Rᵀd.
  const lx = c * dx + s * dy;
  const ly = -s * dx + c * dy;
  const p = proxy.points;
  let best = 0;
  let bestDot = -Infinity;
  for (let i = 0; i < proxy.count; i++) {
    const d = p[i * 2]! * lx + p[i * 2 + 1]! * ly;
    if (d > bestDot) {
      bestDot = d;
      best = i;
    }
  }
  const x = p[best * 2]!;
  const y = p[best * 2 + 1]!;
  out[o] = t[0]! + c * x - s * y;
  out[o + 1] = t[1]! + s * x + c * y;
  return best;
}

/** Simplex vertices: w (2), a (2), b (2); point indices of a and b. */
const W = new Float64Array(3 * 6);
const INDEX = new Int32Array(6);
const LAMBDA = new Float64Array(3);
const KEEP_W = new Float64Array(3 * 6);
const KEEP_INDEX = new Int32Array(6);
let count = 0;
let closestX = 0;
let closestY = 0;

function keep(order: readonly number[], lambdas: readonly number[]): void {
  for (let k = 0; k < order.length; k++) {
    for (let i = 0; i < 6; i++) KEEP_W[k * 6 + i] = W[order[k]! * 6 + i]!;
    KEEP_INDEX[k * 2] = INDEX[order[k]! * 2]!;
    KEEP_INDEX[k * 2 + 1] = INDEX[order[k]! * 2 + 1]!;
  }
  closestX = 0;
  closestY = 0;
  for (let k = 0; k < order.length; k++) {
    for (let i = 0; i < 6; i++) W[k * 6 + i] = KEEP_W[k * 6 + i]!;
    INDEX[k * 2] = KEEP_INDEX[k * 2]!;
    INDEX[k * 2 + 1] = KEEP_INDEX[k * 2 + 1]!;
    LAMBDA[k] = lambdas[k]!;
    closestX += lambdas[k]! * W[k * 6]!;
    closestY += lambdas[k]! * W[k * 6 + 1]!;
  }
  count = order.length;
}

function solveSegment(a: number, b: number): void {
  const ex = W[b * 6]! - W[a * 6]!;
  const ey = W[b * 6 + 1]! - W[a * 6 + 1]!;
  const ee = ex * ex + ey * ey;
  const t = ee > 0 ? -(W[a * 6]! * ex + W[a * 6 + 1]! * ey) / ee : 0;
  if (t <= 0) keep([a], [1]);
  else if (t >= 1) keep([b], [1]);
  else keep([a, b], [1 - t, t]);
}

/** Closest point of triangle (0, 1, 2) to the origin (Ericson §5.1.5); origin inside → overlap. */
function solveTriangle(): boolean {
  const ax = W[0]!;
  const ay = W[1]!;
  const bx = W[6]!;
  const by = W[7]!;
  const cx = W[12]!;
  const cy = W[13]!;
  const abx = bx - ax;
  const aby = by - ay;
  const acx = cx - ax;
  const acy = cy - ay;
  const d1 = -(abx * ax + aby * ay);
  const d2 = -(acx * ax + acy * ay);
  if (d1 <= 0 && d2 <= 0) return (keep([0], [1]), false);
  const d3 = -(abx * bx + aby * by);
  const d4 = -(acx * bx + acy * by);
  if (d3 >= 0 && d4 <= d3) return (keep([1], [1]), false);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    return (keep([0, 1], [1 - v, v]), false);
  }
  const d5 = -(abx * cx + aby * cy);
  const d6 = -(acx * cx + acy * cy);
  if (d6 >= 0 && d5 <= d6) return (keep([2], [1]), false);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    return (keep([0, 2], [1 - w, w]), false);
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return (keep([1, 2], [1 - w, w]), false);
  }
  // Inside the triangle: the cores overlap.
  closestX = 0;
  closestY = 0;
  return true;
}

/**
 * Closest points between the cores of two proxies by GJK. The simplex in
 * the plane has at most three vertices; a triangle containing the origin
 * means overlap (distance 0).
 */
export function gjkDistance2(
  proxyA: ConvexProxy2,
  ta: Float64Array,
  proxyB: ConvexProxy2,
  tb: Float64Array,
  out: DistanceOutput2,
): void {
  // First vertex: supports along the line between the frames, A's towards B.
  const dx = tb[0]! - ta[0]!;
  const dy = tb[1]! - ta[1]!;
  const i0 = supportProxy2(proxyA, ta, dx, dy, SUPPORT, 0);
  const j0 = supportProxy2(proxyB, tb, -dx, -dy, SUPPORT, 2);
  count = 0;
  addVertex(i0, j0);
  keep([0], [1]);
  let distanceSquared = Infinity;
  let overlap = false;
  let iteration = 0;
  for (; iteration < 32; iteration++) {
    if (count === 2) solveSegment(0, 1);
    else if (count === 3) overlap = solveTriangle();
    const vv = closestX * closestX + closestY * closestY;
    if (overlap || vv < 1e-24) {
      overlap = true;
      break;
    }
    if (vv >= distanceSquared) break;
    distanceSquared = vv;
    const iA = supportProxy2(proxyA, ta, -closestX, -closestY, SUPPORT, 0);
    const iB = supportProxy2(proxyB, tb, closestX, closestY, SUPPORT, 2);
    const wx = SUPPORT[0]! - SUPPORT[2]!;
    const wy = SUPPORT[1]! - SUPPORT[3]!;
    if (vv - (closestX * wx + closestY * wy) <= 1e-10 * vv) break;
    let isDuplicate = false;
    for (let k = 0; k < count; k++) {
      if (INDEX[k * 2] === iA && INDEX[k * 2 + 1] === iB) isDuplicate = true;
    }
    if (isDuplicate) break;
    addVertex(iA, iB);
  }
  let ax = 0;
  let ay = 0;
  let bx = 0;
  let by = 0;
  for (let k = 0; k < count; k++) {
    ax += LAMBDA[k]! * W[k * 6 + 2]!;
    ay += LAMBDA[k]! * W[k * 6 + 3]!;
    bx += LAMBDA[k]! * W[k * 6 + 4]!;
    by += LAMBDA[k]! * W[k * 6 + 5]!;
  }
  out.pointA[0] = ax;
  out.pointA[1] = ay;
  out.pointB[0] = bx;
  out.pointB[1] = by;
  out.distance = overlap ? 0 : StrictMath.hypot(ax - bx, ay - by);
  out.iterations = iteration;
}

function addVertex(iA: number, iB: number): void {
  const k = count++;
  W[k * 6] = SUPPORT[0]! - SUPPORT[2]!;
  W[k * 6 + 1] = SUPPORT[1]! - SUPPORT[3]!;
  W[k * 6 + 2] = SUPPORT[0]!;
  W[k * 6 + 3] = SUPPORT[1]!;
  W[k * 6 + 4] = SUPPORT[2]!;
  W[k * 6 + 5] = SUPPORT[3]!;
  INDEX[k * 2] = iA;
  INDEX[k * 2 + 1] = iB;
  LAMBDA[k] = 0;
}

/**
 * Planar rigid motion over a step: the centre moves linearly from c0 to c1
 * and the angle from a0 to a1 (radians, unwrapped). `localCenter` is the
 * rotation centre in the proxy frame.
 */
export interface Sweep2 {
  readonly localCenter: Float64Array;
  readonly c0: Float64Array;
  readonly c1: Float64Array;
  readonly a0: number;
  readonly a1: number;
}

/** Proxy transform of a sweep at time t into out (4 values). */
export function sweepTransform2(sweep: Sweep2, t: number, out: Float64Array): void {
  const angle = sweep.a0 + t * (sweep.a1 - sweep.a0);
  const c = StrictMath.cos(angle);
  const s = StrictMath.sin(angle);
  const lx = sweep.localCenter[0]!;
  const ly = sweep.localCenter[1]!;
  out[0] = sweep.c0[0]! + t * (sweep.c1[0]! - sweep.c0[0]!) - (c * lx - s * ly);
  out[1] = sweep.c0[1]! + t * (sweep.c1[1]! - sweep.c0[1]!) - (s * lx + c * ly);
  out[2] = c;
  out[3] = s;
}

function sweepRadius(proxy: ConvexProxy2, sweep: Sweep2): number {
  const p = proxy.points;
  let max = 0;
  for (let i = 0; i < proxy.count; i++) {
    max = Math.max(
      max,
      StrictMath.hypot(p[i * 2]! - sweep.localCenter[0]!, p[i * 2 + 1]! - sweep.localCenter[1]!),
    );
  }
  return max + proxy.radius;
}

const TA = new Float64Array(4);
const TB = new Float64Array(4);
const DISTANCE = new DistanceOutput2();

/**
 * First time t ∈ [0, 1] at which two sweeping proxies come within `target`
 * of each other, by conservative advancement (see `timeOfImpact3`).
 */
export function timeOfImpact2(
  proxyA: ConvexProxy2,
  sweepA: Sweep2,
  proxyB: ConvexProxy2,
  sweepB: Sweep2,
  target: number,
  tolerance: number,
  out: TimeOfImpactOutput,
): void {
  const radii = proxyA.radius + proxyB.radius;
  const angularA = Math.abs(sweepA.a1 - sweepA.a0) * sweepRadius(proxyA, sweepA);
  const angularB = Math.abs(sweepB.a1 - sweepB.a0) * sweepRadius(proxyB, sweepB);
  const dax = sweepA.c1[0]! - sweepA.c0[0]!;
  const day = sweepA.c1[1]! - sweepA.c0[1]!;
  const dbx = sweepB.c1[0]! - sweepB.c0[0]!;
  const dby = sweepB.c1[1]! - sweepB.c0[1]!;
  let t = 0;
  out.iterations = 0;
  for (let iteration = 0; iteration < 32; iteration++) {
    sweepTransform2(sweepA, t, TA);
    sweepTransform2(sweepB, t, TB);
    gjkDistance2(proxyA, TA, proxyB, TB, DISTANCE);
    const distance = DISTANCE.distance - radii;
    out.iterations = iteration + 1;
    if (distance <= target + tolerance) {
      out.state = iteration === 0 && distance < target - tolerance ? TOI_OVERLAPPED : TOI_HIT;
      out.t = t;
      return;
    }
    const inverse = 1 / DISTANCE.distance;
    const nx = (DISTANCE.pointB[0]! - DISTANCE.pointA[0]!) * inverse;
    const ny = (DISTANCE.pointB[1]! - DISTANCE.pointA[1]!) * inverse;
    const approach = (dax - dbx) * nx + (day - dby) * ny + angularA + angularB;
    if (approach <= 0) break;
    t += (distance - target) / approach;
    if (t >= 1) break;
  }
  if (out.iterations >= 32 && t < 1) {
    out.state = TOI_FAILED;
    out.t = t;
    return;
  }
  out.state = TOI_SEPARATED;
  out.t = 1;
}
