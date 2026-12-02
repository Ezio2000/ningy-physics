/**
 * Distance, penetration and time of impact between convex shapes given as
 * proxies: a set of core points (their convex hull) swept by a radius, as in
 * Box2D's shape proxies. A sphere is one point, a capsule two, a box or hull
 * its vertices; the radius is handled analytically, so GJK only ever works on
 * polytopes and converges in a few iterations.
 *
 * Transforms are `Float64Array`s `[px, py, pz, qx, qy, qz, qw]` mapping proxy
 * points to world space. All functions are pure and allocation-free; they
 * share module scratch, so they are not re-entrant.
 */

/** Core points (packed xyz, local frame) and rounding radius of a convex shape. */
export interface ConvexProxy3 {
  readonly points: Float64Array;
  readonly count: number;
  readonly radius: number;
}

/** Result of {@link gjkDistance3}: distance between the cores and witness points on them. */
export class DistanceOutput3 {
  /** Core distance (radii excluded); 0 when the cores overlap. */
  distance = 0;
  /** Closest point of A's core and of B's core, world space. */
  readonly pointA = new Float64Array(3);
  readonly pointB = new Float64Array(3);
  iterations = 0;
}

/** Result of {@link epaPenetration3}. */
export class PenetrationOutput3 {
  /** Penetration depth of the cores (≥ 0). */
  depth = 0;
  /** Unit normal from A towards B: moving B by depth·normal separates the cores. */
  readonly normal = new Float64Array(3);
  /** Deepest point of A's core inside B's and the matching point of B's core. */
  readonly pointA = new Float64Array(3);
  readonly pointB = new Float64Array(3);
}

// ------------------------------------------------------------- transforms

/** out[o..] = R(q)·(x, y, z) with q = t[3..6]. */
function rotate(
  t: Float64Array,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
  o: number,
): void {
  const qx = t[3]!;
  const qy = t[4]!;
  const qz = t[5]!;
  const qw = t[6]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[o] = x + qw * tx + qy * tz - qz * ty;
  out[o + 1] = y + qw * ty + qz * tx - qx * tz;
  out[o + 2] = z + qw * tz + qx * ty - qy * tx;
}

/** out[o..] = R(q)ᵀ·(x, y, z). */
function inverseRotate(
  t: Float64Array,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
  o: number,
): void {
  const qx = -t[3]!;
  const qy = -t[4]!;
  const qz = -t[5]!;
  const qw = t[6]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[o] = x + qw * tx + qy * tz - qz * ty;
  out[o + 1] = y + qw * ty + qz * tx - qx * tz;
  out[o + 2] = z + qw * tz + qx * ty - qy * tx;
}

const LOCAL = new Float64Array(3);

/**
 * World support point of a proxy core in direction (dx, dy, dz) into
 * out[o..]; returns the point index.
 */
export function supportProxy3(
  proxy: ConvexProxy3,
  t: Float64Array,
  dx: number,
  dy: number,
  dz: number,
  out: Float64Array,
  o: number,
): number {
  inverseRotate(t, dx, dy, dz, LOCAL, 0);
  const lx = LOCAL[0]!;
  const ly = LOCAL[1]!;
  const lz = LOCAL[2]!;
  const p = proxy.points;
  let best = 0;
  let bestDot = -Infinity;
  for (let i = 0; i < proxy.count; i++) {
    const d = p[i * 3]! * lx + p[i * 3 + 1]! * ly + p[i * 3 + 2]! * lz;
    if (d > bestDot) {
      bestDot = d;
      best = i;
    }
  }
  rotate(t, p[best * 3]!, p[best * 3 + 1]!, p[best * 3 + 2]!, out, o);
  out[o] = out[o]! + t[0]!;
  out[o + 1] = out[o + 1]! + t[1]!;
  out[o + 2] = out[o + 2]! + t[2]!;
  return best;
}

// ------------------------------------------------------------------- GJK

/**
 * Simplex of the Minkowski difference A − B: per vertex w = a − b (3), a (3),
 * b (3) and the point indices of a and b.
 */
const W = new Float64Array(4 * 9);
const INDEX = new Int32Array(8);
const LAMBDA = new Float64Array(4);
let simplexCount = 0;
const SUPPORT = new Float64Array(6);
const CLOSEST = new Float64Array(3);
const SWAP = new Float64Array(4 * 9);
const SWAP_INDEX = new Int32Array(8);

const GJK_MAX_ITERATIONS = 48;

/**
 * Closest points between the cores of two proxies (Gilbert–Johnson–Keerthi
 * with Ericson's Voronoi-region subalgorithm). Terminates when the support
 * point makes no relative progress, when a support pair repeats or when the
 * cores overlap (distance 0, origin inside the simplex). Afterwards the
 * simplex is available to {@link epaPenetration3}.
 */
export function gjkDistance3(
  proxyA: ConvexProxy3,
  ta: Float64Array,
  proxyB: ConvexProxy3,
  tb: Float64Array,
  out: DistanceOutput3,
): void {
  // Start from the first points of both proxies.
  simplexCount = 0;
  addVertex(proxyA, ta, proxyB, tb, 0, 0, true);
  LAMBDA[0] = 1;
  let iteration = 0;
  let distanceSquared = Infinity;
  for (; iteration < GJK_MAX_ITERATIONS; iteration++) {
    solveSimplex();
    const vx = CLOSEST[0]!;
    const vy = CLOSEST[1]!;
    const vz = CLOSEST[2]!;
    const vv = vx * vx + vy * vy + vz * vz;
    if (simplexCount === 4 || vv < 1e-24) {
      distanceSquared = 0;
      break;
    }
    // A step that does not reduce the distance means round-off has taken over.
    if (vv >= distanceSquared) break;
    distanceSquared = vv;
    // New support point of A − B in direction −v.
    const iA = supportProxy3(proxyA, ta, -vx, -vy, -vz, SUPPORT, 0);
    const iB = supportProxy3(proxyB, tb, vx, vy, vz, SUPPORT, 3);
    const wx = SUPPORT[0]! - SUPPORT[3]!;
    const wy = SUPPORT[1]! - SUPPORT[4]!;
    const wz = SUPPORT[2]! - SUPPORT[5]!;
    // Converged: the support plane is no farther than v (relative tolerance).
    if (vv - (vx * wx + vy * wy + vz * wz) <= 1e-10 * vv) break;
    let isDuplicate = false;
    for (let k = 0; k < simplexCount; k++) {
      if (INDEX[k * 2] === iA && INDEX[k * 2 + 1] === iB) isDuplicate = true;
    }
    if (isDuplicate) break;
    addVertex(proxyA, ta, proxyB, tb, iA, iB, false);
  }
  // Witness points from the barycentric coordinates of the closest point.
  let ax = 0;
  let ay = 0;
  let az = 0;
  let bx = 0;
  let by = 0;
  let bz = 0;
  for (let k = 0; k < simplexCount; k++) {
    const l = LAMBDA[k]!;
    ax += l * W[k * 9 + 3]!;
    ay += l * W[k * 9 + 4]!;
    az += l * W[k * 9 + 5]!;
    bx += l * W[k * 9 + 6]!;
    by += l * W[k * 9 + 7]!;
    bz += l * W[k * 9 + 8]!;
  }
  out.pointA[0] = ax;
  out.pointA[1] = ay;
  out.pointA[2] = az;
  out.pointB[0] = bx;
  out.pointB[1] = by;
  out.pointB[2] = bz;
  out.distance = distanceSquared === 0 ? 0 : Math.hypot(ax - bx, ay - by, az - bz);
  out.iterations = iteration;
}

function addVertex(
  proxyA: ConvexProxy3,
  ta: Float64Array,
  proxyB: ConvexProxy3,
  tb: Float64Array,
  iA: number,
  iB: number,
  computePoints: boolean,
): void {
  const k = simplexCount++;
  if (computePoints) {
    const pa = proxyA.points;
    const pb = proxyB.points;
    rotate(ta, pa[iA * 3]!, pa[iA * 3 + 1]!, pa[iA * 3 + 2]!, SUPPORT, 0);
    rotate(tb, pb[iB * 3]!, pb[iB * 3 + 1]!, pb[iB * 3 + 2]!, SUPPORT, 3);
    for (let i = 0; i < 3; i++) {
      SUPPORT[i] = SUPPORT[i]! + ta[i]!;
      SUPPORT[3 + i] = SUPPORT[3 + i]! + tb[i]!;
    }
  }
  for (let i = 0; i < 3; i++) {
    W[k * 9 + 3 + i] = SUPPORT[i]!;
    W[k * 9 + 6 + i] = SUPPORT[3 + i]!;
    W[k * 9 + i] = SUPPORT[i]! - SUPPORT[3 + i]!;
  }
  INDEX[k * 2] = iA;
  INDEX[k * 2 + 1] = iB;
}

/**
 * Keeps the simplex vertices listed in `keep` with their barycentrics. The
 * indices come in face winding order (not sorted), so the kept vertices are
 * gathered into scratch before being written back.
 */
function reduce(keep: readonly number[], lambdas: readonly number[]): void {
  for (let k = 0; k < keep.length; k++) {
    const from = keep[k]!;
    for (let i = 0; i < 9; i++) SWAP[k * 9 + i] = W[from * 9 + i]!;
    SWAP_INDEX[k * 2] = INDEX[from * 2]!;
    SWAP_INDEX[k * 2 + 1] = INDEX[from * 2 + 1]!;
  }
  for (let k = 0; k < keep.length; k++) {
    for (let i = 0; i < 9; i++) W[k * 9 + i] = SWAP[k * 9 + i]!;
    INDEX[k * 2] = SWAP_INDEX[k * 2]!;
    INDEX[k * 2 + 1] = SWAP_INDEX[k * 2 + 1]!;
    LAMBDA[k] = lambdas[k]!;
  }
  simplexCount = keep.length;
  CLOSEST[0] = 0;
  CLOSEST[1] = 0;
  CLOSEST[2] = 0;
  for (let k = 0; k < simplexCount; k++) {
    for (let i = 0; i < 3; i++) CLOSEST[i] = CLOSEST[i]! + LAMBDA[k]! * W[k * 9 + i]!;
  }
}

/** Closest point of the simplex to the origin; reduces to the supporting sub-simplex. */
function solveSimplex(): void {
  switch (simplexCount) {
    case 1:
      reduce([0], [1]);
      return;
    case 2:
      solveSegment(0, 1);
      return;
    case 3:
      solveTriangle(0, 1, 2);
      return;
    default:
      solveTetrahedron();
  }
}

const dot = (i: number, x: number, y: number, z: number) =>
  W[i * 9]! * x + W[i * 9 + 1]! * y + W[i * 9 + 2]! * z;

function solveSegment(a: number, b: number): void {
  const ex = W[b * 9]! - W[a * 9]!;
  const ey = W[b * 9 + 1]! - W[a * 9 + 1]!;
  const ez = W[b * 9 + 2]! - W[a * 9 + 2]!;
  const ee = ex * ex + ey * ey + ez * ez;
  const t = ee > 0 ? -dot(a, ex, ey, ez) / ee : 0;
  if (t <= 0) reduce([a], [1]);
  else if (t >= 1) reduce([b], [1]);
  else reduce([a, b], [1 - t, t]);
}

/** Ericson, Real-Time Collision Detection §5.1.5, with P = origin. */
function solveTriangle(a: number, b: number, c: number): void {
  const abx = W[b * 9]! - W[a * 9]!;
  const aby = W[b * 9 + 1]! - W[a * 9 + 1]!;
  const abz = W[b * 9 + 2]! - W[a * 9 + 2]!;
  const acx = W[c * 9]! - W[a * 9]!;
  const acy = W[c * 9 + 1]! - W[a * 9 + 1]!;
  const acz = W[c * 9 + 2]! - W[a * 9 + 2]!;
  const d1 = -dot(a, abx, aby, abz);
  const d2 = -dot(a, acx, acy, acz);
  if (d1 <= 0 && d2 <= 0) return reduce([a], [1]);
  const d3 = -dot(b, abx, aby, abz);
  const d4 = -dot(b, acx, acy, acz);
  if (d3 >= 0 && d4 <= d3) return reduce([b], [1]);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    return reduce([a, b], [1 - v, v]);
  }
  const d5 = -dot(c, abx, aby, abz);
  const d6 = -dot(c, acx, acy, acz);
  if (d6 >= 0 && d5 <= d6) return reduce([c], [1]);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    return reduce([a, c], [1 - w, w]);
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return reduce([b, c], [1 - w, w]);
  }
  const denominator = va + vb + vc;
  if (denominator === 0) {
    // Degenerate (collinear) triangle: fall back to its longest edge.
    return solveSegment(a, b);
  }
  const v = vb / denominator;
  const w = vc / denominator;
  reduce([a, b, c], [1 - v - w, v, w]);
}

/**
 * Origin inside the tetrahedron → overlap (the simplex is kept for EPA).
 * Otherwise the closest point lies on a face that the origin is outside of;
 * the closest of those faces wins.
 */
function solveTetrahedron(): void {
  const faces = [
    [0, 1, 2, 3],
    [0, 2, 3, 1],
    [0, 3, 1, 2],
    [1, 3, 2, 0],
  ] as const;
  let bestDistance = Infinity;
  let bestFace = -1;
  let isInside = true;
  for (let f = 0; f < 4; f++) {
    const [a, b, c, d] = faces[f]!;
    const abx = W[b * 9]! - W[a * 9]!;
    const aby = W[b * 9 + 1]! - W[a * 9 + 1]!;
    const abz = W[b * 9 + 2]! - W[a * 9 + 2]!;
    const acx = W[c * 9]! - W[a * 9]!;
    const acy = W[c * 9 + 1]! - W[a * 9 + 1]!;
    const acz = W[c * 9 + 2]! - W[a * 9 + 2]!;
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    const signOrigin = -dot(a, nx, ny, nz);
    const signOpposite = dot(d, nx, ny, nz) - dot(a, nx, ny, nz);
    // Origin and the opposite vertex on different sides: origin outside this face.
    if (signOrigin * signOpposite < 0 || signOpposite === 0) {
      isInside = false;
      // Evaluate the face on a copy of the simplex so other faces stay available.
      saveSimplex();
      solveTriangle(a, b, c);
      const distance = CLOSEST[0]! ** 2 + CLOSEST[1]! ** 2 + CLOSEST[2]! ** 2;
      restoreSimplex();
      if (distance < bestDistance) {
        bestDistance = distance;
        bestFace = f;
      }
    }
  }
  if (isInside) {
    CLOSEST[0] = 0;
    CLOSEST[1] = 0;
    CLOSEST[2] = 0;
    return;
  }
  const [a, b, c] = faces[bestFace]!;
  solveTriangle(a, b, c);
}

const SAVED_W = new Float64Array(4 * 9);
const SAVED_INDEX = new Int32Array(8);
let savedCount = 0;

function saveSimplex(): void {
  SAVED_W.set(W);
  SAVED_INDEX.set(INDEX);
  savedCount = simplexCount;
}

function restoreSimplex(): void {
  W.set(SAVED_W);
  INDEX.set(SAVED_INDEX);
  simplexCount = savedCount;
}

// ------------------------------------------------------------------- EPA

const EPA_MAX_VERTICES = 128;
const EPA_MAX_FACES = 256;
/** Polytope vertices: w (3), a (3), b (3). */
const PV = new Float64Array(EPA_MAX_VERTICES * 9);
const PF = new Int32Array(EPA_MAX_FACES * 3);
/** Face planes: outward unit normal and distance to the origin. */
const PN = new Float64Array(EPA_MAX_FACES * 4);
const PALIVE = new Uint8Array(EPA_MAX_FACES);
const HORIZON = new Int32Array(EPA_MAX_FACES * 6);
let vertexCount = 0;
let faceCount = 0;

/**
 * Penetration of overlapping cores by the Expanding Polytope Algorithm,
 * started from the simplex of the last {@link gjkDistance3} call (call it
 * right after GJK reported distance 0). A degenerate start simplex is
 * completed to a tetrahedron by extra support queries. Returns false when
 * the polytope is degenerate (touching cores); `out` is then unchanged.
 */
export function epaPenetration3(
  proxyA: ConvexProxy3,
  ta: Float64Array,
  proxyB: ConvexProxy3,
  tb: Float64Array,
  out: PenetrationOutput3,
  tolerance = 1e-9,
): boolean {
  vertexCount = 0;
  faceCount = 0;
  for (let k = 0; k < simplexCount; k++) {
    for (let i = 0; i < 9; i++) PV[vertexCount * 9 + i] = W[k * 9 + i]!;
    vertexCount++;
  }
  if (!completeTetrahedron(proxyA, ta, proxyB, tb)) return false;
  // Orient the tetrahedron outward.
  const [a, b, c, d] = [0, 1, 2, 3];
  if (orientation(a, b, c, d) > 0) {
    addFace(a, c, b);
    addFace(a, b, d);
    addFace(b, c, d);
    addFace(c, a, d);
  } else {
    addFace(a, b, c);
    addFace(a, d, b);
    addFace(b, d, c);
    addFace(c, d, a);
  }
  for (let iteration = 0; iteration < 64; iteration++) {
    // Closest live face to the origin.
    let best = -1;
    let bestDistance = Infinity;
    for (let f = 0; f < faceCount; f++) {
      if (PALIVE[f] === 1 && PN[f * 4 + 3]! < bestDistance) {
        bestDistance = PN[f * 4 + 3]!;
        best = f;
      }
    }
    if (best < 0) return false;
    const nx = PN[best * 4]!;
    const ny = PN[best * 4 + 1]!;
    const nz = PN[best * 4 + 2]!;
    supportProxy3(proxyA, ta, nx, ny, nz, SUPPORT, 0);
    supportProxy3(proxyB, tb, -nx, -ny, -nz, SUPPORT, 3);
    const wx = SUPPORT[0]! - SUPPORT[3]!;
    const wy = SUPPORT[1]! - SUPPORT[4]!;
    const wz = SUPPORT[2]! - SUPPORT[5]!;
    const reach = wx * nx + wy * ny + wz * nz;
    if (
      reach - bestDistance <= tolerance * Math.max(1, bestDistance) ||
      vertexCount === EPA_MAX_VERTICES
    ) {
      writePenetration(best, out);
      return true;
    }
    const v = vertexCount++;
    PV[v * 9] = wx;
    PV[v * 9 + 1] = wy;
    PV[v * 9 + 2] = wz;
    for (let i = 0; i < 6; i++) PV[v * 9 + 3 + i] = SUPPORT[i]!;
    // Remove faces that see the new point; their unshared edges form the horizon.
    let horizonCount = 0;
    for (let f = 0; f < faceCount; f++) {
      if (PALIVE[f] !== 1) continue;
      const p0 = PF[f * 3]!;
      const seen =
        PN[f * 4]! * (wx - PV[p0 * 9]!) +
        PN[f * 4 + 1]! * (wy - PV[p0 * 9 + 1]!) +
        PN[f * 4 + 2]! * (wz - PV[p0 * 9 + 2]!);
      if (seen <= 0) continue;
      PALIVE[f] = 0;
      for (let e = 0; e < 3; e++) {
        const u = PF[f * 3 + e]!;
        const w = PF[f * 3 + ((e + 1) % 3)]!;
        // An edge seen from both sides is interior to the removed region.
        let shared = -1;
        for (let h = 0; h < horizonCount; h++) {
          if (HORIZON[h * 2] === w && HORIZON[h * 2 + 1] === u) shared = h;
        }
        if (shared >= 0) {
          horizonCount--;
          HORIZON[shared * 2] = HORIZON[horizonCount * 2]!;
          HORIZON[shared * 2 + 1] = HORIZON[horizonCount * 2 + 1]!;
        } else {
          HORIZON[horizonCount * 2] = u;
          HORIZON[horizonCount * 2 + 1] = w;
          horizonCount++;
        }
      }
    }
    if (faceCount + horizonCount > EPA_MAX_FACES) {
      writePenetration(best, out);
      return true;
    }
    for (let h = 0; h < horizonCount; h++) addFace(HORIZON[h * 2]!, HORIZON[h * 2 + 1]!, v);
  }
  // Out of iterations: report the best face found.
  let best = -1;
  let bestDistance = Infinity;
  for (let f = 0; f < faceCount; f++) {
    if (PALIVE[f] === 1 && PN[f * 4 + 3]! < bestDistance) {
      bestDistance = PN[f * 4 + 3]!;
      best = f;
    }
  }
  if (best < 0) return false;
  writePenetration(best, out);
  return true;
}

/** Signed volume (×6) of the tetrahedron (a, b, c, d). */
function orientation(a: number, b: number, c: number, d: number): number {
  const abx = PV[b * 9]! - PV[a * 9]!;
  const aby = PV[b * 9 + 1]! - PV[a * 9 + 1]!;
  const abz = PV[b * 9 + 2]! - PV[a * 9 + 2]!;
  const acx = PV[c * 9]! - PV[a * 9]!;
  const acy = PV[c * 9 + 1]! - PV[a * 9 + 1]!;
  const acz = PV[c * 9 + 2]! - PV[a * 9 + 2]!;
  const adx = PV[d * 9]! - PV[a * 9]!;
  const ady = PV[d * 9 + 1]! - PV[a * 9 + 1]!;
  const adz = PV[d * 9 + 2]! - PV[a * 9 + 2]!;
  return (
    adx * (aby * acz - abz * acy) + ady * (abz * acx - abx * acz) + adz * (abx * acy - aby * acx)
  );
}

function addFace(a: number, b: number, c: number): void {
  const f = faceCount++;
  PF[f * 3] = a;
  PF[f * 3 + 1] = b;
  PF[f * 3 + 2] = c;
  const abx = PV[b * 9]! - PV[a * 9]!;
  const aby = PV[b * 9 + 1]! - PV[a * 9 + 1]!;
  const abz = PV[b * 9 + 2]! - PV[a * 9 + 2]!;
  const acx = PV[c * 9]! - PV[a * 9]!;
  const acy = PV[c * 9 + 1]! - PV[a * 9 + 1]!;
  const acz = PV[c * 9 + 2]! - PV[a * 9 + 2]!;
  let nx = aby * acz - abz * acy;
  let ny = abz * acx - abx * acz;
  let nz = abx * acy - aby * acx;
  const length = Math.hypot(nx, ny, nz);
  if (length === 0) {
    // Degenerate sliver: keep it out of the closest-face search.
    PALIVE[f] = 0;
    return;
  }
  nx /= length;
  ny /= length;
  nz /= length;
  PN[f * 4] = nx;
  PN[f * 4 + 1] = ny;
  PN[f * 4 + 2] = nz;
  // The origin is inside, so the distance is ≥ 0 up to round-off.
  PN[f * 4 + 3] = Math.max(0, nx * PV[a * 9]! + ny * PV[a * 9 + 1]! + nz * PV[a * 9 + 2]!);
  PALIVE[f] = 1;
}

/**
 * Adds support points until the polytope is a non-degenerate tetrahedron:
 * along the coordinate axes for a point, perpendicular to a segment, and
 * along the normal of a triangle.
 */
function completeTetrahedron(
  proxyA: ConvexProxy3,
  ta: Float64Array,
  proxyB: ConvexProxy3,
  tb: Float64Array,
): boolean {
  const push = (dx: number, dy: number, dz: number) => {
    supportProxy3(proxyA, ta, dx, dy, dz, SUPPORT, 0);
    supportProxy3(proxyB, tb, -dx, -dy, -dz, SUPPORT, 3);
    const v = vertexCount;
    PV[v * 9] = SUPPORT[0]! - SUPPORT[3]!;
    PV[v * 9 + 1] = SUPPORT[1]! - SUPPORT[4]!;
    PV[v * 9 + 2] = SUPPORT[2]! - SUPPORT[5]!;
    for (let i = 0; i < 6; i++) PV[v * 9 + 3 + i] = SUPPORT[i]!;
    vertexCount++;
  };
  const distinct = (i: number, j: number) =>
    Math.hypot(
      PV[i * 9]! - PV[j * 9]!,
      PV[i * 9 + 1]! - PV[j * 9 + 1]!,
      PV[i * 9 + 2]! - PV[j * 9 + 2]!,
    ) > 1e-12;
  if (vertexCount === 1) {
    for (const [x, y, z] of AXES) {
      push(x, y, z);
      if (distinct(0, 1)) break;
      vertexCount = 1;
    }
    if (vertexCount < 2) return false;
  }
  if (vertexCount === 2) {
    const ex = PV[9]! - PV[0]!;
    const ey = PV[10]! - PV[1]!;
    const ez = PV[11]! - PV[2]!;
    // A unit vector not parallel to the segment, then perpendiculars.
    const ax = Math.abs(ex) < Math.abs(ey) && Math.abs(ex) < Math.abs(ez) ? 1 : 0;
    const ay = ax === 0 && Math.abs(ey) <= Math.abs(ez) ? 1 : 0;
    const az = ax === 0 && ay === 0 ? 1 : 0;
    const px = ey * az - ez * ay;
    const py = ez * ax - ex * az;
    const pz = ex * ay - ey * ax;
    for (const sign of [1, -1]) {
      push(sign * px, sign * py, sign * pz);
      if (triangleArea(0, 1, 2) > 1e-18) break;
      vertexCount = 2;
    }
    if (vertexCount < 3) return false;
  }
  if (vertexCount === 3) {
    const abx = PV[9]! - PV[0]!;
    const aby = PV[10]! - PV[1]!;
    const abz = PV[11]! - PV[2]!;
    const acx = PV[18]! - PV[0]!;
    const acy = PV[19]! - PV[1]!;
    const acz = PV[20]! - PV[2]!;
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    for (const sign of [1, -1]) {
      push(sign * nx, sign * ny, sign * nz);
      if (Math.abs(orientation(0, 1, 2, 3)) > 1e-18) break;
      vertexCount = 3;
    }
    if (vertexCount < 4) return false;
  }
  return Math.abs(orientation(0, 1, 2, 3)) > 1e-18;
}

const AXES = [
  [1, 0, 0],
  [-1, 0, 0],
  [0, 1, 0],
  [0, -1, 0],
  [0, 0, 1],
  [0, 0, -1],
] as const;

function triangleArea(a: number, b: number, c: number): number {
  const abx = PV[b * 9]! - PV[a * 9]!;
  const aby = PV[b * 9 + 1]! - PV[a * 9 + 1]!;
  const abz = PV[b * 9 + 2]! - PV[a * 9 + 2]!;
  const acx = PV[c * 9]! - PV[a * 9]!;
  const acy = PV[c * 9 + 1]! - PV[a * 9 + 1]!;
  const acz = PV[c * 9 + 2]! - PV[a * 9 + 2]!;
  return Math.hypot(aby * acz - abz * acy, abz * acx - abx * acz, abx * acy - aby * acx);
}

/** Depth, normal and witnesses from the barycentrics of the origin's projection on face f. */
function writePenetration(f: number, out: PenetrationOutput3): void {
  const nx = PN[f * 4]!;
  const ny = PN[f * 4 + 1]!;
  const nz = PN[f * 4 + 2]!;
  const depth = PN[f * 4 + 3]!;
  const a = PF[f * 3]!;
  const b = PF[f * 3 + 1]!;
  const c = PF[f * 3 + 2]!;
  // Barycentrics of p = depth·n in triangle (a, b, c).
  const px = depth * nx;
  const py = depth * ny;
  const pz = depth * nz;
  const v0x = PV[b * 9]! - PV[a * 9]!;
  const v0y = PV[b * 9 + 1]! - PV[a * 9 + 1]!;
  const v0z = PV[b * 9 + 2]! - PV[a * 9 + 2]!;
  const v1x = PV[c * 9]! - PV[a * 9]!;
  const v1y = PV[c * 9 + 1]! - PV[a * 9 + 1]!;
  const v1z = PV[c * 9 + 2]! - PV[a * 9 + 2]!;
  const v2x = px - PV[a * 9]!;
  const v2y = py - PV[a * 9 + 1]!;
  const v2z = pz - PV[a * 9 + 2]!;
  const d00 = v0x * v0x + v0y * v0y + v0z * v0z;
  const d01 = v0x * v1x + v0y * v1y + v0z * v1z;
  const d11 = v1x * v1x + v1y * v1y + v1z * v1z;
  const d20 = v2x * v0x + v2y * v0y + v2z * v0z;
  const d21 = v2x * v1x + v2y * v1y + v2z * v1z;
  const denominator = d00 * d11 - d01 * d01;
  const v = denominator !== 0 ? (d11 * d20 - d01 * d21) / denominator : 0;
  const w = denominator !== 0 ? (d00 * d21 - d01 * d20) / denominator : 0;
  const u = 1 - v - w;
  for (let i = 0; i < 3; i++) {
    out.pointA[i] = u * PV[a * 9 + 3 + i]! + v * PV[b * 9 + 3 + i]! + w * PV[c * 9 + 3 + i]!;
    out.pointB[i] = u * PV[a * 9 + 6 + i]! + v * PV[b * 9 + 6 + i]! + w * PV[c * 9 + 6 + i]!;
  }
  out.normal[0] = nx;
  out.normal[1] = ny;
  out.normal[2] = nz;
  out.depth = depth;
}

// ------------------------------------------------------- time of impact

/**
 * Rigid motion of a proxy over a step: the centre `c` moves linearly from
 * c0 to c1 and the rotation turns at constant angular speed from q0 to q1
 * (slerp). `localCenter` is the rotation centre in the proxy frame, so the
 * proxy frame at time t is position c(t) − R(t)·localCenter, rotation q(t).
 */
export interface Sweep3 {
  readonly localCenter: Float64Array;
  readonly c0: Float64Array;
  readonly c1: Float64Array;
  readonly q0: Float64Array;
  readonly q1: Float64Array;
}

export const TOI_SEPARATED = 0;
export const TOI_HIT = 1;
export const TOI_OVERLAPPED = 2;
export const TOI_FAILED = 3;

/** Result of {@link timeOfImpact3}. */
export class TimeOfImpactOutput3 {
  /** One of TOI_SEPARATED, TOI_HIT, TOI_OVERLAPPED, TOI_FAILED. */
  state = TOI_SEPARATED;
  /** Fraction of the step in [0, 1] at which the shapes reach the target separation. */
  t = 1;
  iterations = 0;
}

/** Proxy transform of a sweep at time t into out (7 values). */
export function sweepTransform3(sweep: Sweep3, t: number, out: Float64Array): void {
  slerp(sweep.q0, sweep.q1, t, out, 3);
  const l = sweep.localCenter;
  rotate(out, l[0]!, l[1]!, l[2]!, LOCAL, 0);
  for (let i = 0; i < 3; i++) {
    out[i] = sweep.c0[i]! + t * (sweep.c1[i]! - sweep.c0[i]!) - LOCAL[i]!;
  }
}

/** out[o..o+3] = slerp(q0, q1, t) along the shorter arc. */
function slerp(q0: Float64Array, q1: Float64Array, t: number, out: Float64Array, o: number): void {
  let x = q1[0]!;
  let y = q1[1]!;
  let z = q1[2]!;
  let w = q1[3]!;
  let cosine = q0[0]! * x + q0[1]! * y + q0[2]! * z + q0[3]! * w;
  if (cosine < 0) {
    x = -x;
    y = -y;
    z = -z;
    w = -w;
    cosine = -cosine;
  }
  let s0: number;
  let s1: number;
  if (cosine > 0.9999999) {
    s0 = 1 - t;
    s1 = t;
  } else {
    const angle = Math.acos(cosine);
    const sine = Math.sin(angle);
    s0 = Math.sin((1 - t) * angle) / sine;
    s1 = Math.sin(t * angle) / sine;
  }
  const rx = s0 * q0[0]! + s1 * x;
  const ry = s0 * q0[1]! + s1 * y;
  const rz = s0 * q0[2]! + s1 * z;
  const rw = s0 * q0[3]! + s1 * w;
  const inverseLength = 1 / Math.hypot(rx, ry, rz, rw);
  out[o] = rx * inverseLength;
  out[o + 1] = ry * inverseLength;
  out[o + 2] = rz * inverseLength;
  out[o + 3] = rw * inverseLength;
}

/** Rotation angle of q0⁻¹·q1 in [0, π]. */
function rotationAngle(q0: Float64Array, q1: Float64Array): number {
  const cosine = Math.abs(q0[0]! * q1[0]! + q0[1]! * q1[1]! + q0[2]! * q1[2]! + q0[3]! * q1[3]!);
  return 2 * Math.acos(Math.min(1, cosine));
}

/** Largest distance from the sweep centre to the proxy's core points, plus the radius. */
function sweepRadius(proxy: ConvexProxy3, sweep: Sweep3): number {
  const p = proxy.points;
  const l = sweep.localCenter;
  let max = 0;
  for (let i = 0; i < proxy.count; i++) {
    max = Math.max(
      max,
      Math.hypot(p[i * 3]! - l[0]!, p[i * 3 + 1]! - l[1]!, p[i * 3 + 2]! - l[2]!),
    );
  }
  return max + proxy.radius;
}

const TA = new Float64Array(7);
const TB = new Float64Array(7);
const DISTANCE = new DistanceOutput3();

/**
 * First time t ∈ [0, 1] at which the surfaces of two sweeping proxies come
 * within `target` of each other, by conservative advancement (Mirtich):
 * with surface distance d and closest-point direction n, no point can
 * approach faster than μ = (Δc_A − Δc_B)·n + Δθ_A·r_A + Δθ_B·r_B per unit t,
 * so advancing by (d − target)/μ never steps past contact. Stops within
 * `tolerance` of the target. State TOI_OVERLAPPED means the shapes are
 * already closer than the target at t = 0.
 */
export function timeOfImpact3(
  proxyA: ConvexProxy3,
  sweepA: Sweep3,
  proxyB: ConvexProxy3,
  sweepB: Sweep3,
  target: number,
  tolerance: number,
  out: TimeOfImpactOutput3,
): void {
  const radii = proxyA.radius + proxyB.radius;
  const angularA = rotationAngle(sweepA.q0, sweepA.q1) * sweepRadius(proxyA, sweepA);
  const angularB = rotationAngle(sweepB.q0, sweepB.q1) * sweepRadius(proxyB, sweepB);
  const dax = sweepA.c1[0]! - sweepA.c0[0]!;
  const day = sweepA.c1[1]! - sweepA.c0[1]!;
  const daz = sweepA.c1[2]! - sweepA.c0[2]!;
  const dbx = sweepB.c1[0]! - sweepB.c0[0]!;
  const dby = sweepB.c1[1]! - sweepB.c0[1]!;
  const dbz = sweepB.c1[2]! - sweepB.c0[2]!;
  let t = 0;
  for (let iteration = 0; iteration < 32; iteration++) {
    sweepTransform3(sweepA, t, TA);
    sweepTransform3(sweepB, t, TB);
    gjkDistance3(proxyA, TA, proxyB, TB, DISTANCE);
    const distance = DISTANCE.distance - radii;
    out.iterations = iteration + 1;
    if (distance <= target + tolerance) {
      out.state = iteration === 0 && distance < target - tolerance ? TOI_OVERLAPPED : TOI_HIT;
      out.t = t;
      return;
    }
    // Direction from A's closest point to B's.
    const inverse = 1 / DISTANCE.distance;
    const nx = (DISTANCE.pointB[0]! - DISTANCE.pointA[0]!) * inverse;
    const ny = (DISTANCE.pointB[1]! - DISTANCE.pointA[1]!) * inverse;
    const nz = (DISTANCE.pointB[2]! - DISTANCE.pointA[2]!) * inverse;
    const approach = (dax - dbx) * nx + (day - dby) * ny + (daz - dbz) * nz + angularA + angularB;
    if (approach <= 0) break;
    t += (distance - target) / approach;
    if (t >= 1) break;
  }
  if (out.iterations >= 32 && t < 1) {
    // No convergence: report the last safe (conservative) time.
    out.state = TOI_FAILED;
    out.t = t;
    return;
  }
  out.state = TOI_SEPARATED;
  out.t = 1;
}
