import { supportPoint } from "@ningy/physics-geometry";
import { Vector3, orthonormalBasis } from "@ningy/physics-math";
import type { ConvexSupport } from "./support.js";
import type { ConvexWitness } from "./gjk.js";
import { writeContact } from "./convex-contact.js";
import type { ContactGeometry, ContactVisitor } from "../shared/colliders.js";
type P = readonly [number, number];
const edge = (a: P, b: P, c: P) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
const distance2 = (a: P, b: P) => (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2;
function hull(vertices: P[], eps: number): P[] {
  const sorted = vertices.sort((a, b) => a[0] - b[0] || a[1] - b[1]),
    unique: P[] = [];
  for (const p of sorted) if (!unique.some((q) => distance2(p, q) <= eps * eps)) unique.push(p);
  if (unique.length < 3) return unique;
  function half(order: readonly P[]) {
    const h: P[] = [];
    for (const p of order) {
      while (h.length >= 2) {
        const a = h[h.length - 2]!,
          b = h[h.length - 1]!;
        if (edge(a, b, p) > eps * Math.sqrt(distance2(a, b))) break;
        h.pop();
      }
      h.push(p);
    }
    h.pop();
    return h;
  }
  return [...half(unique), ...half(unique.reverse())];
}
function inside(p: P, h: P[], eps: number): boolean {
  if (h.length === 1) return distance2(p, h[0]!) <= eps * eps;
  if (h.length === 2) {
    const [a, b] = h as [P, P],
      d = distance2(a, b);
    return (
      Math.abs(edge(a, b, p)) <= eps * Math.sqrt(d) &&
      (p[0] - a[0]) * (p[0] - b[0]) + (p[1] - a[1]) * (p[1] - b[1]) <= eps * (Math.sqrt(d) + eps)
    );
  }
  for (let i = 0; i < h.length; i++) {
    const a = h[i]!,
      b = h[(i + 1) % h.length]!;
    if (edge(a, b, p) < -eps * Math.sqrt(distance2(a, b))) return false;
  }
  return true;
}
function intersection(a: P[], b: P[], eps: number): P[] {
  const points = [...a.filter((p) => inside(p, b, eps)), ...b.filter((p) => inside(p, a, eps))];
  const edges = (h: P[]) => (h.length > 2 ? h.length : h.length - 1);
  for (let i = 0; i < edges(a); i++)
    for (let j = 0; j < edges(b); j++) {
      const p = a[i]!,
        q = a[(i + 1) % a.length]!,
        r = b[j]!,
        s = b[(j + 1) % b.length]!,
        ux = q[0] - p[0],
        uy = q[1] - p[1],
        vx = s[0] - r[0],
        vy = s[1] - r[1],
        den = ux * vy - uy * vx;
      if (Math.abs(den) <= 1e-13 * Math.hypot(ux, uy) * Math.hypot(vx, vy)) continue;
      const x = r[0] - p[0],
        y = r[1] - p[1],
        t = (x * vy - y * vx) / den,
        u = (x * uy - y * ux) / den;
      if (t >= 0 && t <= 1 && u >= 0 && u <= 1) points.push([p[0] + t * ux, p[1] + t * uy]);
    }
  return hull(points, eps);
}
const ring = Array.from(
  { length: 8 },
  (_, i) => [Math.cos((i * Math.PI) / 4), Math.sin((i * Math.PI) / 4)] as const,
);
function face(
  shape: ConvexSupport,
  delta: Vector3,
  n: Vector3,
  u: Vector3,
  v: Vector3,
  sign: number,
  eps: number,
) {
  const work = supportPoint(),
    pts: P[] = [],
    margin = shape.margin,
    dx = sign * n[0],
    dy = sign * n[1],
    dz = sign * n[2];
  shape.support(dx, dy, dz, work);
  const height =
    Vector3.dot(n, delta) + n[0] * work.x + n[1] * work.y + n[2] * work.z + sign * margin;
  for (const [i, j] of ring) {
    const k = 1e-7;
    shape.support(
      dx + k * (i * u[0] + j * v[0]),
      dy + k * (i * u[1] + j * v[1]),
      dz + k * (i * u[2] + j * v[2]),
      work,
    );
    const p: Vector3 = [
      delta[0] + work.x + dx * margin,
      delta[1] + work.y + dy * margin,
      delta[2] + work.z + dz * margin,
    ];
    if (Math.abs(Vector3.dot(p, n) - height) <= eps)
      pts.push([Vector3.dot(p, u), Vector3.dot(p, v)]);
  }
  return { height, points: hull(pts, eps) };
}
function reduce(p: P[], maximum: number): P[] {
  if (p.length <= maximum) return p;
  // Maximize patch area with a diagonal, then extrema on its two sides.
  let far = -1,
    first = 0,
    second = 1;
  for (let i = 0; i < p.length; i++)
    for (let j = i + 1; j < p.length; j++) {
      const d = distance2(p[i]!, p[j]!);
      if (d > far) {
        far = d;
        first = i;
        second = j;
      }
    }
  let lo = 0,
    hi = 0,
    l = first,
    h = second;
  for (let i = 0; i < p.length; i++) {
    const d = edge(p[first]!, p[second]!, p[i]!);
    if (d < lo) {
      lo = d;
      l = i;
    }
    if (d > hi) {
      hi = d;
      h = i;
    }
  }
  return p.filter((_, i) => i === first || i === second || (maximum > 2 && (i === l || i === h)));
}
/** Clip opposing support features in their common tangent plane and retain up to four widely spaced anchors. */
export function convexContacts(
  a: ConvexSupport,
  b: ConvexSupport,
  w: ConvexWitness,
  c: ContactGeometry,
  visit: ContactVisitor,
): void {
  const n = w.normal,
    delta: Vector3 = [b.x - a.x, b.y - a.y, b.z - a.z],
    size = Math.max(Number.MIN_VALUE, Math.min(a.radius, b.radius)),
    eps = 2e-6 * size;
  const [u, v] =
    a.dimension === 2 ? [[n[1], -n[0], 0] as Vector3, [0, 0, 1] as Vector3] : orthonormalBasis(n);
  const fa = face(a, [0, 0, 0], n, u, v, 1, eps),
    fb = face(b, delta, n, u, v, -1, eps);
  const candidates =
      fa.points.length && fb.points.length ? intersection(fa.points, fb.points, eps) : [],
    points = reduce(candidates, a.dimension === 2 ? 2 : 4);
  writeContact(w, a, [b.x, b.y, b.z], c);
  if (points.length < 2) {
    visit(c);
    return;
  }
  const feature = c.feature;
  for (let i = 0; i < points.length; i++) {
    const [x, y] = points[i]!,
      px = x * u[0] + y * v[0],
      py = x * u[1] + y * v[1],
      pz = x * u[2] + y * v[2];
    c.rax = px + fa.height * n[0];
    c.ray = py + fa.height * n[1];
    c.raz = pz + fa.height * n[2];
    c.rbx = px + fb.height * n[0] - delta[0];
    c.rby = py + fb.height * n[1] - delta[1];
    c.rbz = pz + fb.height * n[2] - delta[2];
    c.feature = feature * 5 + i + 1;
    visit(c);
  }
}
