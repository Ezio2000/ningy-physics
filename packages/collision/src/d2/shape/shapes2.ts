import { ValidationError, StrictMath } from "@ningy/physics-core";
import {
  type ConvexProxy2,
  MassProperties2,
  capsule2MassProperties,
  circleMassProperties,
  convexHull2,
  polygonMassProperties,
  rayCapsule2,
  rayCircle,
  rayPolygon,
} from "@ningy/physics-geometry";
import { Vector2, type Vector2Like } from "@ningy/physics-math";

/** 2D shape type codes; they index the 2D dispatch table. */
export const SHAPE2_CIRCLE = 0;
/** Convex polygons. */
export const SHAPE2_POLYGON = 1;
/**
 * Capsules. They act as two-vertex rounded polygons against polygons and
 * capsules, but against circles they need a segment test: a zero-area
 * polygon cannot tell "inside" from "beyond an end" by edge separations.
 */
export const SHAPE2_CAPSULE = 2;

/** Vertex limit of convex polygons (as in Box2D); keeps clipping and SAT bounded. */
export const MAX_POLYGON_VERTICES = 8;

/**
 * Immutable planar collision geometry in its local frame (flyweight).
 * Bounds use the shared `[minX, minY, minZ, maxX, maxY, maxZ]` layout with z = 0.
 */
export interface Shape2 {
  readonly type: number;
  /** Radius of an origin-centred disc enclosing the shape. */
  readonly boundingRadius: number;
  /** Writes the tight world AABB for a placement `(px, py)` with rotation `(cos, sin)`. */
  computeAabb(
    px: number,
    py: number,
    cos: number,
    sin: number,
    out: Float64Array,
    offset: number,
  ): void;
  computeMassProperties(density: number, out: MassProperties2): MassProperties2;
  /** Local-frame ray query; see `@ningy/physics-geometry` ray conventions. */
  raycast(origin: Vector2Like, direction: Vector2Like, maxT: number, normal?: Vector2): number;
  /** The shape as core points plus a radius (local frame), for GJK and time of impact. */
  readonly proxy: ConvexProxy2;
}

/**
 * Convex polygon swept by a disc of `radius`: counter-clockwise `vertices`
 * and outward unit edge `normals` (normal i belongs to edge i → i+1), packed
 * xy. A capsule is the two-vertex case, so polygon contact generation
 * handles both.
 */
export interface RoundedPolygon2 {
  readonly count: number;
  readonly vertices: Float64Array;
  readonly normals: Float64Array;
  readonly radius: number;
}

function requirePositive(value: number, path: string): number {
  if (!Number.isFinite(value) || value <= 0) {
    throw new ValidationError(path, `expected a positive finite number, got ${value}`);
  }
  return value;
}

function writeAabb(
  out: Float64Array,
  offset: number,
  minX: number,
  minY: number,
  maxX: number,
  maxY: number,
): void {
  out[offset] = minX;
  out[offset + 1] = minY;
  out[offset + 2] = 0;
  out[offset + 3] = maxX;
  out[offset + 4] = maxY;
  out[offset + 5] = 0;
}

function polygonAabb(
  polygon: RoundedPolygon2,
  px: number,
  py: number,
  cos: number,
  sin: number,
  out: Float64Array,
  offset: number,
): void {
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  const v = polygon.vertices;
  for (let i = 0; i < polygon.count; i++) {
    const x = px + cos * v[2 * i]! - sin * v[2 * i + 1]!;
    const y = py + sin * v[2 * i]! + cos * v[2 * i + 1]!;
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  }
  const r = polygon.radius;
  writeAabb(out, offset, minX - r, minY - r, maxX + r, maxY + r);
}

export class CircleShape2 implements Shape2 {
  readonly type = SHAPE2_CIRCLE;
  readonly radius: number;
  readonly boundingRadius: number;
  readonly proxy: ConvexProxy2;

  constructor(radius: number) {
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = radius;
    this.proxy = { points: new Float64Array(2), count: 1, radius };
  }

  computeAabb(
    px: number,
    py: number,
    _cos: number,
    _sin: number,
    out: Float64Array,
    offset: number,
  ): void {
    const r = this.radius;
    writeAabb(out, offset, px - r, py - r, px + r, py + r);
  }

  computeMassProperties(density: number, out: MassProperties2): MassProperties2 {
    return circleMassProperties(this.radius, density, out);
  }

  raycast(origin: Vector2Like, direction: Vector2Like, maxT: number, normal?: Vector2): number {
    return rayCircle(origin, direction, ORIGIN, this.radius, maxT, normal);
  }
}

/** Capsule along the local Y axis: core segment `[−halfHeight, halfHeight]`, end radius `radius`. */
export class CapsuleShape2 implements Shape2, RoundedPolygon2 {
  readonly type = SHAPE2_CAPSULE;
  readonly count = 2;
  readonly halfHeight: number;
  readonly radius: number;
  readonly boundingRadius: number;
  readonly vertices: Float64Array;
  readonly normals: Float64Array;
  readonly proxy: ConvexProxy2;
  private readonly bottom: Vector2;
  private readonly top: Vector2;

  constructor(halfHeight: number, radius: number) {
    this.halfHeight = requirePositive(halfHeight, "halfHeight");
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = halfHeight + radius;
    this.vertices = new Float64Array([0, -halfHeight, 0, halfHeight]);
    // Edge 0 runs up (+Y), outward normal +X; edge 1 runs down, normal −X.
    this.normals = new Float64Array([1, 0, -1, 0]);
    this.bottom = new Vector2(0, -halfHeight);
    this.top = new Vector2(0, halfHeight);
    this.proxy = { points: this.vertices, count: 2, radius };
  }

  computeAabb(
    px: number,
    py: number,
    cos: number,
    sin: number,
    out: Float64Array,
    offset: number,
  ): void {
    polygonAabb(this, px, py, cos, sin, out, offset);
  }

  computeMassProperties(density: number, out: MassProperties2): MassProperties2 {
    return capsule2MassProperties(this.halfHeight, this.radius, density, out);
  }

  raycast(origin: Vector2Like, direction: Vector2Like, maxT: number, normal?: Vector2): number {
    return rayCapsule2(origin, direction, this.bottom, this.top, this.radius, maxT, normal);
  }
}

/** Convex polygon with up to {@link MAX_POLYGON_VERTICES} vertices. */
export class PolygonShape2 implements Shape2, RoundedPolygon2 {
  readonly type = SHAPE2_POLYGON;
  readonly count: number;
  readonly radius = 0;
  readonly boundingRadius: number;
  readonly vertices: Float64Array;
  readonly normals: Float64Array;
  readonly proxy: ConvexProxy2;
  /** Mass properties at unit density, scaled by density on request. */
  private readonly unitMass: MassProperties2;

  /**
   * Builds the convex hull of `points`. Throws `ValidationError` when the
   * hull is degenerate (fewer than three non-collinear points) or has more
   * than {@link MAX_POLYGON_VERTICES} vertices.
   */
  constructor(points: readonly Vector2Like[]) {
    for (const [i, p] of points.entries()) {
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) {
        throw new ValidationError(`points[${i}]`, "expected finite coordinates");
      }
    }
    const hull = convexHull2(points, 1e-6);
    if (hull.length < 3) throw new ValidationError("points", "polygon is degenerate");
    if (hull.length > MAX_POLYGON_VERTICES) {
      throw new ValidationError(
        "points",
        `polygon has ${hull.length} vertices, at most ${MAX_POLYGON_VERTICES} allowed`,
      );
    }
    this.count = hull.length;
    this.vertices = new Float64Array(2 * this.count);
    this.normals = new Float64Array(2 * this.count);
    const corners = hull.map((i) => new Vector2(points[i]!.x, points[i]!.y));
    let boundingRadius = 0;
    for (let i = 0; i < this.count; i++) {
      const v = corners[i]!;
      const w = corners[(i + 1) % this.count]!;
      this.vertices[2 * i] = v.x;
      this.vertices[2 * i + 1] = v.y;
      const edge = new Vector2(w.y - v.y, v.x - w.x);
      edge.normalize();
      this.normals[2 * i] = edge.x;
      this.normals[2 * i + 1] = edge.y;
      boundingRadius = Math.max(boundingRadius, v.length());
    }
    this.boundingRadius = boundingRadius;
    this.unitMass = polygonMassProperties(corners, 1, new MassProperties2());
    this.proxy = { points: this.vertices, count: this.count, radius: 0 };
  }

  /** Axis-aligned box of half extents `hx`, `hy`, optionally centred at `center` and rotated by `angle`. */
  static box(hx: number, hy: number, center: Vector2Like = ORIGIN, angle = 0): PolygonShape2 {
    requirePositive(hx, "hx");
    requirePositive(hy, "hy");
    const c = StrictMath.cos(angle);
    const s = StrictMath.sin(angle);
    const corners = [
      [-hx, -hy],
      [hx, -hy],
      [hx, hy],
      [-hx, hy],
    ] as const;
    return new PolygonShape2(
      corners.map(([x, y]) => ({ x: center.x + c * x - s * y, y: center.y + s * x + c * y })),
    );
  }

  computeAabb(
    px: number,
    py: number,
    cos: number,
    sin: number,
    out: Float64Array,
    offset: number,
  ): void {
    polygonAabb(this, px, py, cos, sin, out, offset);
  }

  computeMassProperties(density: number, out: MassProperties2): MassProperties2 {
    out.mass = this.unitMass.mass * density;
    out.center.copy(this.unitMass.center);
    out.inertia = this.unitMass.inertia * density;
    return out;
  }

  raycast(origin: Vector2Like, direction: Vector2Like, maxT: number, normal?: Vector2): number {
    return rayPolygon(origin, direction, this.vertices, this.normals, this.count, maxT, normal);
  }
}

const ORIGIN = Object.freeze(new Vector2());
