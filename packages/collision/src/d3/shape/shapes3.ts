import { ValidationError, StrictMath } from "@ningy/physics-core";
import {
  ConvexHull3,
  type ConvexProxy3,
  type MassProperties3,
  boxMassProperties,
  capsuleMassProperties,
  rayAabb,
  rayCapsule,
  raySphere,
  sphereMassProperties,
  supportBox,
  supportCapsule,
  supportSphere,
} from "@ningy/physics-geometry";
import { type Matrix3, Vector3, type Vector3Like } from "@ningy/physics-math";
import { MAX_HULL_VERTICES } from "../narrowphase/primitive/hull-limits.js";

/** Shape type codes; they index the narrow-phase dispatch table. */
export const SHAPE_SPHERE = 0;
export const SHAPE_CAPSULE = 1;
export const SHAPE_BOX = 2;
export const SHAPE_CONVEX_HULL = 3;
/** Number of built-in shape types; extension types use codes from here on. */
export const BUILTIN_SHAPE_TYPES = 4;

/**
 * Immutable collision geometry in its local frame (flyweight: one shape may
 * be shared by many colliders). Placement comes from the collider.
 */
export interface Shape3 {
  readonly type: number;
  /** Radius of an origin-centred sphere enclosing the shape. */
  readonly boundingRadius: number;
  /** Writes the tight world AABB `[minX, minY, minZ, maxX, maxY, maxZ]` at `out[offset]`. */
  computeAabb(position: Vector3Like, rotation: Matrix3, out: Float64Array, offset: number): void;
  computeMassProperties(density: number, out: MassProperties3): MassProperties3;
  /** Local-frame ray query; see `@ningy/physics-geometry` ray conventions. */
  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number;
  /** Local support point in `direction`. */
  support(direction: Vector3Like, out: Vector3): Vector3;
  /**
   * The shape as core points plus a radius (local frame), the form GJK,
   * EPA and time-of-impact queries work on.
   */
  readonly proxy: ConvexProxy3;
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
  cx: number,
  cy: number,
  cz: number,
  ex: number,
  ey: number,
  ez: number,
): void {
  out[offset] = cx - ex;
  out[offset + 1] = cy - ey;
  out[offset + 2] = cz - ez;
  out[offset + 3] = cx + ex;
  out[offset + 4] = cy + ey;
  out[offset + 5] = cz + ez;
}

export class SphereShape implements Shape3 {
  readonly type = SHAPE_SPHERE;
  readonly radius: number;
  readonly boundingRadius: number;

  readonly proxy: ConvexProxy3;

  constructor(radius: number) {
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = radius;
    this.proxy = { points: new Float64Array(3), count: 1, radius };
  }

  computeAabb(position: Vector3Like, _rotation: Matrix3, out: Float64Array, offset: number): void {
    const r = this.radius;
    writeAabb(out, offset, position.x, position.y, position.z, r, r, r);
  }

  computeMassProperties(density: number, out: MassProperties3): MassProperties3 {
    return sphereMassProperties(this.radius, density, out);
  }

  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number {
    return raySphere(origin, direction, ORIGIN, this.radius, maxT, normal);
  }

  support(direction: Vector3Like, out: Vector3): Vector3 {
    return supportSphere(this.radius, direction, out);
  }
}

/** Capsule along the local Y axis: segment `[−halfHeight, halfHeight]` swept by `radius`. */
export class CapsuleShape implements Shape3 {
  readonly type = SHAPE_CAPSULE;
  readonly halfHeight: number;
  readonly radius: number;
  readonly boundingRadius: number;
  readonly proxy: ConvexProxy3;
  private readonly top: Vector3;
  private readonly bottom: Vector3;

  constructor(halfHeight: number, radius: number) {
    this.halfHeight = requirePositive(halfHeight, "halfHeight");
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = halfHeight + radius;
    this.top = new Vector3(0, halfHeight, 0);
    this.bottom = new Vector3(0, -halfHeight, 0);
    this.proxy = {
      points: new Float64Array([0, -halfHeight, 0, 0, halfHeight, 0]),
      count: 2,
      radius,
    };
  }

  computeAabb(position: Vector3Like, rotation: Matrix3, out: Float64Array, offset: number): void {
    // Segment axis in world space is the rotated local Y (column 1).
    const h = this.halfHeight;
    const r = this.radius;
    writeAabb(
      out,
      offset,
      position.x,
      position.y,
      position.z,
      Math.abs(rotation.m01) * h + r,
      Math.abs(rotation.m11) * h + r,
      Math.abs(rotation.m21) * h + r,
    );
  }

  computeMassProperties(density: number, out: MassProperties3): MassProperties3 {
    return capsuleMassProperties(this.halfHeight, this.radius, density, out);
  }

  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number {
    return rayCapsule(origin, direction, this.bottom, this.top, this.radius, maxT, normal);
  }

  support(direction: Vector3Like, out: Vector3): Vector3 {
    return supportCapsule(this.halfHeight, this.radius, direction, out);
  }
}

export class BoxShape implements Shape3 {
  readonly type = SHAPE_BOX;
  readonly halfExtents: Readonly<Vector3>;
  readonly boundingRadius: number;
  readonly proxy: ConvexProxy3;
  /** The box as a polyhedron, for contacts against convex hulls. */
  readonly hull: ConvexHull3;
  private readonly negativeHalfExtents: Vector3;

  constructor(halfExtents: Vector3Like) {
    const h = new Vector3(
      requirePositive(halfExtents.x, "halfExtents.x"),
      requirePositive(halfExtents.y, "halfExtents.y"),
      requirePositive(halfExtents.z, "halfExtents.z"),
    );
    this.halfExtents = Object.freeze(h);
    this.negativeHalfExtents = h.clone().negate();
    this.boundingRadius = h.length();
    this.hull = ConvexHull3.box(h.x, h.y, h.z);
    this.proxy = { points: this.hull.vertices, count: this.hull.vertexCount, radius: 0 };
  }

  computeAabb(position: Vector3Like, rotation: Matrix3, out: Float64Array, offset: number): void {
    const { x, y, z } = this.halfExtents;
    writeAabb(
      out,
      offset,
      position.x,
      position.y,
      position.z,
      Math.abs(rotation.m00) * x + Math.abs(rotation.m01) * y + Math.abs(rotation.m02) * z,
      Math.abs(rotation.m10) * x + Math.abs(rotation.m11) * y + Math.abs(rotation.m12) * z,
      Math.abs(rotation.m20) * x + Math.abs(rotation.m21) * y + Math.abs(rotation.m22) * z,
    );
  }

  computeMassProperties(density: number, out: MassProperties3): MassProperties3 {
    return boxMassProperties(this.halfExtents, density, out);
  }

  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number {
    return rayAabb(origin, direction, this.negativeHalfExtents, this.halfExtents, maxT, normal);
  }

  support(direction: Vector3Like, out: Vector3): Vector3 {
    return supportBox(this.halfExtents, direction, out);
  }
}

/**
 * Convex polyhedron: the convex hull of the given points (packed xyz or
 * vector list), with coplanar faces merged. Interior and coplanar points
 * are dropped. Contacts against boxes and other hulls use the separating
 * axis test with face clipping; against spheres and capsules GJK and EPA.
 * Queries are linear in the vertex count, so hulls of up to a few dozen
 * vertices are the intended use.
 */
export class ConvexHullShape implements Shape3 {
  readonly type = SHAPE_CONVEX_HULL;
  readonly hull: ConvexHull3;
  /**
   * The points the hull was built from (a packed xyz copy). Rebuilding from
   * the hull's own vertices can order faces differently, so serialization
   * keeps these to reproduce the identical hull.
   */
  readonly points: Float64Array;
  readonly boundingRadius: number;
  readonly proxy: ConvexProxy3;

  constructor(points: ArrayLike<number> | readonly Vector3Like[]) {
    const packed = toPacked(points);
    if (packed.length < 12) {
      throw new ValidationError("points", "a convex hull needs at least four points");
    }
    for (let i = 0; i < packed.length; i++) {
      if (!Number.isFinite(packed[i]!)) {
        throw new ValidationError(`points[${Math.floor(i / 3)}]`, "expected finite coordinates");
      }
    }
    const hull = ConvexHull3.fromPoints(packed);
    if (hull === undefined) {
      throw new ValidationError("points", "the points must span a volume");
    }
    if (hull.vertexCount > MAX_HULL_VERTICES) {
      throw new ValidationError("points", `the hull has more than ${MAX_HULL_VERTICES} vertices`);
    }
    this.hull = hull;
    this.points = packed;
    const v = hull.vertices;
    let radius = 0;
    for (let i = 0; i < v.length; i += 3)
      radius = Math.max(radius, StrictMath.hypot(v[i]!, v[i + 1]!, v[i + 2]!));
    this.boundingRadius = radius;
    this.proxy = { points: v, count: hull.vertexCount, radius: 0 };
  }

  computeAabb(position: Vector3Like, rotation: Matrix3, out: Float64Array, offset: number): void {
    const v = this.hull.vertices;
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    const r = rotation;
    for (let i = 0; i < v.length; i += 3) {
      const x = v[i]!;
      const y = v[i + 1]!;
      const z = v[i + 2]!;
      const wx = r.m00 * x + r.m01 * y + r.m02 * z;
      const wy = r.m10 * x + r.m11 * y + r.m12 * z;
      const wz = r.m20 * x + r.m21 * y + r.m22 * z;
      minX = Math.min(minX, wx);
      minY = Math.min(minY, wy);
      minZ = Math.min(minZ, wz);
      maxX = Math.max(maxX, wx);
      maxY = Math.max(maxY, wy);
      maxZ = Math.max(maxZ, wz);
    }
    out[offset] = position.x + minX;
    out[offset + 1] = position.y + minY;
    out[offset + 2] = position.z + minZ;
    out[offset + 3] = position.x + maxX;
    out[offset + 4] = position.y + maxY;
    out[offset + 5] = position.z + maxZ;
  }

  computeMassProperties(density: number, out: MassProperties3): MassProperties3 {
    return this.hull.computeMassProperties(density, out);
  }

  raycast(origin: Vector3Like, direction: Vector3Like, maxT: number, normal?: Vector3): number {
    return this.hull.raycast(origin, direction, maxT, normal);
  }

  support(direction: Vector3Like, out: Vector3): Vector3 {
    const i = this.hull.supportIndex(direction.x, direction.y, direction.z);
    return out.fromArray(this.hull.vertices, i * 3);
  }
}

function toPacked(points: ArrayLike<number> | readonly Vector3Like[]): Float64Array {
  if (points.length > 0 && typeof points[0] === "object") {
    const list = points as readonly Vector3Like[];
    const packed = new Float64Array(list.length * 3);
    list.forEach((p, i) => {
      packed[i * 3] = p.x;
      packed[i * 3 + 1] = p.y;
      packed[i * 3 + 2] = p.z;
    });
    return packed;
  }
  return Float64Array.from(points as ArrayLike<number>);
}

const ORIGIN = Object.freeze(new Vector3());
