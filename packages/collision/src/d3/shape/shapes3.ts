import { ValidationError } from "@ningy/physics-core";
import {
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

/** Shape type codes; they index the narrow-phase dispatch table. */
export const SHAPE_SPHERE = 0;
export const SHAPE_CAPSULE = 1;
export const SHAPE_BOX = 2;
/** Number of built-in shape types; extension types use codes from here on. */
export const BUILTIN_SHAPE_TYPES = 3;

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

  constructor(radius: number) {
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = radius;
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
  private readonly top: Vector3;
  private readonly bottom: Vector3;

  constructor(halfHeight: number, radius: number) {
    this.halfHeight = requirePositive(halfHeight, "halfHeight");
    this.radius = requirePositive(radius, "radius");
    this.boundingRadius = halfHeight + radius;
    this.top = new Vector3(0, halfHeight, 0);
    this.bottom = new Vector3(0, -halfHeight, 0);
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

const ORIGIN = Object.freeze(new Vector3());
