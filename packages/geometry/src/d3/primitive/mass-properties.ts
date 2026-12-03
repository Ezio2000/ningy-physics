import { StrictMath } from "@ningy/physics-core";
import { Matrix3, Vector3, type Vector3Like } from "@ningy/physics-math";

/**
 * Mass, centre of mass and inertia tensor about the centre of mass, all in
 * the shape's local frame. Units follow the inputs: density in kg/m³ gives kg
 * and kg·m².
 */
export class MassProperties3 {
  mass = 0;
  readonly center = new Vector3();
  readonly inertia = new Matrix3().setZero();

  copy(other: MassProperties3): this {
    this.mass = other.mass;
    this.center.copy(other.center);
    this.inertia.copy(other.inertia);
    return this;
  }

  setZero(): this {
    this.mass = 0;
    this.center.setZero();
    this.inertia.setZero();
    return this;
  }
}

export function sphereVolume(radius: number): number {
  return (4 / 3) * Math.PI * StrictMath.powInt(radius, 3);
}

/** Solid sphere: I = 2/5 m r². */
export function sphereMassProperties(
  radius: number,
  density: number,
  out: MassProperties3,
): MassProperties3 {
  const mass = density * sphereVolume(radius);
  const i = 0.4 * mass * radius * radius;
  out.mass = mass;
  out.center.setZero();
  out.inertia.setDiagonal(i, i, i);
  return out;
}

/** Solid box with half extents (a, b, c): Iₓₓ = m/3 (b² + c²), etc. */
export function boxMassProperties(
  halfExtents: Vector3Like,
  density: number,
  out: MassProperties3,
): MassProperties3 {
  const { x, y, z } = halfExtents;
  const mass = density * 8 * x * y * z;
  const k = mass / 3;
  out.mass = mass;
  out.center.setZero();
  out.inertia.setDiagonal(k * (y * y + z * z), k * (x * x + z * z), k * (x * x + y * y));
  return out;
}

export function capsuleVolume(halfHeight: number, radius: number): number {
  return Math.PI * radius * radius * 2 * halfHeight + sphereVolume(radius);
}

/**
 * Capsule along local Y: a cylinder of half height h plus two hemispheres.
 * Each hemisphere's centroid lies 3r/8 from its flat face, so about the
 * capsule centre its perpendicular moment is mₕ(83/320 r² + (h + 3r/8)²),
 * which simplifies to mₕ(2/5 r² + h² + 3hr/4).
 */
export function capsuleMassProperties(
  halfHeight: number,
  radius: number,
  density: number,
  out: MassProperties3,
): MassProperties3 {
  const r2 = radius * radius;
  const cylinderMass = density * Math.PI * r2 * 2 * halfHeight;
  const spheresMass = density * sphereVolume(radius);
  const axial = 0.5 * cylinderMass * r2 + 0.4 * spheresMass * r2;
  const perpendicular =
    cylinderMass * (r2 / 4 + (halfHeight * halfHeight) / 3) +
    spheresMass * (0.4 * r2 + halfHeight * halfHeight + 0.75 * halfHeight * radius);
  out.mass = cylinderMass + spheresMass;
  out.center.setZero();
  out.inertia.setDiagonal(perpendicular, axial, perpendicular);
  return out;
}

/** Solid cylinder along local Y: I_yy = m r²/2, Iₓₓ = m (r²/4 + h²/3). */
export function cylinderMassProperties(
  halfHeight: number,
  radius: number,
  density: number,
  out: MassProperties3,
): MassProperties3 {
  const mass = density * Math.PI * radius * radius * 2 * halfHeight;
  const perpendicular = mass * ((radius * radius) / 4 + (halfHeight * halfHeight) / 3);
  out.mass = mass;
  out.center.setZero();
  out.inertia.setDiagonal(perpendicular, 0.5 * mass * radius * radius, perpendicular);
  return out;
}

/**
 * Solid closed triangle mesh with outward (counter-clockwise) winding.
 *
 * Decomposes the solid into signed tetrahedra `(0, a, b, c)` and accumulates
 * the second-moment (covariance) matrix C = ρ Σ det(A)/120 · [(a+b+c)(a+b+c)ᵀ
 * + aaᵀ + bbᵀ + ccᵀ], the closed form of ∫ x xᵀ dV over a tetrahedron. The
 * covariance is shifted to the centroid (C − m x̄x̄ᵀ) and converted with
 * I = tr(C)·E − C. Exact for any closed polyhedron, convex or not.
 *
 * `vertices` holds packed xyz; `indices` holds three vertex indices per
 * triangle. Precision improves when vertices are near the origin.
 */
export function polyhedronMassProperties(
  vertices: ArrayLike<number>,
  indices: ArrayLike<number>,
  density: number,
  out: MassProperties3,
): MassProperties3 {
  let volume = 0;
  let cx = 0;
  let cy = 0;
  let cz = 0;
  let cxx = 0;
  let cyy = 0;
  let czz = 0;
  let cxy = 0;
  let cxz = 0;
  let cyz = 0;
  for (let t = 0; t + 2 < indices.length; t += 3) {
    const ia = 3 * indices[t]!;
    const ib = 3 * indices[t + 1]!;
    const ic = 3 * indices[t + 2]!;
    const ax = vertices[ia]!;
    const ay = vertices[ia + 1]!;
    const az = vertices[ia + 2]!;
    const bx = vertices[ib]!;
    const by = vertices[ib + 1]!;
    const bz = vertices[ib + 2]!;
    const qx = vertices[ic]!;
    const qy = vertices[ic + 1]!;
    const qz = vertices[ic + 2]!;
    const det = ax * (by * qz - bz * qy) - ay * (bx * qz - bz * qx) + az * (bx * qy - by * qx);
    volume += det / 6;
    const sx = ax + bx + qx;
    const sy = ay + by + qy;
    const sz = az + bz + qz;
    cx += (det / 24) * sx;
    cy += (det / 24) * sy;
    cz += (det / 24) * sz;
    const k = det / 120;
    cxx += k * (sx * sx + ax * ax + bx * bx + qx * qx);
    cyy += k * (sy * sy + ay * ay + by * by + qy * qy);
    czz += k * (sz * sz + az * az + bz * bz + qz * qz);
    cxy += k * (sx * sy + ax * ay + bx * by + qx * qy);
    cxz += k * (sx * sz + ax * az + bx * bz + qx * qz);
    cyz += k * (sy * sz + ay * az + by * bz + qy * qz);
  }
  if (volume <= 0) throw new RangeError("Mesh must be closed with outward winding");
  const mx = cx / volume;
  const my = cy / volume;
  const mz = cz / volume;
  cxx = density * (cxx - volume * mx * mx);
  cyy = density * (cyy - volume * my * my);
  czz = density * (czz - volume * mz * mz);
  cxy = density * (cxy - volume * mx * my);
  cxz = density * (cxz - volume * mx * mz);
  cyz = density * (cyz - volume * my * mz);
  const trace = cxx + cyy + czz;
  out.mass = density * volume;
  out.center.set(mx, my, mz);
  out.inertia.set(trace - cxx, -cxy, -cxz, -cxy, trace - cyy, -cyz, -cxz, -cyz, trace - czz);
  return out;
}

/** Module-private temporaries for {@link accumulateMassProperties}; never escape a call. */
const SHIFT = new Vector3();
const PART_CENTER = new Vector3();
const NEW_CENTER = new Vector3();
const ROTATED = new Matrix3();

/**
 * Adds `part`, placed with local `rotation` (a rotation matrix) and
 * `translation`, to the compound `total`. Inertia of each part is rotated to
 * the compound frame (R I Rᵀ) and both are moved to the new common centre of
 * mass with the parallel axis theorem I + m(|d|²E − d dᵀ).
 */
export function accumulateMassProperties(
  total: MassProperties3,
  part: MassProperties3,
  rotation: Matrix3,
  translation: Vector3Like,
): MassProperties3 {
  const partCenter = rotation.transformVector(part.center, PART_CENTER).add(translation);
  const mass = total.mass + part.mass;
  if (mass <= 0) return total;
  const newCenter = NEW_CENTER.copy(total.center)
    .scale(total.mass / mass)
    .addScaled(partCenter, part.mass / mass);
  shiftInertia(total.inertia, total.mass, SHIFT.subVectors(total.center, newCenter));
  ROTATED.copy(part.inertia).rotateTensor(rotation);
  shiftInertia(ROTATED, part.mass, SHIFT.subVectors(partCenter, newCenter));
  total.inertia.add(ROTATED);
  total.mass = mass;
  total.center.copy(newCenter);
  return total;
}

/**
 * Parallel axis theorem: moves `inertia` (about the centre of mass) to a
 * point displaced by `d` from it: I + m(|d|² E − d dᵀ).
 */
export function shiftInertia(inertia: Matrix3, mass: number, d: Vector3Like): Matrix3 {
  const dd = d.x * d.x + d.y * d.y + d.z * d.z;
  inertia.m00 += mass * (dd - d.x * d.x);
  inertia.m11 += mass * (dd - d.y * d.y);
  inertia.m22 += mass * (dd - d.z * d.z);
  inertia.m01 -= mass * d.x * d.y;
  inertia.m10 -= mass * d.x * d.y;
  inertia.m02 -= mass * d.x * d.z;
  inertia.m20 -= mass * d.x * d.z;
  inertia.m12 -= mass * d.y * d.z;
  inertia.m21 -= mass * d.y * d.z;
  return inertia;
}
