import { StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import type { ColliderStore3, Shape3, TreeBroadPhase } from "@ningy/physics-collision";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_STATIC,
  type RigidBodyStore3,
} from "@ningy/physics-dynamics";
import {
  type ConvexHull3,
  type ConvexProxy3,
  TOI_FAILED,
  TOI_HIT,
  TOI_SEPARATED,
  TimeOfImpactOutput,
  timeOfImpact3,
} from "@ningy/physics-geometry";
import type { ContinuousSettings } from "../shared/continuous-settings.js";

/**
 * Continuous collision for 3D worlds (Box2D v3 approach). After the
 * position solve, a dynamic body that moved more than `threshold` times its
 * smallest collider extent in the step is swept from its start pose to its
 * end pose against static colliders. The earliest time of impact found
 * moves the body back to that pose; its velocity is kept, so the next
 * step's speculative contact stops it at the surface.
 *
 * Hits at t = 0 (already touching) are left to the contact solver; for
 * those, a small sphere around the shape's centre of mass is swept instead,
 * which still prevents tunnelling through a wall the body was touching.
 * Only static geometry is considered: dynamic–dynamic pairs rely on
 * speculative contacts.
 */
export class ContinuousSolver3 {
  private startPosition = new Float64Array(0);
  private startOrientation = new Float64Array(0);
  private readonly extents = new WeakMap<Shape3, number>();
  private readonly output = new TimeOfImpactOutput();
  /**
   * Per body row: smallest collider extent (Infinity without solid
   * colliders) and largest reach from the centre of mass, cached until a
   * body or collider is added or removed (or mass properties change).
   */
  private minExtents = new Float64Array(0);
  private maxExtents = new Float64Array(0);
  private extentBodyVersion = -1;
  private extentColliderVersion = -1;
  private extentMassVersion = -1;
  private readonly box = new Float64Array(6);
  private readonly moving = {
    localCenter: new Float64Array(3),
    c0: new Float64Array(3),
    c1: new Float64Array(3),
    q0: new Float64Array(4),
    q1: new Float64Array(4),
  };
  private readonly fixed = {
    localCenter: new Float64Array(3),
    c0: new Float64Array(3),
    c1: new Float64Array(3),
    q0: new Float64Array(4),
    q1: new Float64Array(4),
  };
  private readonly core: { points: Float64Array; count: number; radius: number } = {
    points: new Float64Array(3),
    count: 1,
    radius: 0,
  };

  /** Records the poses at the start of the position integration. */
  saveStartPoses(bodies: RigidBodyStore3): void {
    const n = bodies.size;
    if (this.startPosition.length < n * 3) {
      this.startPosition = new Float64Array(Math.max(n, 64) * 6);
      this.startOrientation = new Float64Array(Math.max(n, 64) * 8);
    }
    this.startPosition.set(bodies.columns.position.subarray(0, n * 3));
    this.startOrientation.set(bodies.columns.orientation.subarray(0, n * 4));
  }

  /** Runs the continuous pass; returns the number of bodies moved back. */
  solve(
    bodies: RigidBodyStore3,
    colliders: ColliderStore3,
    bodyColliders: ReadonlyMap<Entity, readonly Entity[]>,
    broadPhase: TreeBroadPhase,
    canCollide: (colliderRow: number, otherRow: number) => boolean,
    settings: ContinuousSettings,
  ): number {
    this.refreshExtents(bodies, colliders, bodyColliders);
    const b = bodies.columns;
    let moved = 0;
    for (let row = 0; row < bodies.size; row++) {
      if (b.type[row] !== BODY_DYNAMIC || (b.flags[row]! & BODY_AWAKE) === 0) continue;
      const minExtent = this.minExtents[row]!;
      if (minExtent === Infinity) continue;
      // Motion bound: translation plus rotation angle times the reach.
      const dx = b.position[row * 3]! - this.startPosition[row * 3]!;
      const dy = b.position[row * 3 + 1]! - this.startPosition[row * 3 + 1]!;
      const dz = b.position[row * 3 + 2]! - this.startPosition[row * 3 + 2]!;
      const angle = rotationAngle(this.startOrientation, b.orientation, row);
      const reach = this.maxExtents[row]!;
      if (StrictMath.hypot(dx, dy, dz) + angle * reach <= settings.threshold * minExtent) continue;
      const list = bodyColliders.get(bodies.entityAt(row))!;
      let fraction = 1;
      for (const collider of list) {
        const cRow = colliders.rowOf(collider);
        if (colliders.isSensor(cRow)) continue;
        fraction = Math.min(
          fraction,
          this.sweepCollider(
            bodies,
            row,
            angle > 0,
            colliders,
            cRow,
            broadPhase,
            canCollide,
            settings,
          ),
        );
      }
      if (fraction < 1) {
        this.moveBack(bodies, row, fraction);
        moved++;
      }
    }
    return moved;
  }

  /** Recomputes the per-body extents when bodies, colliders or mass properties changed. */
  private refreshExtents(
    bodies: RigidBodyStore3,
    colliders: ColliderStore3,
    bodyColliders: ReadonlyMap<Entity, readonly Entity[]>,
  ): void {
    if (
      this.extentBodyVersion === bodies.version &&
      this.extentColliderVersion === colliders.version &&
      this.extentMassVersion === bodies.massVersion
    ) {
      return;
    }
    this.extentBodyVersion = bodies.version;
    this.extentColliderVersion = colliders.version;
    this.extentMassVersion = bodies.massVersion;
    const n = bodies.size;
    if (this.minExtents.length < n) {
      this.minExtents = new Float64Array(Math.max(n, 64) * 2);
      this.maxExtents = new Float64Array(Math.max(n, 64) * 2);
    }
    const b = bodies.columns;
    const c = colliders.columns;
    for (let row = 0; row < n; row++) {
      let minExtent = Infinity;
      let maxExtent = 0;
      for (const collider of bodyColliders.get(bodies.entityAt(row)) ?? []) {
        const cRow = colliders.rowOf(collider);
        if (colliders.isSensor(cRow)) continue;
        const shape = colliders.shape(cRow);
        minExtent = Math.min(minExtent, this.minExtent(shape));
        let offset = 0;
        for (let i = 0; i < 3; i++) {
          offset += StrictMath.powInt(
            c.localPosition[cRow * 3 + i]! - b.localCenter[row * 3 + i]!,
            2,
          );
        }
        maxExtent = Math.max(maxExtent, Math.sqrt(offset) + shape.boundingRadius);
      }
      this.minExtents[row] = minExtent;
      this.maxExtents[row] = maxExtent;
    }
  }

  /** Earliest time of impact of one collider against static colliders (1 when none). */
  private sweepCollider(
    bodies: RigidBodyStore3,
    row: number,
    isRotating: boolean,
    colliders: ColliderStore3,
    cRow: number,
    broadPhase: TreeBroadPhase,
    canCollide: (colliderRow: number, otherRow: number) => boolean,
    settings: ContinuousSettings,
  ): number {
    const b = bodies.columns;
    const c = colliders.columns;
    const shape = colliders.shape(cRow);
    // Sweep of the shape frame about the body's centre of mass:
    // q(t) = q_body(t)·q_local, centre in the shape frame R_localᵀ(center − p_local).
    const m = this.moving;
    const lq = c.localOrientation;
    const lx = b.localCenter[row * 3]! - c.localPosition[cRow * 3]!;
    const ly = b.localCenter[row * 3 + 1]! - c.localPosition[cRow * 3 + 1]!;
    const lz = b.localCenter[row * 3 + 2]! - c.localPosition[cRow * 3 + 2]!;
    rotateConjugate(lq, cRow * 4, lx, ly, lz, m.localCenter);
    for (let i = 0; i < 3; i++) {
      m.c0[i] = this.startPosition[row * 3 + i]!;
      m.c1[i] = b.position[row * 3 + i]!;
    }
    // Swept bounds: the collider AABB still holds the start pose (it is
    // refreshed before the broad phase); add the end pose. A rotating shape
    // passes outside both, so add every pose's bounding sphere about the
    // centre of mass, whose path is the segment c0–c1.
    const box = this.box;
    box.set(c.aabb.subarray(cRow * 6, cRow * 6 + 6));
    colliders.updatePose(cRow, b);
    const reach = isRotating ? Math.sqrt(lx * lx + ly * ly + lz * lz) + shape.boundingRadius : 0;
    for (let i = 0; i < 3; i++) {
      box[i] = Math.min(box[i]!, c.aabb[cRow * 6 + i]!);
      box[3 + i] = Math.max(box[3 + i]!, c.aabb[cRow * 6 + 3 + i]!);
      if (isRotating) {
        box[i] = Math.min(box[i]!, Math.min(m.c0[i]!, m.c1[i]!) - reach);
        box[3 + i] = Math.max(box[3 + i]!, Math.max(m.c0[i]!, m.c1[i]!) + reach);
      }
    }
    multiply(this.startOrientation, row * 4, lq, cRow * 4, m.q0);
    multiply(b.orientation, row * 4, lq, cRow * 4, m.q1);
    let fraction = 1;
    const types = b.type;
    broadPhase.query(box, 0, (user) => {
      const other = colliders.rowOf(user as Entity);
      if (other < 0 || other === cRow) return true;
      const otherBody = c.bodyRow[other]!;
      if (otherBody === row || types[otherBody] !== BODY_STATIC) return true;
      if (!canCollide(cRow, other)) return true;
      const f = this.fixed;
      f.c0.set(c.position.subarray(other * 3, other * 3 + 3));
      f.c1.set(f.c0);
      f.q0.set(c.orientation.subarray(other * 4, other * 4 + 4));
      f.q1.set(f.q0);
      const otherProxy = colliders.shape(other).proxy;
      const t = this.impactTime(shape.proxy, this.minExtent(shape), otherProxy, settings);
      if (t < fraction) fraction = t;
      return true;
    });
    return fraction;
  }

  /**
   * Time of impact in (0, 1), or 1. A hit at t = 0 (already touching) falls
   * back to a sphere of a quarter of the smallest extent around the centre
   * of mass.
   */
  private impactTime(
    proxy: ConvexProxy3,
    extent: number,
    other: ConvexProxy3,
    settings: ContinuousSettings,
  ): number {
    const out = this.output;
    timeOfImpact3(
      proxy,
      this.moving,
      other,
      this.fixed,
      settings.target,
      0.25 * settings.target,
      out,
    );
    if (out.state === TOI_HIT && out.t > 0) return out.t;
    if (out.state === TOI_SEPARATED) return 1;
    // No convergence: the last time reached is still safe.
    if (out.state === TOI_FAILED) return out.t > 0 ? out.t : 1;
    // Touching or overlapping at the start: sweep a core sphere instead.
    const core = this.core;
    core.points.set(this.moving.localCenter);
    core.radius = 0.25 * extent;
    timeOfImpact3(
      core,
      this.moving,
      other,
      this.fixed,
      settings.target,
      0.25 * settings.target,
      out,
    );
    return out.state === TOI_HIT && out.t > 0 ? out.t : 1;
  }

  /** Puts body `row` at fraction t of its step: centre lerped, rotation slerped. */
  private moveBack(bodies: RigidBodyStore3, row: number, t: number): void {
    const b = bodies.columns;
    for (let i = 0; i < 3; i++) {
      const start = this.startPosition[row * 3 + i]!;
      b.position[row * 3 + i] = start + t * (b.position[row * 3 + i]! - start);
    }
    slerpInto(this.startOrientation, b.orientation, row, t);
    bodies.updateWorldInertia(row);
  }

  private minExtent(shape: Shape3): number {
    let extent = this.extents.get(shape);
    if (extent === undefined) {
      const hull = (shape as Shape3 & { hull?: ConvexHull3 }).hull;
      extent = hull === undefined ? proxyMinExtent(shape.proxy) : hullInscribedRadius(hull);
      this.extents.set(shape, extent);
    }
    return extent;
  }
}

/** Smallest extent of a proxy: its radius plus half its thinnest local width. */
function proxyMinExtent(proxy: ConvexProxy3): number {
  const p = proxy.points;
  let width = Infinity;
  for (let axis = 0; axis < 3; axis++) {
    let lo = Infinity;
    let hi = -Infinity;
    for (let i = 0; i < proxy.count; i++) {
      lo = Math.min(lo, p[i * 3 + axis]!);
      hi = Math.max(hi, p[i * 3 + axis]!);
    }
    width = Math.min(width, hi - lo);
  }
  return proxy.radius + 0.5 * width;
}

/** Distance from the centroid to the nearest face plane. */
function hullInscribedRadius(hull: ConvexHull3): number {
  const c = hull.centroid;
  const p = hull.planes;
  let min = Infinity;
  for (let f = 0; f < hull.faceCount; f++) {
    min = Math.min(
      min,
      p[f * 4 + 3]! - (p[f * 4]! * c[0]! + p[f * 4 + 1]! * c[1]! + p[f * 4 + 2]! * c[2]!),
    );
  }
  return min;
}

/** Rotation angle between orientation rows of two packed quaternion columns. */
function rotationAngle(a: Float64Array, b: Float64Array, row: number): number {
  const o = row * 4;
  const d = Math.abs(
    a[o]! * b[o]! + a[o + 1]! * b[o + 1]! + a[o + 2]! * b[o + 2]! + a[o + 3]! * b[o + 3]!,
  );
  return 2 * StrictMath.acos(Math.min(1, d));
}

/** out = q_a·q_b for quaternions at a[ia..] and b[ib..]. */
function multiply(
  a: Float64Array,
  ia: number,
  b: Float64Array,
  ib: number,
  out: Float64Array,
): void {
  const ax = a[ia]!;
  const ay = a[ia + 1]!;
  const az = a[ia + 2]!;
  const aw = a[ia + 3]!;
  const bx = b[ib]!;
  const by = b[ib + 1]!;
  const bz = b[ib + 2]!;
  const bw = b[ib + 3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out = R(q)ᵀ·(x, y, z) for the quaternion at q[o..]. */
function rotateConjugate(
  q: Float64Array,
  o: number,
  x: number,
  y: number,
  z: number,
  out: Float64Array,
): void {
  const qx = -q[o]!;
  const qy = -q[o + 1]!;
  const qz = -q[o + 2]!;
  const qw = q[o + 3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[0] = x + qw * tx + qy * tz - qz * ty;
  out[1] = y + qw * ty + qz * tx - qx * tz;
  out[2] = z + qw * tz + qx * ty - qy * tx;
}

/** orientation[row] ← slerp(start[row], orientation[row], t), shorter arc. */
function slerpInto(start: Float64Array, orientation: Float64Array, row: number, t: number): void {
  const o = row * 4;
  let x = orientation[o]!;
  let y = orientation[o + 1]!;
  let z = orientation[o + 2]!;
  let w = orientation[o + 3]!;
  let cosine = start[o]! * x + start[o + 1]! * y + start[o + 2]! * z + start[o + 3]! * w;
  if (cosine < 0) {
    x = -x;
    y = -y;
    z = -z;
    w = -w;
    cosine = -cosine;
  }
  let s0 = 1 - t;
  let s1 = t;
  if (cosine < 0.9999999) {
    const angle = StrictMath.acos(cosine);
    const sine = StrictMath.sin(angle);
    s0 = StrictMath.sin((1 - t) * angle) / sine;
    s1 = StrictMath.sin(t * angle) / sine;
  }
  const rx = s0 * start[o]! + s1 * x;
  const ry = s0 * start[o + 1]! + s1 * y;
  const rz = s0 * start[o + 2]! + s1 * z;
  const rw = s0 * start[o + 3]! + s1 * w;
  const inverseLength = 1 / StrictMath.hypot(rx, ry, rz, rw);
  orientation[o] = rx * inverseLength;
  orientation[o + 1] = ry * inverseLength;
  orientation[o + 2] = rz * inverseLength;
  orientation[o + 3] = rw * inverseLength;
}
