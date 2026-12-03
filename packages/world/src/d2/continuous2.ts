import { StrictMath } from "@ningy/physics-core";
import type { Entity } from "@ningy/physics-core";
import type { ColliderStore2, Shape2, TreeBroadPhase } from "@ningy/physics-collision";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_STATIC,
  type RigidBodyStore2,
} from "@ningy/physics-dynamics";
import {
  type ConvexProxy2,
  TOI_FAILED,
  TOI_HIT,
  TOI_SEPARATED,
  TimeOfImpactOutput,
  timeOfImpact2,
} from "@ningy/physics-geometry";
import type { ContinuousSettings } from "../shared/continuous-settings.js";

/**
 * Continuous collision for 2D worlds; the same rules as the 3D
 * `ContinuousSolver3` with planar sweeps (linear centre motion and linear
 * angle).
 */
export class ContinuousSolver2 {
  private startPosition = new Float64Array(0);
  private startRotation = new Float64Array(0);
  private readonly extents = new WeakMap<Shape2, number>();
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
    localCenter: new Float64Array(2),
    c0: new Float64Array(2),
    c1: new Float64Array(2),
    a0: 0,
    a1: 0,
  };
  private readonly fixed = {
    localCenter: new Float64Array(2),
    c0: new Float64Array(2),
    c1: new Float64Array(2),
    a0: 0,
    a1: 0,
  };
  private readonly core: { points: Float64Array; count: number; radius: number } = {
    points: new Float64Array(2),
    count: 1,
    radius: 0,
  };

  saveStartPoses(bodies: RigidBodyStore2): void {
    const n = bodies.size;
    if (this.startPosition.length < n * 2) {
      this.startPosition = new Float64Array(Math.max(n, 64) * 4);
      this.startRotation = new Float64Array(Math.max(n, 64) * 4);
    }
    this.startPosition.set(bodies.columns.position.subarray(0, n * 2));
    this.startRotation.set(bodies.columns.rotation.subarray(0, n * 2));
  }

  /** Runs the continuous pass; returns the number of bodies moved back. */
  solve(
    bodies: RigidBodyStore2,
    colliders: ColliderStore2,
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
      const dx = b.position[row * 2]! - this.startPosition[row * 2]!;
      const dy = b.position[row * 2 + 1]! - this.startPosition[row * 2 + 1]!;
      const turn = Math.abs(this.angleChange(b.rotation, row));
      const reach = this.maxExtents[row]!;
      if (StrictMath.hypot(dx, dy) + turn * reach <= settings.threshold * minExtent) continue;
      const list = bodyColliders.get(bodies.entityAt(row))!;
      let fraction = 1;
      for (const collider of list) {
        const cRow = colliders.rowOf(collider);
        if (colliders.isSensor(cRow)) continue;
        fraction = Math.min(
          fraction,
          this.sweepCollider(bodies, row, colliders, cRow, broadPhase, canCollide, settings),
        );
      }
      if (fraction < 1) {
        this.moveBack(bodies, row, fraction);
        moved++;
      }
    }
    return moved;
  }

  /** Signed rotation of body `row` over the step, in (−π, π]. */
  private angleChange(rotation: Float64Array, row: number): number {
    const c0 = this.startRotation[row * 2]!;
    const s0 = this.startRotation[row * 2 + 1]!;
    const c1 = rotation[row * 2]!;
    const s1 = rotation[row * 2 + 1]!;
    return StrictMath.atan2(c0 * s1 - s0 * c1, c0 * c1 + s0 * s1);
  }

  /** Recomputes the per-body extents when bodies, colliders or mass properties changed. */
  private refreshExtents(
    bodies: RigidBodyStore2,
    colliders: ColliderStore2,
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
        for (let i = 0; i < 2; i++) {
          offset += StrictMath.powInt(
            c.localPosition[cRow * 2 + i]! - b.localCenter[row * 2 + i]!,
            2,
          );
        }
        maxExtent = Math.max(maxExtent, Math.sqrt(offset) + shape.boundingRadius);
      }
      this.minExtents[row] = minExtent;
      this.maxExtents[row] = maxExtent;
    }
  }

  private sweepCollider(
    bodies: RigidBodyStore2,
    row: number,
    colliders: ColliderStore2,
    cRow: number,
    broadPhase: TreeBroadPhase,
    canCollide: (colliderRow: number, otherRow: number) => boolean,
    settings: ContinuousSettings,
  ): number {
    const b = bodies.columns;
    const c = colliders.columns;
    const shape = colliders.shape(cRow);
    const m = this.moving;
    // Centre of mass in the shape frame: R_localᵀ(center − p_local).
    const lc = c.localRotation[cRow * 2]!;
    const ls = c.localRotation[cRow * 2 + 1]!;
    const lx = b.localCenter[row * 2]! - c.localPosition[cRow * 2]!;
    const ly = b.localCenter[row * 2 + 1]! - c.localPosition[cRow * 2 + 1]!;
    m.localCenter[0] = lc * lx + ls * ly;
    m.localCenter[1] = -ls * lx + lc * ly;
    m.c0[0] = this.startPosition[row * 2]!;
    m.c0[1] = this.startPosition[row * 2 + 1]!;
    m.c1[0] = b.position[row * 2]!;
    m.c1[1] = b.position[row * 2 + 1]!;
    const localAngle = StrictMath.atan2(ls, lc);
    m.a0 =
      StrictMath.atan2(this.startRotation[row * 2 + 1]!, this.startRotation[row * 2]!) + localAngle;
    m.a1 = m.a0 + this.angleChange(b.rotation, row);
    // Swept bounds: the collider AABB still holds the start pose; add the end
    // pose. A rotating shape passes outside both, so add every pose's
    // bounding circle about the centre of mass, whose path is the segment c0–c1.
    const box = this.box;
    box.set(c.aabb.subarray(cRow * 6, cRow * 6 + 6));
    colliders.updatePose(cRow, b);
    const isRotating = m.a1 !== m.a0;
    const reach = isRotating ? Math.sqrt(lx * lx + ly * ly) + shape.boundingRadius : 0;
    for (let i = 0; i < 2; i++) {
      box[i] = Math.min(box[i]!, c.aabb[cRow * 6 + i]!);
      box[3 + i] = Math.max(box[3 + i]!, c.aabb[cRow * 6 + 3 + i]!);
      if (isRotating) {
        box[i] = Math.min(box[i]!, Math.min(m.c0[i]!, m.c1[i]!) - reach);
        box[3 + i] = Math.max(box[3 + i]!, Math.max(m.c0[i]!, m.c1[i]!) + reach);
      }
    }
    let fraction = 1;
    const types = b.type;
    broadPhase.query(box, 0, (user) => {
      const other = colliders.rowOf(user as Entity);
      if (other < 0 || other === cRow) return true;
      const otherBody = c.bodyRow[other]!;
      if (otherBody === row || types[otherBody] !== BODY_STATIC) return true;
      if (!canCollide(cRow, other)) return true;
      const f = this.fixed;
      f.c0[0] = c.position[other * 2]!;
      f.c0[1] = c.position[other * 2 + 1]!;
      f.c1.set(f.c0);
      f.a0 = StrictMath.atan2(c.rotation[other * 2 + 1]!, c.rotation[other * 2]!);
      f.a1 = f.a0;
      const t = this.impactTime(
        shape.proxy,
        this.minExtent(shape),
        colliders.shape(other).proxy,
        settings,
      );
      if (t < fraction) fraction = t;
      return true;
    });
    return fraction;
  }

  private impactTime(
    proxy: ConvexProxy2,
    extent: number,
    other: ConvexProxy2,
    settings: ContinuousSettings,
  ): number {
    const out = this.output;
    timeOfImpact2(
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
    if (out.state === TOI_FAILED) return out.t > 0 ? out.t : 1;
    const core = this.core;
    core.points.set(this.moving.localCenter);
    core.radius = 0.25 * extent;
    timeOfImpact2(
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

  private moveBack(bodies: RigidBodyStore2, row: number, t: number): void {
    const b = bodies.columns;
    const angle =
      StrictMath.atan2(this.startRotation[row * 2 + 1]!, this.startRotation[row * 2]!) +
      t * this.angleChange(b.rotation, row);
    for (let i = 0; i < 2; i++) {
      const start = this.startPosition[row * 2 + i]!;
      b.position[row * 2 + i] = start + t * (b.position[row * 2 + i]! - start);
    }
    b.rotation[row * 2] = StrictMath.cos(angle);
    b.rotation[row * 2 + 1] = StrictMath.sin(angle);
  }

  private minExtent(shape: Shape2): number {
    let extent = this.extents.get(shape);
    if (extent === undefined) {
      extent = proxyMinExtent(shape.proxy);
      this.extents.set(shape, extent);
    }
    return extent;
  }
}

/**
 * Smallest extent of a planar proxy: its radius plus the distance from the
 * vertex centroid to the nearest edge line (0 for points and segments).
 */
function proxyMinExtent(proxy: ConvexProxy2): number {
  const p = proxy.points;
  const n = proxy.count;
  if (n < 3) return proxy.radius;
  let cx = 0;
  let cy = 0;
  for (let i = 0; i < n; i++) {
    cx += p[i * 2]! / n;
    cy += p[i * 2 + 1]! / n;
  }
  let min = Infinity;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const ex = p[j * 2]! - p[i * 2]!;
    const ey = p[j * 2 + 1]! - p[i * 2 + 1]!;
    const length = StrictMath.hypot(ex, ey);
    if (length === 0) continue;
    min = Math.min(min, Math.abs(ex * (cy - p[i * 2 + 1]!) - ey * (cx - p[i * 2]!)) / length);
  }
  return proxy.radius + min;
}
