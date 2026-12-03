import { ValidationError } from "@ningy/physics-core";
import type { BodyId } from "@ningy/physics-dynamics";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import type { PhysicsWorld3D } from "@ningy/physics-world";
import type { ParticleColumns } from "../particle-store.js";

interface Attachment {
  readonly particle: number;
  /** World point (body undefined) or body-origin-frame point. */
  readonly point: [number, number, number];
  readonly body: BodyId | undefined;
  readonly compliance: number;
  /** Two-way: the body receives the reaction impulse. */
  readonly isTwoWay: boolean;
}

const TARGET = new Float64Array(3);

/** Plain copy of one attachment (see {@link Attachments.saveState}). */
export interface AttachmentState {
  readonly particle: number;
  readonly point: readonly [number, number, number];
  /** Body handle, or `null` for a world point. */
  readonly body: number | null;
  readonly compliance: number;
  readonly isTwoWay: boolean;
}

/**
 * Pins particles to world points or to points on rigid bodies (XPBD point
 * constraint with compliance). Body targets follow the body pose each
 * sub-step; with `twoWay` the opposite of the impulse the particle receives
 * is applied to the body after the particle step (explicit coupling, one
 * step behind), so a rope can hold a dynamic body.
 */
export class Attachments {
  private readonly list: Attachment[] = [];
  /** Reaction impulse per attachment accumulated over the sub-steps. */
  private impulses = new Float64Array(0);

  get size(): number {
    return this.list.length;
  }

  attachToPoint(
    particle: number,
    point: readonly [number, number, number],
    compliance = 0,
  ): number {
    return this.push(particle, [point[0], point[1], point[2]], undefined, compliance, false);
  }

  /**
   * Attaches a particle to `body` at the particle's current position (or at
   * `localPoint` in the body origin frame).
   */
  attachToBody(
    world: PhysicsWorld3D,
    particle: number,
    body: BodyId,
    particles: ParticleColumns,
    options: {
      readonly compliance?: number;
      readonly twoWay?: boolean;
      readonly localPoint?: readonly [number, number, number];
    } = {},
  ): number {
    if (!world.hasBody(body)) throw new RangeError("Unknown body");
    let local: [number, number, number];
    if (options.localPoint) {
      local = [options.localPoint[0], options.localPoint[1], options.localPoint[2]];
    } else {
      // Particle position in the body origin frame: Rᵀ(p − origin).
      const origin = world.getPosition(body);
      const q = world.getOrientation(body).conjugate();
      const p = particles.position;
      const v = origin
        .set(
          p[particle * 3]! - origin.x,
          p[particle * 3 + 1]! - origin.y,
          p[particle * 3 + 2]! - origin.z,
        )
        .applyQuaternion(q);
      local = [v.x, v.y, v.z];
    }
    return this.push(particle, local, body, options.compliance ?? 0, options.twoWay === true);
  }

  /**
   * Writes, for every particle attached to a body of `world`, that body's
   * row into `rows` (other entries untouched). Such particles skip contacts
   * with the body they hang from, which would fight the attachment.
   */
  markBodyRows(world: PhysicsWorld3D, rows: Int32Array): void {
    for (const a of this.list) {
      if (a.body !== undefined && world.hasBody(a.body))
        rows[a.particle] = world.bodies.rowOf(a.body);
    }
  }

  /** Copies the attachments (memento); reaction impulses are empty between steps. */
  saveState(): AttachmentState[] {
    return this.list.map((a) => ({
      particle: a.particle,
      point: [a.point[0], a.point[1], a.point[2]],
      body: a.body ?? null,
      compliance: a.compliance,
      isTwoWay: a.isTwoWay,
    }));
  }

  /** Replaces the attachments; particle indices must be below `particleCount`. */
  loadState(state: readonly AttachmentState[], particleCount: number): void {
    const list: Attachment[] = [];
    for (const a of state) {
      const isValid =
        Number.isInteger(a.particle) &&
        a.particle >= 0 &&
        a.particle < particleCount &&
        Array.isArray(a.point) &&
        a.point.length === 3 &&
        a.point.every((v) => Number.isFinite(v)) &&
        (a.body === null || Number.isInteger(a.body)) &&
        a.compliance >= 0 &&
        typeof a.isTwoWay === "boolean";
      if (!isValid) throw new ValidationError("attachments", "malformed attachment");
      list.push({
        particle: a.particle,
        point: [a.point[0], a.point[1], a.point[2]],
        body: a.body === null ? undefined : (a.body as BodyId),
        compliance: a.compliance,
        isTwoWay: a.isTwoWay,
      });
    }
    this.list.length = 0;
    for (const item of list) this.list.push(item);
    this.impulses.fill(0);
  }

  /** One XPBD sweep; `world` resolves body targets. */
  solve(particles: ParticleColumns, h: number, world: PhysicsWorld3D | undefined): void {
    const x = particles.position;
    const w = particles.inverseMass;
    const inverseH2 = 1 / (h * h);
    if (this.impulses.length < this.list.length * 3)
      this.impulses = new Float64Array(this.list.length * 3);
    for (let k = 0; k < this.list.length; k++) {
      const a = this.list[k]!;
      if (!this.target(a, world)) continue;
      const i = a.particle;
      const wi = w[i]!;
      if (wi === 0) continue;
      const scale = wi / (wi + a.compliance * inverseH2);
      for (let axis = 0; axis < 3; axis++) {
        const delta = -(x[i * 3 + axis]! - TARGET[axis]!) * scale;
        x[i * 3 + axis] = x[i * 3 + axis]! + delta;
        // Impulse the particle received: m·Δx/h; the body gets the opposite.
        if (a.isTwoWay)
          this.impulses[k * 3 + axis] = this.impulses[k * 3 + axis]! - delta / (wi * h);
      }
    }
  }

  /**
   * Applies and clears the reaction impulses accumulated over the step's
   * sub-steps (their sum is the total impulse the particles received).
   */
  applyReactions(world: PhysicsWorld3D | undefined): void {
    if (world === undefined) return;
    for (let k = 0; k < this.list.length; k++) {
      const a = this.list[k]!;
      const jx = this.impulses[k * 3]!;
      const jy = this.impulses[k * 3 + 1]!;
      const jz = this.impulses[k * 3 + 2]!;
      this.impulses[k * 3] = 0;
      this.impulses[k * 3 + 1] = 0;
      this.impulses[k * 3 + 2] = 0;
      if (!a.isTwoWay || a.body === undefined || !this.target(a, world)) continue;
      if (jx === 0 && jy === 0 && jz === 0) continue;
      world.applyImpulse(a.body, [jx, jy, jz], [TARGET[0]!, TARGET[1]!, TARGET[2]!]);
    }
  }

  private target(a: Attachment, world: PhysicsWorld3D | undefined): boolean {
    if (a.body === undefined) {
      TARGET[0] = a.point[0];
      TARGET[1] = a.point[1];
      TARGET[2] = a.point[2];
      return true;
    }
    if (world === undefined || !world.hasBody(a.body)) return false;
    const origin = world.getPosition(a.body, ORIGIN);
    const v = LOCAL.set(a.point[0], a.point[1], a.point[2]).applyQuaternion(
      world.getOrientation(a.body, ROTATION),
    );
    TARGET[0] = origin.x + v.x;
    TARGET[1] = origin.y + v.y;
    TARGET[2] = origin.z + v.z;
    return true;
  }

  private push(
    particle: number,
    point: [number, number, number],
    body: BodyId | undefined,
    compliance: number,
    isTwoWay: boolean,
  ): number {
    if (!(compliance >= 0))
      throw new ValidationError("compliance", "expected a non-negative number");
    this.list.push({ particle, point, body, compliance, isTwoWay });
    return this.list.length - 1;
  }
}

const ORIGIN = new Vector3();
const LOCAL = new Vector3();
const ROTATION = new Quaternion();
