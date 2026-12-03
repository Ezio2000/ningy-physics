import { ValidationError } from "@ningy/physics-core";
import { BODY_STATIC } from "@ningy/physics-dynamics";
import type { SystemContext } from "@ningy/physics-ecs";
import { type PhysicsWorld3D, STAGE, worldSchema } from "@ningy/physics-world";
import { ParticleStore, type ParticleColumns } from "./particle-store.js";
import { DistanceConstraints } from "./constraints/distance-constraints.js";
import { VolumeConstraints } from "./constraints/volume-constraints.js";
import { Attachments } from "./constraints/attachments.js";
import { SpatialHash3 } from "./collision/spatial-hash.js";
import { type SurfaceDistance, pointShapeDistance } from "./collision/shape-distance.js";

/** A set of particle constraints solved once per sub-step (Strategy). */
export interface ParticleConstraintSet {
  solve(particles: ParticleColumns, h: number): void;
}

export interface ParticleSystemOptions {
  /** Pipeline stage name when attached to a world (unique per world). Default "particles". */
  readonly name?: string;
  /** Sub-steps per step, each with one constraint iteration. Default 10. */
  readonly substeps?: number;
  /** Gravity (m/s²); default: the world's gravity when attached, else (0, −9.81, 0). */
  readonly gravity?: readonly [number, number, number];
  /** Velocity damping per second. Default 0. */
  readonly damping?: number;
  /** Particles of different phases (or phase 0) keep apart. Default true. */
  readonly particleCollision?: boolean;
  /** Particles collide with world colliders. Default true. */
  readonly colliderCollision?: boolean;
}

const SURFACE: SurfaceDistance = { distance: 0, nx: 0, ny: 0, nz: 0 };
const BOX = new Float64Array(6);

/**
 * XPBD particle system (Macklin et al., "Small Steps in Physics
 * Simulation"): each step is split into `substeps` sub-steps of one
 * constraint iteration each; per sub-step particles are predicted under
 * gravity, constraint sets project positions with compliance α/h², then
 * particle–particle and particle–collider contacts are projected, and
 * velocities are derived as (x − x_previous)/h. Small sub-steps make the
 * compliance physically meaningful (a spring of stiffness 1/α) without
 * iteration-count dependence.
 *
 * Attached to a world, the system runs as the stage `name` after
 * continuous collision, using the world's gravity and colliders. Colliders
 * act as infinitely heavy (one-way coupling); attachments with `twoWay`
 * pass their reactions to rigid bodies.
 */
export class ParticleSystem3 {
  readonly particles = new ParticleStore();
  readonly distances = new DistanceConstraints();
  readonly volumes = new VolumeConstraints();
  readonly attachments = new Attachments();
  readonly substeps: number;
  readonly damping: number;
  readonly particleCollision: boolean;
  readonly colliderCollision: boolean;
  private readonly extraSets: ParticleConstraintSet[] = [];
  private readonly name: string;
  private readonly fixedGravity: readonly [number, number, number] | undefined;
  private world: PhysicsWorld3D | undefined;
  private readonly hash = new SpatialHash3();
  private pairs = new Int32Array(1024);
  private pairCount = 0;
  private candidates: number[] = [];

  constructor(options: ParticleSystemOptions = {}) {
    this.name = options.name ?? "particles";
    this.substeps = options.substeps ?? 10;
    if (!Number.isInteger(this.substeps) || this.substeps < 1) {
      throw new ValidationError("substeps", "expected a positive integer");
    }
    this.damping = options.damping ?? 0;
    if (!(this.damping >= 0))
      throw new ValidationError("damping", "expected a non-negative number");
    this.fixedGravity = options.gravity;
    this.particleCollision = options.particleCollision ?? true;
    this.colliderCollision = options.colliderCollision ?? true;
  }

  /** Adds a custom constraint set solved after the built-in ones each sub-step. */
  addConstraintSet(set: ParticleConstraintSet): void {
    this.extraSets.push(set);
  }

  /** Runs as a stage of `world` (after continuous collision) until {@link detach}. */
  attach(world: PhysicsWorld3D): this {
    this.world = world;
    world.pipeline.add({
      name: this.name,
      after: [STAGE.continuous],
      before: [STAGE.sleep],
      run: (context: SystemContext) => this.step(context.deltaTime),
    });
    return this;
  }

  detach(): void {
    if (this.world === undefined) return;
    this.world.pipeline.remove(this.name);
    this.world = undefined;
  }

  /** Advances the particles by `dt` seconds. */
  step(dt: number): void {
    const n = this.particles.size;
    if (n === 0 || !(dt > 0)) return;
    const p = this.particles.columns;
    const g = this.gravity();
    const h = dt / this.substeps;
    const margin = this.motionMargin(p, n, dt, g);
    if (this.particleCollision) this.findPairs(p, n, margin);
    this.findColliders(p, n, margin);
    const x = p.position;
    const previous = p.previous;
    const v = p.velocity;
    const w = p.inverseMass;
    const keep = Math.max(0, 1 - this.damping * h);
    for (let s = 0; s < this.substeps; s++) {
      for (let i = 0; i < n; i++) {
        const o = i * 3;
        previous[o] = x[o]!;
        previous[o + 1] = x[o + 1]!;
        previous[o + 2] = x[o + 2]!;
        if (w[i] === 0) continue;
        v[o] = v[o]! + g[0] * h;
        v[o + 1] = v[o + 1]! + g[1] * h;
        v[o + 2] = v[o + 2]! + g[2] * h;
        x[o] = x[o]! + v[o]! * h;
        x[o + 1] = x[o + 1]! + v[o + 1]! * h;
        x[o + 2] = x[o + 2]! + v[o + 2]! * h;
      }
      this.distances.solve(p, h);
      this.volumes.solve(p, h);
      this.attachments.solve(p, h, this.world);
      for (const set of this.extraSets) set.solve(p, h);
      if (this.particleCollision) this.solvePairs(p);
      if (this.candidates.length > 0) this.solveColliders(p, n, h);
      const inverseH = 1 / h;
      for (let i = 0; i < n; i++) {
        const o = i * 3;
        if (w[i] === 0) {
          v[o] = v[o + 1] = v[o + 2] = 0;
          continue;
        }
        v[o] = (x[o]! - previous[o]!) * inverseH * keep;
        v[o + 1] = (x[o + 1]! - previous[o + 1]!) * inverseH * keep;
        v[o + 2] = (x[o + 2]! - previous[o + 2]!) * inverseH * keep;
      }
    }
    this.attachments.applyReactions(this.world);
  }

  /** Kinetic energy Σ ½mv² of the free particles. */
  kineticEnergy(): number {
    const p = this.particles.columns;
    let energy = 0;
    for (let i = 0; i < this.particles.size; i++) {
      const w = p.inverseMass[i]!;
      if (w === 0) continue;
      const o = i * 3;
      energy +=
        (0.5 * (p.velocity[o]! ** 2 + p.velocity[o + 1]! ** 2 + p.velocity[o + 2]! ** 2)) / w;
    }
    return energy;
  }

  private gravity(): readonly [number, number, number] {
    if (this.fixedGravity !== undefined) return this.fixedGravity;
    if (this.world !== undefined) {
      const g = this.world.configuration.resolve(worldSchema).gravity;
      return [g[0]!, g[1]!, g[2]!];
    }
    return [0, -9.81, 0];
  }

  /** Upper bound of the distance a particle travels this step, plus the largest radius. */
  private motionMargin(p: ParticleColumns, n: number, dt: number, g: readonly number[]): number {
    let speed = 0;
    let radius = 0;
    for (let i = 0; i < n; i++) {
      const o = i * 3;
      speed = Math.max(speed, Math.hypot(p.velocity[o]!, p.velocity[o + 1]!, p.velocity[o + 2]!));
      radius = Math.max(radius, p.radius[i]!);
    }
    return speed * dt + Math.hypot(g[0]!, g[1]!, g[2]!) * dt * dt + radius;
  }

  /** Candidate particle pairs for this step (within their radii plus the margin). */
  private findPairs(p: ParticleColumns, n: number, margin: number): void {
    this.pairCount = 0;
    // A single non-zero phase (one rope or cloth) cannot collide with itself.
    const first = p.phase[0]!;
    let canCollide = first === 0;
    for (let i = 1; i < n && !canCollide; i++) canCollide = p.phase[i] !== first;
    if (!canCollide) return;
    let maxRadius = 0;
    for (let i = 0; i < n; i++) maxRadius = Math.max(maxRadius, p.radius[i]!);
    const reach = 2 * maxRadius + margin;
    this.hash.build(p.position, n, reach);
    const x = p.position;
    for (let i = 0; i < n; i++) {
      const phase = p.phase[i]!;
      const xi = x[i * 3]!;
      const yi = x[i * 3 + 1]!;
      const zi = x[i * 3 + 2]!;
      this.hash.forEachNear(xi, yi, zi, (j) => {
        if (j <= i) return;
        if (phase !== 0 && p.phase[j] === phase) return;
        if (p.inverseMass[i] === 0 && p.inverseMass[j] === 0) return;
        const limit = p.radius[i]! + p.radius[j]! + margin;
        const dx = x[j * 3]! - xi;
        const dy = x[j * 3 + 1]! - yi;
        const dz = x[j * 3 + 2]! - zi;
        if (dx * dx + dy * dy + dz * dz > limit * limit) return;
        if (this.pairCount * 2 + 2 > this.pairs.length) {
          const grown = new Int32Array(this.pairs.length * 2);
          grown.set(this.pairs);
          this.pairs = grown;
        }
        this.pairs[this.pairCount * 2] = i;
        this.pairs[this.pairCount * 2 + 1] = j;
        this.pairCount++;
      });
    }
  }

  /** Keeps particle pairs at least the sum of their radii apart. */
  private solvePairs(p: ParticleColumns): void {
    const x = p.position;
    const w = p.inverseMass;
    for (let k = 0; k < this.pairCount; k++) {
      const i = this.pairs[k * 2]!;
      const j = this.pairs[k * 2 + 1]!;
      const dx = x[i * 3]! - x[j * 3]!;
      const dy = x[i * 3 + 1]! - x[j * 3 + 1]!;
      const dz = x[i * 3 + 2]! - x[j * 3 + 2]!;
      const distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
      const target = p.radius[i]! + p.radius[j]!;
      if (distance >= target || distance < 1e-12) continue;
      const wSum = w[i]! + w[j]!;
      const s = (target - distance) / (wSum * distance);
      x[i * 3] = x[i * 3]! + w[i]! * s * dx;
      x[i * 3 + 1] = x[i * 3 + 1]! + w[i]! * s * dy;
      x[i * 3 + 2] = x[i * 3 + 2]! + w[i]! * s * dz;
      x[j * 3] = x[j * 3]! - w[j]! * s * dx;
      x[j * 3 + 1] = x[j * 3 + 1]! - w[j]! * s * dy;
      x[j * 3 + 2] = x[j * 3 + 2]! - w[j]! * s * dz;
    }
  }

  /** World colliders near the particles this step, with their poses refreshed. */
  private findColliders(p: ParticleColumns, n: number, margin: number): void {
    this.candidates.length = 0;
    const world = this.world;
    if (world === undefined || !this.colliderCollision) return;
    BOX.set([Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity]);
    for (let i = 0; i < n; i++) {
      for (let axis = 0; axis < 3; axis++) {
        const value = p.position[i * 3 + axis]!;
        if (value - margin < BOX[axis]!) BOX[axis] = value - margin;
        if (value + margin > BOX[3 + axis]!) BOX[3 + axis] = value + margin;
      }
    }
    const colliders = world.colliders;
    world.queryAabb(
      { x: BOX[0]!, y: BOX[1]!, z: BOX[2]! },
      { x: BOX[3]!, y: BOX[4]!, z: BOX[5]! },
      (collider) => {
        const row = colliders.rowOf(collider);
        if (colliders.isSensor(row)) return true;
        colliders.updatePose(row, world.bodies.columns);
        this.candidates.push(row);
        return true;
      },
    );
  }

  /**
   * Pushes particles out of colliders and applies position-based friction
   * (Macklin et al. 2014): the tangential displacement relative to the
   * collider surface is removed when below μ·penetration, else reduced by
   * μ·penetration.
   */
  private solveColliders(p: ParticleColumns, n: number, h: number): void {
    const world = this.world!;
    const colliders = world.colliders;
    const c = colliders.columns;
    const b = world.bodies.columns;
    const x = p.position;
    const previous = p.previous;
    for (const row of this.candidates) {
      const shape = colliders.shape(row);
      const box = row * 6;
      const friction = c.friction[row]!;
      const body = c.bodyRow[row]!;
      for (let i = 0; i < n; i++) {
        if (p.inverseMass[i] === 0) continue;
        const o = i * 3;
        const r = p.radius[i]!;
        if (
          x[o]! + r < c.aabb[box]! ||
          x[o]! - r > c.aabb[box + 3]! ||
          x[o + 1]! + r < c.aabb[box + 1]! ||
          x[o + 1]! - r > c.aabb[box + 4]! ||
          x[o + 2]! + r < c.aabb[box + 2]! ||
          x[o + 2]! - r > c.aabb[box + 5]!
        ) {
          continue;
        }
        pointShapeDistance(
          shape,
          c.position,
          row * 3,
          c.orientation,
          row * 4,
          x[o]!,
          x[o + 1]!,
          x[o + 2]!,
          SURFACE,
        );
        const depth = r - SURFACE.distance;
        if (depth <= 0) continue;
        const nx = SURFACE.nx;
        const ny = SURFACE.ny;
        const nz = SURFACE.nz;
        x[o] = x[o]! + nx * depth;
        x[o + 1] = x[o + 1]! + ny * depth;
        x[o + 2] = x[o + 2]! + nz * depth;
        // Displacement relative to the collider surface over the sub-step.
        let dx = x[o]! - previous[o]!;
        let dy = x[o + 1]! - previous[o + 1]!;
        let dz = x[o + 2]! - previous[o + 2]!;
        if (b.type[body] !== BODY_STATIC) {
          // Surface velocity v + ω × (p − c) of a moving collider.
          const rx = x[o]! - b.position[body * 3]!;
          const ry = x[o + 1]! - b.position[body * 3 + 1]!;
          const rz = x[o + 2]! - b.position[body * 3 + 2]!;
          const wx = b.angularVelocity[body * 3]!;
          const wy = b.angularVelocity[body * 3 + 1]!;
          const wz = b.angularVelocity[body * 3 + 2]!;
          dx -= (b.linearVelocity[body * 3]! + wy * rz - wz * ry) * h;
          dy -= (b.linearVelocity[body * 3 + 1]! + wz * rx - wx * rz) * h;
          dz -= (b.linearVelocity[body * 3 + 2]! + wx * ry - wy * rx) * h;
        }
        const along = dx * nx + dy * ny + dz * nz;
        const tx = dx - along * nx;
        const ty = dy - along * ny;
        const tz = dz - along * nz;
        const tangential = Math.sqrt(tx * tx + ty * ty + tz * tz);
        if (tangential < 1e-12) continue;
        const scale = tangential < friction * depth ? 1 : (friction * depth) / tangential;
        x[o] = x[o]! - tx * scale;
        x[o + 1] = x[o + 1]! - ty * scale;
        x[o + 2] = x[o + 2]! - tz * scale;
      }
    }
  }
}
