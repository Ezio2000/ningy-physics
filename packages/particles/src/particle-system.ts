import { type CombineMode, combineMaterialValues, materialSchema } from "@ningy/physics-collision";
import { ContractError, ValidationError, StrictMath } from "@ningy/physics-core";
import type { SoaStoreState } from "@ningy/physics-memory";
import { BODY_DYNAMIC, BODY_STATIC } from "@ningy/physics-dynamics";
import type { SystemContext } from "@ningy/physics-ecs";
import { type PhysicsWorld3D, STAGE, worldSchema } from "@ningy/physics-world";
import { ParticleStore, type ParticleColumns } from "./particle-store.js";
import { DistanceConstraints } from "./constraints/distance-constraints.js";
import { VolumeConstraints } from "./constraints/volume-constraints.js";
import { type AttachmentState, Attachments } from "./constraints/attachments.js";
import { SpatialHash3 } from "./collision/spatial-hash.js";
import { type SurfaceDistance, pointShapeDistance } from "./collision/shape-distance.js";

/**
 * Receives a collider surface near a point (see
 * {@link ParticleSystem3.forEachSurface}): the signed distance (negative
 * inside) and the outward unit normal.
 */
export type SurfaceVisitor = (distance: number, nx: number, ny: number, nz: number) => void;

/** A set of particle constraints solved once per sub-step (Strategy). */
export interface ParticleConstraintSet {
  /** Projects the constraints once in each sub-step of length h. */
  solve(particles: ParticleColumns, h: number): void;
  /** Called after velocities are derived in each sub-step (e.g. viscosity filters). */
  updateVelocities?(particles: ParticleColumns, h: number): void;
  /** Copies the set's simulation state; sets without it cannot be saved. */
  saveState?(): unknown;
  /** Replaces the set's state; `state` may come from untrusted data. */
  loadState?(state: unknown, particles: ParticleColumns, particleCount: number): void;
}

/** Plain copy of a {@link ParticleSystem3} (see `saveState`). */
export interface ParticleSystemState {
  readonly particles: SoaStoreState;
  readonly distances: SoaStoreState;
  readonly volumes: SoaStoreState;
  readonly attachments: readonly AttachmentState[];
  /** State of each added constraint set, in order. */
  readonly sets: readonly unknown[];
  /** Magnitude of the next phase {@link ParticleSystem3.allocatePhase} returns. */
  readonly nextPhase: number;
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
  /**
   * Dynamic bodies receive the reaction of particle contacts (the opposite
   * of the impulse each particle gets), so momentum is exchanged both ways.
   * Default true.
   */
  readonly twoWayCoupling?: boolean;
}

const SURFACE: SurfaceDistance = { distance: 0, nx: 0, ny: 0, nz: 0 };
const BOX = new Float64Array(6);
const POSE_P = new Float64Array(3);
/** Cached sub-step pose per candidate: position (3), orientation (4), centre shift (3), rotation slack (1). */
const POSE_STRIDE = 11;
/** Largest phase magnitude the i32 phase column holds as a negative value. */
const PHASE_LIMIT = 0x80000000;
const ROTATION_Q = new Float64Array(4);
const DELTA = new Float64Array(6);
const PRODUCT = new Float64Array(4);

/** Unit quaternion of the rotation vector (x, y, z) into out. */
function rotationQuaternion(x: number, y: number, z: number, out: Float64Array): void {
  const angle = Math.sqrt(x * x + y * y + z * z);
  if (angle < 1e-12) {
    out[0] = 0.5 * x;
    out[1] = 0.5 * y;
    out[2] = 0.5 * z;
    out[3] = 1;
  } else {
    const s = StrictMath.sin(angle / 2) / angle;
    out[0] = x * s;
    out[1] = y * s;
    out[2] = z * s;
    out[3] = StrictMath.cos(angle / 2);
  }
}

/** target[o..o+3] ← normalize(q · target[o..o+3]). */
function multiplyInto(q: Float64Array, target: Float64Array, o: number): void {
  const ax = q[0]!;
  const ay = q[1]!;
  const az = q[2]!;
  const aw = q[3]!;
  const bx = target[o]!;
  const by = target[o + 1]!;
  const bz = target[o + 2]!;
  const bw = target[o + 3]!;
  PRODUCT[0] = aw * bx + ax * bw + ay * bz - az * by;
  PRODUCT[1] = aw * by - ax * bz + ay * bw + az * bx;
  PRODUCT[2] = aw * bz + ax * by - ay * bx + az * bw;
  PRODUCT[3] = aw * bw - ax * bx - ay * by - az * bz;
  const inverseLength = 1 / StrictMath.hypot(PRODUCT[0], PRODUCT[1], PRODUCT[2], PRODUCT[3]);
  for (let i = 0; i < 4; i++) target[o + i] = PRODUCT[i]! * inverseLength;
}

/** out[0..2] ← R(q)·(x, y, z). */
function rotate(q: Float64Array, x: number, y: number, z: number, out: Float64Array): void {
  const qx = q[0]!;
  const qy = q[1]!;
  const qz = q[2]!;
  const qw = q[3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[0] = x + qw * tx + qy * tz - qz * ty;
  out[1] = y + qw * ty + qz * tx - qx * tz;
  out[2] = z + qw * tz + qx * ty - qy * tx;
}

interface BodyVelocityColumns {
  readonly linearVelocity: Float64Array;
  readonly angularVelocity: Float64Array;
  readonly inverseMass: Float64Array;
  readonly inverseInertiaWorld: Float64Array;
}

/** 1/M + (a × n)·I⁻¹(a × n) of body row `body` at lever arm a. */
function effectiveInverseMass(
  b: BodyVelocityColumns,
  body: number,
  ax: number,
  ay: number,
  az: number,
  nx: number,
  ny: number,
  nz: number,
): number {
  const ux = ay * nz - az * ny;
  const uy = az * nx - ax * nz;
  const uz = ax * ny - ay * nx;
  const s = b.inverseInertiaWorld;
  const k = body * 6;
  return (
    b.inverseMass[body]! +
    (s[k]! * ux + s[k + 3]! * uy + s[k + 4]! * uz) * ux +
    (s[k + 3]! * ux + s[k + 1]! * uy + s[k + 5]! * uz) * uy +
    (s[k + 4]! * ux + s[k + 5]! * uy + s[k + 2]! * uz) * uz
  );
}

/** DELTA ← (Δv, Δω) of body row `body` for impulse J at lever arm a. */
function impulseResponse(
  b: BodyVelocityColumns,
  body: number,
  ax: number,
  ay: number,
  az: number,
  jx: number,
  jy: number,
  jz: number,
): void {
  const m = b.inverseMass[body]!;
  DELTA[0] = m * jx;
  DELTA[1] = m * jy;
  DELTA[2] = m * jz;
  const tx = ay * jz - az * jy;
  const ty = az * jx - ax * jz;
  const tz = ax * jy - ay * jx;
  const s = b.inverseInertiaWorld;
  const k = body * 6;
  DELTA[3] = s[k]! * tx + s[k + 3]! * ty + s[k + 4]! * tz;
  DELTA[4] = s[k + 3]! * tx + s[k + 1]! * ty + s[k + 5]! * tz;
  DELTA[5] = s[k + 4]! * tx + s[k + 5]! * ty + s[k + 2]! * tz;
}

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
 * continuous collision, using the world's gravity and colliders. Moving
 * colliders are placed at their sub-step pose (the rigid step's end pose
 * moved back along the body's velocity), so they sweep through particles
 * at their real speed. With `twoWayCoupling` (default) each contact with a
 * dynamic body is split by effective inverse mass and the body takes the
 * opposite of the particle's impulse m·Δx/h (friction included) on its
 * velocity at once (Gauss–Seidel coupling), so momentum is exchanged
 * exactly; the body's pose is reconciled with its new velocity history at
 * the end of the step. Static and kinematic colliders act as infinitely
 * heavy. Attachments with `twoWay` apply their reactions after the step.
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
  readonly twoWayCoupling: boolean;
  private readonly extraSets: ParticleConstraintSet[] = [];
  /** Magnitude of the next allocated phase; allocated phases are −1, −2, … */
  private nextPhase = 1;
  /**
   * Moving bodies under candidate colliders this step: body row, then the
   * pose offset (translation T, rotation vector θ) of the body's sub-step
   * pose relative to its end-of-step pose. T starts at −v·dt (the start of
   * the step) and advances by the body's current velocity each sub-step.
   */
  private movers = new Float64Array(0);
  private moverCount = 0;
  /** Per candidate: index into `movers`, or −1 for static colliders. */
  private candidateMover: number[] = [];
  /** Per particle: row of the body it is attached to, or −1 (valid while `hasBodyPins`). */
  private pinnedBody = new Int32Array(0);
  private hasBodyPins = false;
  /** Sub-step length of the running step. */
  private subStepTime = 0;
  /** The world's friction combine rule for the running step. */
  private frictionCombine: CombineMode = "geometric-mean";
  /** Sub-step poses of the candidate colliders (see `POSE_STRIDE`). */
  private poses = new Float64Array(0);
  private readonly name: string;
  private readonly fixedGravity: readonly [number, number, number] | undefined;
  private world: PhysicsWorld3D | undefined;
  private readonly hash = new SpatialHash3();
  private pairs = new Int32Array(1024);
  private pairCount = 0;
  private candidates: number[] = [];
  /** Region whose colliders are candidates this step (min xyz, max xyz). */
  private readonly queried = new Float64Array(6);
  /** Largest distance a collider swept during this step's rigid step. */
  private sweep = 0;
  /** Particle positions the pair candidates were gathered at. */
  private pairOrigin = new Float64Array(0);
  /** Motion margin of the pair candidates. */
  private pairMargin = 0;
  /** Whether any pair can collide this step (more than one phase). */
  private hasPairs = false;
  /** Non-sensor colliders in the world this step. */
  private solidCount = 0;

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
    this.twoWayCoupling = options.twoWayCoupling ?? true;
  }

  /** Adds a custom constraint set solved after the built-in ones each sub-step. */
  addConstraintSet(set: ParticleConstraintSet): void {
    this.extraSets.push(set);
  }

  /**
   * Reserves a collision phase no other structure of this system uses (a
   * rope, cloth, soft body or fluid whose particles must not collide with
   * each other). Allocated phases are negative; phases chosen by hand
   * should be positive so they never coincide.
   */
  allocatePhase(): number {
    return -this.nextPhase++;
  }

  /**
   * Copies particles, constraints, attachments and added constraint sets
   * (memento). Between steps nothing else carries over: pairs, collider
   * candidates and coupling offsets are rebuilt each step.
   */
  saveState(): ParticleSystemState {
    const sets = this.extraSets.map((set) => {
      if (set.saveState === undefined) {
        throw new ContractError("A constraint set of this particle system cannot save its state");
      }
      return set.saveState();
    });
    return {
      particles: this.particles.saveState(),
      distances: this.distances.saveState(),
      volumes: this.volumes.saveState(),
      attachments: this.attachments.saveState(),
      sets,
      nextPhase: this.nextPhase,
    };
  }

  /** Replaces the state with `state` from {@link saveState} (it may be untrusted). */
  loadState(state: unknown): void {
    const s = state as ParticleSystemState;
    if (
      typeof state !== "object" ||
      state === null ||
      !Array.isArray(s.attachments) ||
      !Array.isArray(s.sets) ||
      s.sets.length !== this.extraSets.length ||
      !Number.isInteger(s.nextPhase) ||
      s.nextPhase < 1 ||
      s.nextPhase > PHASE_LIMIT
    ) {
      throw new ValidationError("particles", "malformed particle system state");
    }
    this.particles.loadState(s.particles);
    this.nextPhase = s.nextPhase;
    const count = this.particles.size;
    this.distances.loadState(s.distances, count);
    this.volumes.loadState(s.volumes, count);
    this.attachments.loadState(s.attachments, count);
    this.extraSets.forEach((set, i) => {
      if (set.loadState === undefined) {
        throw new ContractError("A constraint set of this particle system cannot load state");
      }
      set.loadState(s.sets[i], this.particles.columns, count);
    });
  }

  /**
   * Runs as a stage of `world` (after continuous collision) until
   * {@link detach}, and joins the world's saved state as the extension
   * "particles:<name>".
   */
  attach(world: PhysicsWorld3D): this {
    world.registerStateExtension(`particles:${this.name}`, this);
    this.world = world;
    world.pipeline.add({
      name: this.name,
      after: [STAGE.continuous],
      // Two-way coupling moves bodies: the bounds refresh must see it.
      before: [STAGE.collisionBounds],
      run: (context: SystemContext) => this.step(context.deltaTime),
    });
    return this;
  }

  detach(): void {
    if (this.world === undefined) return;
    this.world.pipeline.remove(this.name);
    this.world.unregisterStateExtension(`particles:${this.name}`);
    this.world = undefined;
  }

  /** Advances the particles by `dt` seconds. */
  step(dt: number): void {
    const n = this.particles.size;
    if (n === 0 || !(dt > 0)) return;
    const p = this.particles.columns;
    const g = this.gravity();
    const h = dt / this.substeps;
    this.subStepTime = h;
    const margin = this.motionMargin(p, n, dt, g);
    if (this.particleCollision) this.findPairs(p, n, margin);
    this.findColliders(p, n, margin, dt);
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
      if (this.candidates.length > 0) {
        this.advanceMovers(h);
        this.updateCandidatePoses();
      }
      this.distances.solve(p, h);
      this.volumes.solve(p, h);
      this.attachments.solve(p, h, this.world);
      for (const set of this.extraSets) set.solve(p, h);
      if (this.particleCollision) {
        if (this.hasPairs && this.hasConstraints()) this.refreshPairs(p, n);
        this.solvePairs(p);
      }
      this.addEscapedColliders(p, n, dt - (s + 1) * h);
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
      for (const set of this.extraSets) set.updateVelocities?.(p, h);
    }
    this.attachments.applyReactions(this.world);
    this.finishMovers();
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
        (0.5 *
          (p.velocity[o]! * p.velocity[o]! +
            p.velocity[o + 1]! * p.velocity[o + 1]! +
            p.velocity[o + 2]! * p.velocity[o + 2]!)) /
        w;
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
      speed = Math.max(
        speed,
        StrictMath.hypot(p.velocity[o]!, p.velocity[o + 1]!, p.velocity[o + 2]!),
      );
      radius = Math.max(radius, p.radius[i]!);
    }
    return speed * dt + StrictMath.hypot(g[0]!, g[1]!, g[2]!) * dt * dt + radius;
  }

  /**
   * Candidate particle pairs for this step: within their radii plus twice
   * the margin, since both particles of a pair may travel up to the margin
   * towards each other.
   */
  private findPairs(p: ParticleColumns, n: number, margin: number): void {
    this.pairCount = 0;
    // A single non-zero phase (one rope or cloth) cannot collide with itself.
    const first = p.phase[0]!;
    let canCollide = first === 0;
    for (let i = 1; i < n && !canCollide; i++) canCollide = p.phase[i] !== first;
    this.hasPairs = canCollide;
    if (!canCollide) return;
    this.pairMargin = margin;
    if (this.pairOrigin.length < n * 3) this.pairOrigin = new Float64Array(p.position.length);
    this.pairOrigin.set(p.position.subarray(0, n * 3));
    let maxRadius = 0;
    for (let i = 0; i < n; i++) maxRadius = Math.max(maxRadius, p.radius[i]!);
    const closing = 2 * margin;
    const reach = 2 * maxRadius + closing;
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
        const limit = p.radius[i]! + p.radius[j]! + closing;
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

  private hasConstraints(): boolean {
    return (
      this.distances.size > 0 ||
      this.volumes.size > 0 ||
      this.attachments.size > 0 ||
      this.extraSets.length > 0
    );
  }

  /**
   * Pairs farther apart than the radii plus twice the margin were left out,
   * which holds while no particle moves farther than the margin. Constraint
   * projection can move one farther: then the pairs are gathered again
   * around the current positions.
   */
  private refreshPairs(p: ParticleColumns, n: number): void {
    const x = p.position;
    const origin = this.pairOrigin;
    const limit = this.pairMargin * this.pairMargin;
    for (let o = 0; o < n * 3; o += 3) {
      const dx = x[o]! - origin[o]!;
      const dy = x[o + 1]! - origin[o + 1]!;
      const dz = x[o + 2]! - origin[o + 2]!;
      if (dx * dx + dy * dy + dz * dz > limit) {
        this.findPairs(p, n, this.pairMargin);
        return;
      }
    }
  }

  /** Keeps particle pairs at least the sum of their radii apart. */
  private solvePairs(p: ParticleColumns): void {
    const x = p.position;
    const previous = p.previous;
    const w = p.inverseMass;
    for (let k = 0; k < this.pairCount; k++) {
      const i = this.pairs[k * 2]!;
      const j = this.pairs[k * 2 + 1]!;
      let nx = x[i * 3]! - x[j * 3]!;
      let ny = x[i * 3 + 1]! - x[j * 3 + 1]!;
      let nz = x[i * 3 + 2]! - x[j * 3 + 2]!;
      let distance = Math.sqrt(nx * nx + ny * ny + nz * nz);
      const target = p.radius[i]! + p.radius[j]!;
      if (distance >= target) continue;
      let length = distance;
      if (length < 1e-12) {
        // Coincident centres have no direction: separate them along their
        // separation at the sub-step start (the side each came from), or
        // along +x when that coincides too, so the overlap still resolves.
        distance = 0;
        nx = previous[i * 3]! - previous[j * 3]!;
        ny = previous[i * 3 + 1]! - previous[j * 3 + 1]!;
        nz = previous[i * 3 + 2]! - previous[j * 3 + 2]!;
        length = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (length < 1e-12) {
          nx = 1;
          ny = 0;
          nz = 0;
          length = 1;
        }
      }
      const s = (target - distance) / ((w[i]! + w[j]!) * length);
      x[i * 3] = x[i * 3]! + w[i]! * s * nx;
      x[i * 3 + 1] = x[i * 3 + 1]! + w[i]! * s * ny;
      x[i * 3 + 2] = x[i * 3 + 2]! + w[i]! * s * nz;
      x[j * 3] = x[j * 3]! - w[j]! * s * nx;
      x[j * 3 + 1] = x[j * 3 + 1]! - w[j]! * s * ny;
      x[j * 3 + 2] = x[j * 3 + 2]! - w[j]! * s * nz;
    }
  }

  /**
   * World colliders near the particles this step, with their poses
   * refreshed. The query box covers the particles' motion and grows by the
   * largest distance any moving collider swept during the rigid step, so a
   * collider that passed through the particles counts even though its
   * end-of-step bounds lie beyond them. The extra candidates this admits
   * while something moves fast are cheap: the per-particle bounds test of
   * the sub-steps rejects them.
   */
  private findColliders(p: ParticleColumns, n: number, margin: number, dt: number): void {
    this.candidates.length = 0;
    this.candidateMover.length = 0;
    this.moverCount = 0;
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
    this.frictionCombine = world.configuration.resolve(materialSchema).frictionCombine;
    this.hasBodyPins = this.attachments.size > 0;
    if (this.hasBodyPins) {
      if (this.pinnedBody.length < n) this.pinnedBody = new Int32Array(p.position.length / 3);
      this.pinnedBody.fill(-1, 0, n);
      this.attachments.markBodyRows(world, this.pinnedBody);
    }
    const colliders = world.colliders;
    let sweep = 0;
    let solidCount = 0;
    for (let row = 0; row < colliders.size; row++) {
      if (colliders.isSensor(row)) continue;
      solidCount++;
      sweep = Math.max(sweep, this.sweepReach(row, dt));
    }
    this.sweep = sweep;
    this.solidCount = solidCount;
    for (let axis = 0; axis < 3; axis++) {
      this.queried[axis] = BOX[axis]! - sweep;
      this.queried[3 + axis] = BOX[3 + axis]! + sweep;
    }
    this.addCandidates(this.queried, dt, false);
  }

  /**
   * Constraints (distances, volumes, attachments, fluids) can move a
   * particle beyond the motion margin the candidates were gathered with;
   * colliders around such particles join the candidates before contacts
   * are solved. `remaining` is the time left in the step after this sub-step.
   */
  private addEscapedColliders(p: ParticleColumns, n: number, remaining: number): void {
    if (this.world === undefined || !this.colliderCollision) return;
    // Every collider is a candidate already (the common small scene).
    if (this.candidates.length === this.solidCount) return;
    const queried = this.queried;
    const x = p.position;
    BOX.set([Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity]);
    let hasEscaped = false;
    for (let i = 0; i < n; i++) {
      const r = p.radius[i]!;
      for (let axis = 0; axis < 3; axis++) {
        const value = x[i * 3 + axis]!;
        if (value - r >= queried[axis]! && value + r <= queried[3 + axis]!) continue;
        hasEscaped = true;
        for (let a = 0; a < 3; a++) {
          const v = x[i * 3 + a]!;
          if (v - r < BOX[a]!) BOX[a] = v - r;
          if (v + r > BOX[3 + a]!) BOX[3 + a] = v + r;
        }
        break;
      }
    }
    if (!hasEscaped) return;
    for (let axis = 0; axis < 3; axis++) {
      BOX[axis] = BOX[axis]! - this.sweep;
      BOX[3 + axis] = BOX[3 + axis]! + this.sweep;
      queried[axis] = Math.min(queried[axis]!, BOX[axis]!);
      queried[3 + axis] = Math.max(queried[3 + axis]!, BOX[3 + axis]!);
    }
    this.addCandidates(BOX, remaining, true);
  }

  /**
   * Adds the non-sensor colliders overlapping `box` as candidates. A moving
   * body's sub-step pose starts `remaining` seconds of motion before its
   * end-of-step pose; `isLate` skips colliders already listed and sets up
   * their sub-step poses at once.
   */
  private addCandidates(box: Float64Array, remaining: number, isLate: boolean): void {
    const world = this.world!;
    const colliders = world.colliders;
    const b = world.bodies.columns;
    world.queryAabb(
      { x: box[0]!, y: box[1]!, z: box[2]! },
      { x: box[3]!, y: box[4]!, z: box[5]! },
      (collider) => {
        const row = colliders.rowOf(collider);
        if (colliders.isSensor(row)) return true;
        if (isLate && this.candidates.includes(row)) return true;
        colliders.updatePose(row, b);
        const k = this.candidates.length;
        this.candidates.push(row);
        const body = colliders.columns.bodyRow[row]!;
        this.candidateMover.push(b.type[body] === BODY_STATIC ? -1 : this.moverOf(body, remaining));
        if (isLate) {
          if (this.poses.length < this.candidates.length * POSE_STRIDE) {
            const grown = new Float64Array(this.candidates.length * 2 * POSE_STRIDE);
            grown.set(this.poses);
            this.poses = grown;
          }
          this.updateCandidatePose(k);
        }
        return true;
      },
    );
  }

  /**
   * Upper bound of how far any point of collider `row` moved during the
   * rigid step of length `dt`: |v|·dt + |ω|·dt·(|collider origin − centre of
   * mass| + bounding radius), the arm taken in the body frame so it needs no
   * up-to-date pose. Zero for static bodies.
   */
  private sweepReach(row: number, dt: number): number {
    const world = this.world!;
    const colliders = world.colliders;
    const c = colliders.columns;
    const b = world.bodies.columns;
    const body = c.bodyRow[row]!;
    if (b.type[body] === BODY_STATIC) return 0;
    const o = body * 3;
    const linear = StrictMath.hypot(
      b.linearVelocity[o]!,
      b.linearVelocity[o + 1]!,
      b.linearVelocity[o + 2]!,
    );
    const angular = StrictMath.hypot(
      b.angularVelocity[o]!,
      b.angularVelocity[o + 1]!,
      b.angularVelocity[o + 2]!,
    );
    if (angular === 0) return linear * dt;
    const arm =
      StrictMath.hypot(
        c.localPosition[row * 3]! - b.localCenter[o]!,
        c.localPosition[row * 3 + 1]! - b.localCenter[o + 1]!,
        c.localPosition[row * 3 + 2]! - b.localCenter[o + 2]!,
      ) + colliders.shape(row).boundingRadius;
    return (linear + angular * arm) * dt;
  }

  /**
   * Index of the mover record of body row `body`, creating it `remaining`
   * seconds of motion before its end-of-step pose (the whole step for
   * candidates found at its start).
   */
  private moverOf(body: number, remaining: number): number {
    for (let k = 0; k < this.moverCount; k++) if (this.movers[k * 7] === body) return k;
    if (this.movers.length < (this.moverCount + 1) * 7) {
      const grown = new Float64Array(Math.max(16, this.movers.length * 2) * 7);
      grown.set(this.movers);
      this.movers = grown;
    }
    const b = this.world!.bodies.columns;
    const k = this.moverCount++;
    const o = k * 7;
    this.movers[o] = body;
    for (let axis = 0; axis < 3; axis++) {
      this.movers[o + 1 + axis] = -b.linearVelocity[body * 3 + axis]! * remaining;
      this.movers[o + 4 + axis] = -b.angularVelocity[body * 3 + axis]! * remaining;
    }
    return k;
  }

  /** Advances every mover's sub-step pose by its current velocity. */
  private advanceMovers(h: number): void {
    const b = this.world!.bodies.columns;
    for (let k = 0; k < this.moverCount; k++) {
      const o = k * 7;
      const body = this.movers[o]!;
      for (let axis = 0; axis < 3; axis++) {
        this.movers[o + 1 + axis] =
          this.movers[o + 1 + axis]! + b.linearVelocity[body * 3 + axis]! * h;
        this.movers[o + 4 + axis] =
          this.movers[o + 4 + axis]! + b.angularVelocity[body * 3 + axis]! * h;
      }
    }
  }

  /**
   * Bodies whose velocity the particles changed end the step away from the
   * pose the rigid step gave them: move them by the remaining offset so the
   * pose matches the velocity history, refresh inertia and wake them.
   */
  private finishMovers(): void {
    const world = this.world;
    if (world === undefined) return;
    const bodies = world.bodies;
    const b = bodies.columns;
    for (let k = 0; k < this.moverCount; k++) {
      const o = k * 7;
      const body = this.movers[o]!;
      if (b.type[body] !== BODY_DYNAMIC) continue;
      const tx = this.movers[o + 1]!;
      const ty = this.movers[o + 2]!;
      const tz = this.movers[o + 3]!;
      const rx = this.movers[o + 4]!;
      const ry = this.movers[o + 5]!;
      const rz = this.movers[o + 6]!;
      if (tx === 0 && ty === 0 && tz === 0 && rx === 0 && ry === 0 && rz === 0) continue;
      bodies.setAwake(body, true);
      b.position[body * 3] = b.position[body * 3]! + tx;
      b.position[body * 3 + 1] = b.position[body * 3 + 1]! + ty;
      b.position[body * 3 + 2] = b.position[body * 3 + 2]! + tz;
      rotationQuaternion(rx, ry, rz, ROTATION_Q);
      multiplyInto(ROTATION_Q, b.orientation, body * 4);
      bodies.updateWorldInertia(body);
    }
    this.moverCount = 0;
  }

  /**
   * Caches every candidate collider's sub-step pose: its end-of-step pose
   * moved by the body's offset (rotation θ about the body's centre of mass,
   * then translation T). Also caches the bounds test data: the translation
   * of the collider's centre and a slack |θ|·boundingRadius for rotation.
   */
  private updateCandidatePoses(): void {
    if (this.poses.length < this.candidates.length * POSE_STRIDE) {
      this.poses = new Float64Array(this.candidates.length * 2 * POSE_STRIDE);
    }
    for (let k = 0; k < this.candidates.length; k++) this.updateCandidatePose(k);
  }

  private updateCandidatePose(k: number): void {
    const world = this.world!;
    const colliders = world.colliders;
    const c = colliders.columns;
    const centers = world.bodies.columns.position;
    const poses = this.poses;
    const row = this.candidates[k]!;
    const o = k * POSE_STRIDE;
    const px = c.position[row * 3]!;
    const py = c.position[row * 3 + 1]!;
    const pz = c.position[row * 3 + 2]!;
    for (let i = 0; i < 4; i++) poses[o + 3 + i] = c.orientation[row * 4 + i]!;
    const mover = this.candidateMover[k]!;
    if (mover < 0) {
      poses[o] = px;
      poses[o + 1] = py;
      poses[o + 2] = pz;
      poses[o + 7] = poses[o + 8] = poses[o + 9] = poses[o + 10] = 0;
      return;
    }
    const m = mover * 7;
    const body = this.movers[m]!;
    const rx = this.movers[m + 4]!;
    const ry = this.movers[m + 5]!;
    const rz = this.movers[m + 6]!;
    rotationQuaternion(rx, ry, rz, ROTATION_Q);
    const cx = centers[body * 3]!;
    const cy = centers[body * 3 + 1]!;
    const cz = centers[body * 3 + 2]!;
    rotate(ROTATION_Q, px - cx, py - cy, pz - cz, POSE_P);
    poses[o] = POSE_P[0]! + cx + this.movers[m + 1]!;
    poses[o + 1] = POSE_P[1]! + cy + this.movers[m + 2]!;
    poses[o + 2] = POSE_P[2]! + cz + this.movers[m + 3]!;
    multiplyInto(ROTATION_Q, poses, o + 3);
    poses[o + 7] = poses[o]! - px;
    poses[o + 8] = poses[o + 1]! - py;
    poses[o + 9] = poses[o + 2]! - pz;
    poses[o + 10] = Math.sqrt(rx * rx + ry * ry + rz * rz) * colliders.shape(row).boundingRadius;
  }

  /** True when the sphere (x, y, z, r) overlaps the sub-step bounds of candidate k. */
  private isNearCandidate(k: number, x: number, y: number, z: number, r: number): boolean {
    const aabb = this.world!.colliders.columns.aabb;
    const box = this.candidates[k]! * 6;
    const o = k * POSE_STRIDE;
    const poses = this.poses;
    const reach = r + poses[o + 10]!;
    return !(
      x + reach < aabb[box]! + poses[o + 7]! ||
      x - reach > aabb[box + 3]! + poses[o + 7]! ||
      y + reach < aabb[box + 1]! + poses[o + 8]! ||
      y - reach > aabb[box + 4]! + poses[o + 8]! ||
      z + reach < aabb[box + 2]! + poses[o + 9]! ||
      z - reach > aabb[box + 5]! + poses[o + 9]!
    );
  }

  /**
   * Gauss–Seidel coupling: applies impulse J at lever arm a to the dynamic
   * body of candidate `surface`, changing its velocity and moving its
   * sub-step pose by (Δv·h, Δω·h) at once (the XPBD position correction
   * that matches the velocity change), so later corrections in the same
   * sub-step see the moved body instead of all acting on the old pose.
   */
  private pushBody(
    surface: number,
    ax: number,
    ay: number,
    az: number,
    jx: number,
    jy: number,
    jz: number,
  ): void {
    const b = this.world!.bodies.columns;
    const mover = this.candidateMover[surface]!;
    const o = mover * 7;
    const body = this.movers[o]!;
    impulseResponse(b, body, ax, ay, az, jx, jy, jz);
    const h = this.subStepTime;
    for (let axis = 0; axis < 3; axis++) {
      b.linearVelocity[body * 3 + axis] = b.linearVelocity[body * 3 + axis]! + DELTA[axis]!;
      b.angularVelocity[body * 3 + axis] = b.angularVelocity[body * 3 + axis]! + DELTA[3 + axis]!;
      this.movers[o + 1 + axis] = this.movers[o + 1 + axis]! + DELTA[axis]! * h;
      this.movers[o + 4 + axis] = this.movers[o + 4 + axis]! + DELTA[3 + axis]! * h;
    }
    for (let k = 0; k < this.candidates.length; k++) {
      if (this.candidateMover[k] === mover) this.updateCandidatePose(k);
    }
  }

  /**
   * For constraint sets during a sub-step: calls `visit(distance, nx, ny,
   * nz)` for every world collider near the particles whose surface lies
   * within `reach` of the point (x, y, z), at its sub-step pose.
   */
  forEachSurface(x: number, y: number, z: number, reach: number, visit: SurfaceVisitor): void {
    const world = this.world;
    if (world === undefined) return;
    const colliders = world.colliders;
    for (let k = 0; k < this.candidates.length; k++) {
      if (!this.isNearCandidate(k, x, y, z, reach)) continue;
      const o = k * POSE_STRIDE;
      pointShapeDistance(
        colliders.shape(this.candidates[k]!),
        this.poses,
        o,
        this.poses,
        o + 3,
        x,
        y,
        z,
        SURFACE,
      );
      if (SURFACE.distance < reach) visit(SURFACE.distance, SURFACE.nx, SURFACE.ny, SURFACE.nz);
    }
  }

  /**
   * Pushes particles out of colliders and applies position-based friction
   * (Macklin et al. 2014): the tangential displacement relative to the
   * collider surface is removed when below μ·penetration, else reduced by
   * μ·penetration. Moving colliders are placed at their sub-step pose, so a
   * collider sweeps through the particles at its real speed. With two-way
   * coupling a dynamic body shares each correction by effective inverse
   * mass (particle w_p, body w_b = 1/M + (r × n)·I⁻¹(r × n)) and takes the
   * opposite impulse on its velocity immediately (Gauss–Seidel coupling, so
   * later contacts see the slowed body); linear momentum is conserved
   * exactly.
   */
  private solveColliders(p: ParticleColumns, n: number, h: number): void {
    const world = this.world!;
    const colliders = world.colliders;
    const c = colliders.columns;
    const b = world.bodies.columns;
    const x = p.position;
    const previous = p.previous;
    for (let candidate = 0; candidate < this.candidates.length; candidate++) {
      const row = this.candidates[candidate]!;
      const shape = colliders.shape(row);
      const colliderFriction = c.friction[row]!;
      const body = c.bodyRow[row]!;
      const isMoving = b.type[body] !== BODY_STATIC;
      const isCoupled = this.twoWayCoupling && b.type[body] === BODY_DYNAMIC;
      const pose = candidate * POSE_STRIDE;
      for (let i = 0; i < n; i++) {
        const wp = p.inverseMass[i]!;
        if (wp === 0 || (this.hasBodyPins && this.pinnedBody[i] === body)) continue;
        const o = i * 3;
        if (!this.isNearCandidate(candidate, x[o]!, x[o + 1]!, x[o + 2]!, p.radius[i]!)) continue;
        pointShapeDistance(
          shape,
          this.poses,
          pose,
          this.poses,
          pose + 3,
          x[o]!,
          x[o + 1]!,
          x[o + 2]!,
          SURFACE,
        );
        const depth = p.radius[i]! - SURFACE.distance;
        if (depth <= 0) continue;
        const nx = SURFACE.nx;
        const ny = SURFACE.ny;
        const nz = SURFACE.nz;
        // Lever arm from the body's sub-step centre of mass to the contact.
        let wb = 0;
        let ax = 0;
        let ay = 0;
        let az = 0;
        if (isMoving) {
          const mover = this.candidateMover[candidate]! * 7;
          ax = x[o]! - (b.position[body * 3]! + this.movers[mover + 1]!);
          ay = x[o + 1]! - (b.position[body * 3 + 1]! + this.movers[mover + 2]!);
          az = x[o + 2]! - (b.position[body * 3 + 2]! + this.movers[mover + 3]!);
        }
        if (isCoupled) wb = effectiveInverseMass(b, body, ax, ay, az, nx, ny, nz);
        const share = wp / (wp + wb);
        const startX = x[o]!;
        const startY = x[o + 1]!;
        const startZ = x[o + 2]!;
        x[o] = x[o]! + nx * depth * share;
        x[o + 1] = x[o + 1]! + ny * depth * share;
        x[o + 2] = x[o + 2]! + nz * depth * share;
        // Displacement relative to the collider surface over the sub-step.
        let dx = x[o]! - previous[o]!;
        let dy = x[o + 1]! - previous[o + 1]!;
        let dz = x[o + 2]! - previous[o + 2]!;
        if (isMoving) {
          const wx = b.angularVelocity[body * 3]!;
          const wy = b.angularVelocity[body * 3 + 1]!;
          const wz = b.angularVelocity[body * 3 + 2]!;
          dx -= (b.linearVelocity[body * 3]! + wy * az - wz * ay) * h;
          dy -= (b.linearVelocity[body * 3 + 1]! + wz * ax - wx * az) * h;
          dz -= (b.linearVelocity[body * 3 + 2]! + wx * ay - wy * ax) * h;
        }
        const along = dx * nx + dy * ny + dz * nz;
        const tx = dx - along * nx;
        const ty = dy - along * ny;
        const tz = dz - along * nz;
        const tangential = Math.sqrt(tx * tx + ty * ty + tz * tz);
        if (tangential >= 1e-12) {
          // Coulomb on the relative motion (static: remove it, else by μ·depth), split like the normal.
          const friction = combineMaterialValues(
            p.friction[i]!,
            colliderFriction,
            this.frictionCombine,
          );
          const limit = friction * depth;
          // The body's angular term differs along the tangent, so its share
          // is recomputed there; the normal's share overshoots and injects energy.
          const inverse = 1 / tangential;
          const wt = isCoupled
            ? effectiveInverseMass(b, body, ax, ay, az, tx * inverse, ty * inverse, tz * inverse)
            : 0;
          const scale = ((tangential < limit ? 1 : limit / tangential) * wp) / (wp + wt);
          x[o] = x[o]! - tx * scale;
          x[o + 1] = x[o + 1]! - ty * scale;
          x[o + 2] = x[o + 2]! - tz * scale;
        }
        if (isCoupled) {
          // The particle gained m·Δx/h; the body takes the opposite now.
          const k = -1 / (wp * h);
          this.pushBody(
            candidate,
            ax,
            ay,
            az,
            (x[o]! - startX) * k,
            (x[o + 1]! - startY) * k,
            (x[o + 2]! - startZ) * k,
          );
        }
      }
    }
  }
}
