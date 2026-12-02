import { ContactRowSolver, usesRowContactSolver, RigidRowSolver } from "@ningy/physics-solver";
import { WorldQueries } from "../shared/scene-queries.js";
import { materialParameters, ConvexProxy } from "@ningy/physics-collision";
import type { Transform3D } from "@ningy/physics-math";
import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import { Vector3, Symmetric3, checkVector } from "@ningy/physics-math";
import type { Shape3D, ConvexShape3D } from "@ningy/physics-geometry";
import {
  massAtUnitDensity3D,
  unitShapeMass3D,
  unitAggregateMass,
  Bodies3D,
  type BodyOptions3D,
  type BodyState3D,
} from "@ningy/physics-dynamics";
import { Colliders3D, type ColliderOptions } from "@ningy/physics-collision";
import {
  solveContacts3D,
  coupleParticleContacts,
  type ParticleContactBatch,
  type ParticleSurface,
  type SolverSettings,
} from "@ningy/physics-solver";
import type { ContactBatch } from "@ningy/physics-constraints";
import { PhysicsWorld, type BodyId } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition3D extends BodyOptions3D {
  readonly group?: string;
  readonly motionQuality?: import("@ningy/physics-collision").BodyMotionQuality;
  readonly density?: number;
  readonly shape?: Shape3D;
  readonly collider?: ColliderOptions;
}
export class PhysicsWorld3D extends PhysicsWorld<
  Vector3,
  BodyDefinition3D,
  BodyState3D,
  Symmetric3,
  Vector3
> {
  protected readonly bodies: Bodies3D;
  protected readonly colliders: Colliders3D;
  readonly queries: WorldQueries<Vector3, ConvexShape3D, Transform3D>;
  protected readonly rowSolver: RigidRowSolver;
  protected readonly rowContacts: ContactRowSolver;
  private readonly contactSolver: WorldContactSolver<Bodies3D>;
  constructor(
    options: WorldOptions<Vector3> = {},
    algorithms: WorldAlgorithms<Bodies3D> = {},
    restore?: WorldRestoration<PhysicsWorld3D>,
  ) {
    const context = rigidContext(
      3,
      Bodies3D,
      Colliders3D,
      algorithms,
      solveContacts3D,
      restore?.snapshot,
      [0, -9.81, 0] as Vector3,
      options,
      restore?.restart,
    );
    super(
      context.configuration,
      context.memory,
      context.ecs,
      3,
      context.algorithmState,
      algorithms.fieldRegistry,
      algorithms.integrator,
    );
    this.bodies = context.bodies;
    const columns = context.memory.columns(context.memory.settings.initialConstraintCapacity);
    this.rowSolver = new RigidRowSolver(this.bodies, columns);
    this.rowContacts = new ContactRowSolver(columns);
    this.colliders = context.colliders;
    this.contactSolver = context.solver;
    this.queries = new WorldQueries(
      {
        store: this.colliders,
        sync: () => this.sync(),
        body: (key) => this.entities.entityAt(key) as BodyId,
        bodyType: (id) => this.getBodyType(id),
      },
      ConvexProxy.spatial,
      (x, y, z) => this.vector(x, y, z),
    );
    if (context.raw)
      this.restoreRuntime(context.raw, (entries) => restore?.extensions?.(this, entries));
  }
  /** Recreate storage with pending restart settings while preserving simulated state and the original world. */
  restart(
    algorithms: WorldAlgorithms<Bodies3D> = {},
    extensions?: WorldRestoration<PhysicsWorld3D>["extensions"],
  ): PhysicsWorld3D {
    return new PhysicsWorld3D({}, algorithms, {
      snapshot: this.snapshot(),
      restart: true,
      ...(extensions ? { extensions } : {}),
    });
  }
  static fromSnapshot(
    snapshot: unknown,
    algorithms: WorldAlgorithms<Bodies3D> = {},
    extensions?: WorldRestoration<PhysicsWorld3D>["extensions"],
  ): PhysicsWorld3D {
    return new PhysicsWorld3D({}, algorithms, extensions ? { snapshot, extensions } : { snapshot });
  }
  private readonly wakeContactBody = (key: number) => this.wakeKey(key);
  /** Exchange impulses with a dense batch of point-mass particles carrying collision radii. */
  resolveParticleContacts(batch: ParticleContactBatch, surface: ParticleSurface): number {
    this.requireWritable();
    return coupleParticleContacts(
      batch,
      this.bodies,
      this.colliders,
      surface,
      this.effectiveSettings.restitutionThreshold,
      this.wakeContactBody,
    );
  }
  /** Apply a split position impulse at a world-space offset from the rigid center of mass. */
  applyPositionImpulse(id: BodyId, impulse: Vector3, offset: Vector3): void {
    this.requireWritable();
    checkVector(impulse, 3, "position impulse");
    checkVector(offset, 3, "lever arm");
    const row = this.row(id),
      f = this.bodies.data.fields,
      w = f.invMass[row]!;
    if (!w) return;
    this.wakeKey(id.index);
    const locks = f.linearLock[row]!;
    if (!(locks & 1)) f.x[row] = f.x[row]! + w * impulse[0];
    if (!(locks & 2)) f.y[row] = f.y[row]! + w * impulse[1];
    if (!(locks & 4)) f.z[row] = f.z[row]! + w * impulse[2];
    const spin = Symmetric3.apply(this.bodies.inverseInertia(row), Vector3.cross(offset, impulse));
    this.bodies.rotateBy(row, ...spin);
  }
  protected insert(key: number, o: BodyDefinition3D): void {
    if (o.shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const shape = o.shape,
      mass =
        !shape || shape.kind === "half-space"
          ? undefined
          : shape.kind === "compound" || shape.kind === "mesh" || shape.kind === "heightfield"
            ? o.type === "static" || o.type === "kinematic"
              ? undefined
              : unitAggregateMass(shape)
            : unitShapeMass3D(shape);
    const density =
      o.density ?? o.collider?.materialOverride?.density ?? o.collider?.material?.settings.density;
    if (density !== undefined) materialParameters.density.parse(density);
    if (o.density !== undefined && (!shape || shape.kind === "half-space"))
      throw new RangeError("Density requires a finite shape");
    const derived =
      shape &&
      shape.kind !== "half-space" &&
      density !== undefined &&
      o.mass === undefined &&
      o.type !== "static" &&
      o.type !== "kinematic"
        ? massAtUnitDensity3D(shape) * density
        : undefined;
    this.bodies.add(key, derived === undefined ? o : { ...o, mass: derived }, mass?.inertia ?? 1);
    if (shape) this.colliders.add(key, shape, o.orientation, o.collider, mass?.center);
  }
  protected solve(batch: ContactBatch, settings: SolverSettings, dtRatio: number, dt: number) {
    if (
      this.contactSolver === solveContacts3D &&
      (batch.materialCount > 0 || this.bodies.hasConstrainedRows || usesRowContactSolver(settings))
    )
      return this.rowContacts.solve(this.bodies, batch, this.rowSolver, settings, dtRatio, dt);
    return this.contactSolver(this.bodies, batch, settings, dtRatio, dt);
  }
  protected vector(x: number, y: number, z: number): Vector3 {
    return [x, y, z];
  }
}
export function createWorld3D(
  options: WorldOptions<Vector3> = {},
  algorithms: WorldAlgorithms<Bodies3D> = {},
): PhysicsWorld3D {
  return new PhysicsWorld3D(options, algorithms);
}
