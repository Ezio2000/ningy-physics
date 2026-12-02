import { ContactRowSolver, usesRowContactSolver, RigidRowSolver } from "@ningy/physics-solver";
import { WorldQueries } from "../shared/scene-queries.js";
import { materialParameters, ConvexProxy } from "@ningy/physics-collision";
import type { Transform2D } from "@ningy/physics-math";
import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import type { Vector2 } from "@ningy/physics-math";
import type { Shape2D, ConvexShape2D } from "@ningy/physics-geometry";
import {
  massAtUnitDensity2D,
  unitShapeMass2D,
  Bodies2D,
  type BodyOptions2D,
  type BodyState2D,
} from "@ningy/physics-dynamics";
import { Colliders2D, type ColliderOptions } from "@ningy/physics-collision";
import { solveContacts2D, type SolverSettings } from "@ningy/physics-solver";
import type { ContactBatch } from "@ningy/physics-constraints";
import { PhysicsWorld, type BodyId } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition2D extends BodyOptions2D {
  readonly group?: string;
  readonly motionQuality?: import("@ningy/physics-collision").BodyMotionQuality;
  readonly density?: number;
  readonly shape?: Shape2D;
  readonly collider?: ColliderOptions;
}
export class PhysicsWorld2D extends PhysicsWorld<
  Vector2,
  BodyDefinition2D,
  BodyState2D,
  number,
  number
> {
  protected readonly bodies: Bodies2D;
  protected readonly colliders: Colliders2D;
  readonly queries: WorldQueries<Vector2, ConvexShape2D, Transform2D>;
  protected readonly rowSolver: RigidRowSolver;
  protected readonly rowContacts: ContactRowSolver;
  private readonly contactSolver: WorldContactSolver<Bodies2D>;
  constructor(
    options: WorldOptions<Vector2> = {},
    algorithms: WorldAlgorithms<Bodies2D> = {},
    restore?: WorldRestoration<PhysicsWorld2D>,
  ) {
    const context = rigidContext(
      2,
      Bodies2D,
      Colliders2D,
      algorithms,
      solveContacts2D,
      restore?.snapshot,
      [0, -9.81] as Vector2,
      options,
      restore?.restart,
    );
    super(
      context.configuration,
      context.memory,
      context.ecs,
      2,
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
      ConvexProxy.planar,
      (x, y) => this.vector(x, y),
    );
    if (context.raw)
      this.restoreRuntime(context.raw, (entries) => restore?.extensions?.(this, entries));
  }
  /** Recreate storage with pending restart settings while preserving simulated state and the original world. */
  restart(
    algorithms: WorldAlgorithms<Bodies2D> = {},
    extensions?: WorldRestoration<PhysicsWorld2D>["extensions"],
  ): PhysicsWorld2D {
    return new PhysicsWorld2D({}, algorithms, {
      snapshot: this.snapshot(),
      restart: true,
      ...(extensions ? { extensions } : {}),
    });
  }
  static fromSnapshot(
    snapshot: unknown,
    algorithms: WorldAlgorithms<Bodies2D> = {},
    extensions?: WorldRestoration<PhysicsWorld2D>["extensions"],
  ): PhysicsWorld2D {
    return new PhysicsWorld2D({}, algorithms, extensions ? { snapshot, extensions } : { snapshot });
  }
  protected insert(key: number, o: BodyDefinition2D): void {
    if (o.shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const shape = o.shape,
      mass = shape && shape.kind !== "half-space" ? unitShapeMass2D(shape) : undefined;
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
        ? massAtUnitDensity2D(shape) * density
        : undefined;
    this.bodies.add(key, derived === undefined ? o : { ...o, mass: derived }, mass?.inertia ?? 1);
    if (shape) this.colliders.add(key, shape, o.angle, o.collider, mass?.center);
  }
  protected solve(batch: ContactBatch, settings: SolverSettings, dtRatio: number, dt: number) {
    if (
      this.contactSolver === solveContacts2D &&
      (batch.materialCount > 0 || this.bodies.hasConstrainedRows || usesRowContactSolver(settings))
    )
      return this.rowContacts.solve(this.bodies, batch, this.rowSolver, settings, dtRatio, dt);
    return this.contactSolver(this.bodies, batch, settings, dtRatio, dt);
  }
  protected vector(x: number, y: number): Vector2 {
    return [x, y];
  }
}
export function createWorld2D(
  options: WorldOptions<Vector2> = {},
  algorithms: WorldAlgorithms<Bodies2D> = {},
): PhysicsWorld2D {
  return new PhysicsWorld2D(options, algorithms);
}
