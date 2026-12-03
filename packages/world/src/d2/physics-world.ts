import { ContactRowSolver, usesRowContactSolver, RigidRowSolver } from "@ningy/physics-solver";
import { WorldQueries } from "../shared/scene-queries.js";
import { materialParameters, ConvexProxy } from "@ningy/physics-collision";
import type { Transform2D } from "@ningy/physics-math";
import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import { checkVector, type Vector2 } from "@ningy/physics-math";
import {
  ShapeRegistry,
  RegisteredShape,
  type Shape2D,
  type ConvexShape2D,
} from "@ningy/physics-geometry";
import {
  STATIC,
  massAtUnitDensity2D,
  unitShapeMass2D,
  Bodies2D,
  type BodyOptions2D,
  type BodyState2D,
} from "@ningy/physics-dynamics";
import { Colliders2D, type ColliderOptions } from "@ningy/physics-collision";
import {
  couplePlanarContacts,
  type PlanarContactBatch,
  type ParticleSurface,
  solveContacts2D,
  type SolverSettings,
} from "@ningy/physics-solver";
import type { ContactBatch } from "@ningy/physics-constraints";
import { PhysicsWorld, type MassTuning, type BodyId } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition2D extends BodyOptions2D {
  readonly group?: string;
  readonly motionQuality?: import("@ningy/physics-collision").BodyMotionQuality;
  readonly centerOfMass?: Vector2;
  readonly density?: number;
  readonly shape?: Shape2D | RegisteredShape<Shape2D>;
  readonly collider?: ColliderOptions;
}
export class PhysicsWorld2D extends PhysicsWorld<
  Vector2,
  BodyDefinition2D,
  BodyState2D,
  number,
  number,
  PhysicsWorld2D
> {
  protected readonly bodies: Bodies2D;
  protected readonly colliders: Colliders2D;
  private readonly archiveLoader: WorldRestoration<PhysicsWorld2D>["extensions"];
  readonly shapes: ShapeRegistry<Shape2D>;
  readonly queries: WorldQueries<Vector2, ConvexShape2D, Transform2D>;
  protected readonly rowSolver: RigidRowSolver;
  protected readonly rowContacts: ContactRowSolver;
  private readonly contactSolver: WorldContactSolver<Bodies2D>;
  constructor(
    options: WorldOptions<Vector2> = {},
    algorithms: WorldAlgorithms<Bodies2D> = {},
    restore?: WorldRestoration<PhysicsWorld2D> & { readonly shapes?: ShapeRegistry<Shape2D> },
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
      algorithms.constraintRegistry,
      algorithms.backends,
    );
    this.shapes = restore?.shapes ?? new ShapeRegistry<Shape2D>();
    this.archiveLoader = restore?.extensions;
    this.bodies = context.bodies;
    const columns = context.memory.columns(context.memory.settings.initialConstraintCapacity);
    this.rowSolver = new RigidRowSolver(this.bodies, columns);
    this.rowContacts = new ContactRowSolver(columns);
    this.colliders = context.colliders;
    this.contactSolver = context.solver;
    this.queries = new WorldQueries(
      {
        store: this.colliders,
        sync: () => this.syncQueries(),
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
    const load = extensions ?? this.restartLoader(this.archiveLoader);
    return new PhysicsWorld2D(
      {},
      { ...this.restartRegistries(), ...algorithms },
      {
        shapes: this.shapes.fork(),
        snapshot: this.snapshot(),
        restart: true,
        ...(load ? { extensions: load } : {}),
      },
    );
  }
  static fromSnapshot(
    snapshot: unknown,
    algorithms: WorldAlgorithms<Bodies2D> = {},
    extensions?: WorldRestoration<PhysicsWorld2D>["extensions"],
  ): PhysicsWorld2D {
    return new PhysicsWorld2D({}, algorithms, extensions ? { snapshot, extensions } : { snapshot });
  }
  private readonly wakeContactBody = (key: number) => this.wakeKey(key);
  resolveParticleContacts(group: PlanarContactBatch, surface: ParticleSurface): number {
    this.requireWritable();
    this.sync();
    this.invalidateQueries();
    return couplePlanarContacts(
      group,
      this.bodies,
      this.colliders,
      surface,
      this.effectiveSettings.restitutionThreshold,
      this.wakeContactBody,
    );
  }
  protected insertCollider(
    key: number,
    input: NonNullable<BodyDefinition2D["shape"]>,
    options: ColliderOptions,
  ): void {
    const shape = input.kind === "registered" ? input.geometry : input;
    const row = this.bodies.row(key);
    if (shape.kind === "half-space" && this.bodies.data.fields.motion[row] !== STATIC)
      throw new RangeError("A half-space requires a static body");
    this.colliders.add(key, shape, this.bodies.state(row).angle, options);
    if (input.kind === "registered") this.colliders.tagShape(key, input.type, input.parameters);
  }
  protected insert(key: number, o: BodyDefinition2D): void {
    const tagged = o.shape?.kind === "registered" ? o.shape : undefined,
      shape = o.shape?.kind === "registered" ? o.shape.geometry : o.shape;
    if (shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const mass = shape && shape.kind !== "half-space" ? unitShapeMass2D(shape) : undefined;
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
    const center = o.centerOfMass ?? mass?.center ?? [0, 0];
    checkVector(center, 2, "local center of mass");
    if (o.centerOfMass && !mass) throw new RangeError("Center of mass requires finite geometry");
    const offset = mass ? (center[0] - mass.center[0]) ** 2 + (center[1] - mass.center[1]) ** 2 : 0;
    this.bodies.add(
      key,
      derived === undefined ? o : { ...o, mass: derived },
      (mass?.inertia ?? 1) + offset,
    );
    if (shape) this.colliders.add(key, shape, o.angle, o.collider, center);
    if (tagged) this.colliders.tagShape(key, tagged.type, tagged.parameters);
    if (derived !== undefined && o.density === undefined) this.trackMaterialDensity(key, density!);
  }
  protected massDefaults(key: number, s: MassTuning<Vector2, number>): MassTuning<Vector2, number> {
    const shape = this.colliders.massGeometry(key)?.shape as ConvexShape2D | undefined;
    if (!shape && (s.density !== undefined || s.centerOfMass))
      throw new RangeError("Density and center require finite geometry");
    const mass =
        s.mass ??
        (s.density !== undefined
          ? materialParameters.density.parse(s.density) * massAtUnitDensity2D(shape!)
          : 1),
      unit = shape ? unitShapeMass2D(shape) : undefined,
      c = s.centerOfMass ?? unit?.center;
    return {
      mass,
      ...(c ? { centerOfMass: c } : {}),
      inertia:
        s.inertia ??
        mass *
          ((unit?.inertia ?? 1) +
            (c && unit ? (c[0] - unit.center[0]) ** 2 + (c[1] - unit.center[1]) ** 2 : 0)),
    };
  }
  protected prepareMassEdit(key: number, p: MassTuning<Vector2, number>): () => void {
    const i = this.bodies.row(key),
      im = this.bodies.data.fields.invMass[i]!,
      geo = this.colliders.massGeometry(key),
      shape = geo?.shape as ConvexShape2D | undefined,
      old = geo?.center ?? [0, 0, 0];
    if (!im) throw new RangeError("Mass changes require a dynamic body");
    if (p.mass !== undefined && p.density !== undefined)
      throw new RangeError("Specify mass or density");
    if ((p.centerOfMass || p.density !== undefined) && !shape)
      throw new RangeError("Density and center require finite geometry");
    const m =
        p.mass ??
        (p.density === undefined
          ? 1 / im
          : materialParameters.density.parse(p.density) * massAtUnitDensity2D(shape!)),
      c = p.centerOfMass ?? [old[0], old[1]];
    checkVector(c, 2, "center of mass");
    const dx = c[0] - old[0],
      dy = c[1] - old[1],
      natural = shape && (dx || dy) ? unitShapeMass2D(shape).center : old;
    const correction =
      (c[0] - natural[0]) ** 2 +
      (c[1] - natural[1]) ** 2 -
      (old[0] - natural[0]) ** 2 -
      (old[1] - natural[1]) ** 2;
    const commit = this.bodies.prepareMass(
        i,
        m,
        p.inertia ?? m * (this.bodies.localInertia(i) * im + correction),
      ),
      geometry = dx || dy ? this.colliders.prepareCenter(key, [c[0], c[1], 0]) : undefined;
    return () => {
      commit();
      geometry?.();
      this.shiftMassCenter(key, [dx, dy, 0]);
    };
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
