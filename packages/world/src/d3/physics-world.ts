import { ContactRowSolver, usesRowContactSolver, RigidRowSolver } from "@ningy/physics-solver";
import { WorldQueries } from "../shared/scene-queries.js";
import { materialParameters, ConvexProxy } from "@ningy/physics-collision";
import type { Transform3D } from "@ningy/physics-math";
import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import { Vector3, Symmetric3, checkVector } from "@ningy/physics-math";
import {
  ShapeRegistry,
  RegisteredShape,
  type Shape3D,
  type ConvexShape3D,
} from "@ningy/physics-geometry";
import {
  STATIC,
  massAtUnitDensity3D,
  pointInverseMass3D,
  unitShapeMass3D,
  parallelAxis3D,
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
import { PhysicsWorld, type MassTuning, type BodyId } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition3D extends BodyOptions3D {
  readonly group?: string;
  readonly motionQuality?: import("@ningy/physics-collision").BodyMotionQuality;
  readonly centerOfMass?: Vector3;
  readonly density?: number;
  readonly shape?: Shape3D | RegisteredShape<Shape3D>;
  readonly collider?: ColliderOptions;
}
export class PhysicsWorld3D extends PhysicsWorld<
  Vector3,
  BodyDefinition3D,
  BodyState3D,
  Symmetric3,
  Vector3,
  PhysicsWorld3D
> {
  protected readonly bodies: Bodies3D;
  protected readonly colliders: Colliders3D;
  private readonly archiveLoader: WorldRestoration<PhysicsWorld3D>["extensions"];
  readonly shapes: ShapeRegistry<Shape3D>;
  readonly queries: WorldQueries<Vector3, ConvexShape3D, Transform3D>;
  protected readonly rowSolver: RigidRowSolver;
  protected readonly rowContacts: ContactRowSolver;
  private readonly contactSolver: WorldContactSolver<Bodies3D>;
  constructor(
    options: WorldOptions<Vector3> = {},
    algorithms: WorldAlgorithms<Bodies3D> = {},
    restore?: WorldRestoration<PhysicsWorld3D> & { readonly shapes?: ShapeRegistry<Shape3D> },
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
      algorithms.constraintRegistry,
      algorithms.backends,
    );
    this.shapes = restore?.shapes ?? new ShapeRegistry<Shape3D>();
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
    const load = extensions ?? this.restartLoader(this.archiveLoader);
    return new PhysicsWorld3D(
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
    algorithms: WorldAlgorithms<Bodies3D> = {},
    extensions?: WorldRestoration<PhysicsWorld3D>["extensions"],
  ): PhysicsWorld3D {
    return new PhysicsWorld3D({}, algorithms, extensions ? { snapshot, extensions } : { snapshot });
  }
  private readonly wakeContactBody = (key: number) => this.wakeKey(key);
  /** Exchange impulses with a dense batch of point-mass particles carrying collision radii. */
  resolveParticleContacts(batch: ParticleContactBatch, surface: ParticleSurface): number {
    this.requireWritable();
    this.invalidateQueries();
    return coupleParticleContacts(
      batch,
      this.bodies,
      this.colliders,
      surface,
      this.effectiveSettings.restitutionThreshold,
      this.wakeContactBody,
    );
  }
  /** World-space velocity change at a point per unit impulse, including the body locks. */
  inverseMassAtPoint(body: BodyId, point: Vector3): Symmetric3 {
    const i = this.row(body),
      f = this.bodies.data.fields;
    checkVector(point, 3, "world point");
    return pointInverseMass3D(
      f.invMass[i]!,
      this.bodies.inverseInertia(i),
      [point[0] - f.x[i]!, point[1] - f.y[i]!, point[2] - f.z[i]!],
      f.linearLock[i]!,
    );
  }
  /** Displace the rigid center and orientation without adding kinetic velocity. */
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
    this.invalidateQueries();
  }
  protected insertCollider(
    key: number,
    input: NonNullable<BodyDefinition3D["shape"]>,
    options: ColliderOptions,
  ): void {
    const shape = input.kind === "registered" ? input.geometry : input;
    const row = this.bodies.row(key);
    if (shape.kind === "half-space" && this.bodies.data.fields.motion[row] !== STATIC)
      throw new RangeError("A half-space requires a static body");
    this.colliders.add(key, shape, this.bodies.state(row).orientation, options);
    if (input.kind === "registered") this.colliders.tagShape(key, input.type, input.parameters);
  }
  protected insert(key: number, o: BodyDefinition3D): void {
    const tagged = o.shape?.kind === "registered" ? o.shape : undefined,
      shape = o.shape?.kind === "registered" ? o.shape.geometry : o.shape;
    if (shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const mass =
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
    const center = o.centerOfMass ?? mass?.center ?? [0, 0, 0];
    checkVector(center, 3, "local center of mass");
    if (o.centerOfMass && (!shape || shape.kind === "half-space"))
      throw new RangeError("Center of mass requires finite geometry");
    const unit =
      mass && o.centerOfMass
        ? parallelAxis3D(mass.inertia, 1, Vector3.subtract(center, mass.center))
        : (mass?.inertia ?? 1);
    this.bodies.add(key, derived === undefined ? o : { ...o, mass: derived }, unit);
    if (shape) this.colliders.add(key, shape, o.orientation, o.collider, center);
    if (tagged) this.colliders.tagShape(key, tagged.type, tagged.parameters);
    if (derived !== undefined && o.density === undefined) this.trackMaterialDensity(key, density!);
  }
  protected massDefaults(
    key: number,
    s: MassTuning<Vector3, Symmetric3>,
  ): MassTuning<Vector3, Symmetric3> {
    const shape = this.colliders.massGeometry(key)?.shape as
      Exclude<Shape3D, { kind: "half-space" }> | undefined;
    if (!shape && (s.density !== undefined || s.centerOfMass))
      throw new RangeError("Density and center require finite geometry");
    const mass =
        s.mass ??
        (s.density !== undefined
          ? materialParameters.density.parse(s.density) * massAtUnitDensity3D(shape!)
          : 1),
      unit = shape
        ? shape.kind === "compound" || shape.kind === "mesh" || shape.kind === "heightfield"
          ? unitAggregateMass(shape)
          : unitShapeMass3D(shape)
        : undefined,
      c = s.centerOfMass ?? unit?.center;
    return {
      mass,
      ...(c ? { centerOfMass: c } : {}),
      inertia:
        s.inertia ??
        (unit && c
          ? parallelAxis3D(
              unit.inertia.map((x) => x * mass) as unknown as Symmetric3,
              mass,
              Vector3.subtract(c, unit.center),
            )
          : mass),
    };
  }
  protected prepareMassEdit(key: number, p: MassTuning<Vector3, Symmetric3>): () => void {
    const i = this.bodies.row(key),
      im = this.bodies.data.fields.invMass[i]!,
      geo = this.colliders.massGeometry(key),
      shape = geo?.shape as Exclude<Shape3D, { kind: "half-space" }> | undefined,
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
          : materialParameters.density.parse(p.density) * massAtUnitDensity3D(shape!)),
      c = p.centerOfMass ?? old;
    checkVector(c, 3, "center of mass");
    const delta = Vector3.subtract(c, old),
      changed = delta.some((x) => x !== 0);
    let tensor = p.inertia;
    if (tensor === undefined) {
      const previous = this.bodies.localInertia(i),
        scaled = previous.map((x) => x * m * im) as unknown as Symmetric3;
      if (changed && shape) {
        const natural =
          shape.kind === "compound" || shape.kind === "mesh" || shape.kind === "heightfield"
            ? unitAggregateMass(shape).center
            : unitShapeMass3D(shape).center;
        const zero: Symmetric3 = [0, 0, 0, 0, 0, 0],
          prior = parallelAxis3D(zero, m, Vector3.subtract(old, natural)),
          shifted = parallelAxis3D(scaled, m, Vector3.subtract(c, natural));
        tensor = shifted.map((x, j) => x - prior[j]!) as unknown as Symmetric3;
      } else tensor = scaled;
    }
    const commit = this.bodies.prepareMass(i, m, tensor),
      geometry = changed ? this.colliders.prepareCenter(key, c) : undefined;
    return () => {
      commit();
      geometry?.();
      this.shiftMassCenter(key, delta);
    };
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
