import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import type { Vector3, Symmetric3 } from "@ningy/physics-math";
import type { Shape3D } from "@ningy/physics-geometry";
import { Bodies3D, type BodyOptions3D, type BodyState3D } from "@ningy/physics-dynamics";
import { Colliders3D, type ColliderOptions } from "@ningy/physics-collision";
import {
  solveContacts3D,
  coupleParticleContacts,
  type ParticleContactBatch,
  type ParticleSurface,
  type SolverSettings,
} from "@ningy/physics-solver";
import type { ContactBatch } from "@ningy/physics-constraints";
import { PhysicsWorld } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition3D extends BodyOptions3D {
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
    );
    super([0, -9.81, 0], options, context.ecs, 3, context.algorithmState);
    this.bodies = context.bodies;
    this.colliders = context.colliders;
    this.contactSolver = context.solver;
    if (context.raw)
      this.restoreRuntime(context.raw, (entries) => restore?.extensions?.(this, entries));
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
  protected insert(key: number, o: BodyDefinition3D): void {
    if (o.shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const h = o.shape?.kind === "box" ? o.shape.halfExtents : undefined;
    this.bodies.add(
      key,
      o,
      h
        ? ([
            (h[1] ** 2 + h[2] ** 2) / 3,
            (h[0] ** 2 + h[2] ** 2) / 3,
            (h[0] ** 2 + h[1] ** 2) / 3,
            0,
            0,
            0,
          ] as const)
        : o.shape?.kind === "sphere"
          ? 0.4 * o.shape.radius ** 2
          : 1,
    );
    if (o.shape) this.colliders.add(key, o.shape, o.orientation, o.collider);
  }
  protected solve(batch: ContactBatch, settings: SolverSettings, dtRatio: number): void {
    this.contactSolver(this.bodies, batch, settings, dtRatio);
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
