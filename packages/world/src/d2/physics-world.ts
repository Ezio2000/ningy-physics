import { rigidContext, type WorldRestoration } from "../shared/snapshot.js";
import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import type { Vector2 } from "@ningy/physics-math";
import type { Shape2D } from "@ningy/physics-geometry";
import {
  MassProperties2D,
  Bodies2D,
  type BodyOptions2D,
  type BodyState2D,
} from "@ningy/physics-dynamics";
import { Colliders2D, type ColliderOptions } from "@ningy/physics-collision";
import { solveContacts2D, type SolverSettings } from "@ningy/physics-solver";
import type { ContactBatch } from "@ningy/physics-constraints";
import { PhysicsWorld } from "../shared/physics-world.js";
import type { WorldOptions } from "../shared/world-config.js";

export interface BodyDefinition2D extends BodyOptions2D {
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
    );
    super([0, -9.81], options, context.ecs, 2, context.algorithmState);
    this.bodies = context.bodies;
    this.colliders = context.colliders;
    this.contactSolver = context.solver;
    if (context.raw)
      this.restoreRuntime(context.raw, (entries) => restore?.extensions?.(this, entries));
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
    const shape = o.shape;
    const unitInertia =
      shape?.kind === "box"
        ? MassProperties2D.box(shape.halfExtents, 1).inertia
        : shape?.kind === "circle"
          ? MassProperties2D.circle(shape.radius, 1).inertia
          : 1;
    this.bodies.add(key, o, unitInertia);
    if (o.shape) this.colliders.add(key, o.shape, o.angle, o.collider);
  }
  protected solve(batch: ContactBatch, settings: SolverSettings, dtRatio: number): void {
    this.contactSolver(this.bodies, batch, settings, dtRatio);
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
