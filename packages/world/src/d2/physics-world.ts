import type { WorldAlgorithms, WorldContactSolver } from "../shared/algorithms.js";
import type { Vector2 } from "@ningy/physics-math";
import type { Shape2D } from "@ningy/physics-geometry";
import { Bodies2D, type BodyOptions2D, type BodyState2D } from "@ningy/physics-dynamics";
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
  protected readonly bodies = this.entities.register(Bodies2D);
  protected readonly colliders: Colliders2D;
  private readonly contactSolver: WorldContactSolver<Bodies2D>;
  constructor(options: WorldOptions<Vector2> = {}, algorithms: WorldAlgorithms<Bodies2D> = {}) {
    super([0, -9.81], options);
    this.colliders = this.entities.register(Colliders2D, algorithms.broadPhase);
    this.contactSolver = algorithms.solveContacts ?? solveContacts2D;
  }
  protected insert(key: number, o: BodyDefinition2D): void {
    if (o.shape?.kind === "half-space" && o.type !== "static")
      throw new RangeError("A half-space requires a static body");
    if (o.collider && !o.shape) throw new RangeError("Collider options require a shape");
    const h = o.shape?.kind === "box" ? o.shape.halfExtents : undefined;
    this.bodies.add(
      key,
      o,
      h
        ? (h[0] * h[0] + h[1] * h[1]) / 3
        : o.shape?.kind === "circle"
          ? 0.5 * o.shape.radius ** 2
          : 1,
    );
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
