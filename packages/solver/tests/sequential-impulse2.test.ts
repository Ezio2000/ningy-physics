import { describe, expect, it } from "vitest";
import { type Entity, HandleTable } from "@ningy/physics-core";
import { Vector2 } from "@ningy/physics-math";
import { MassProperties2 } from "@ningy/physics-geometry";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_STATIC,
  RigidBodyStore2,
  integrateVelocities2,
} from "@ningy/physics-dynamics";
import {
  ColliderStore2,
  ContactManager2,
  PolygonShape2,
  type Shape2,
  TreeBroadPhase,
  createDefaultDispatcher2,
} from "@ningy/physics-collision";
import { ContactConstraintStore2, prepareContactConstraints2 } from "@ningy/physics-constraints";
import { type ContactSolverSettings, SequentialImpulseSolver2 } from "@ningy/physics-solver";

const BASE: ContactSolverSettings = {
  velocityIterations: 1,
  positionIterations: 0,
  baumgarte: 0.2,
  penetrationSlop: 0.005,
  maxCorrection: 0.2,
  restitutionThreshold: 1,
  frictionModel: "cone",
  blockSolving: true,
};

/** Builds the constraints of a single 2D step without the world facade. */
class Harness2 {
  readonly entities = new HandleTable<"entity">();
  readonly bodies = new RigidBodyStore2();
  readonly colliders = new ColliderStore2();
  readonly broadPhase = new TreeBroadPhase({ dimension: 2, margin: 0.1 });
  readonly manager = new ContactManager2(
    this.colliders,
    this.broadPhase,
    createDefaultDispatcher2(),
  );
  readonly constraints = new ContactConstraintStore2();
  readonly solver = new SequentialImpulseSolver2();

  add(shape: Shape2, type: number, position: Vector2, velocity?: Vector2): Entity {
    const entity = this.entities.allocate();
    this.bodies.insert(
      entity,
      { type, position, ...(velocity ? { linearVelocity: velocity } : {}) },
      0,
    );
    this.colliders.insert(
      entity,
      { body: entity, shape, density: 1, friction: 0.5, restitution: 0 },
      0,
    );
    const bodyRow = this.bodies.rowOf(entity);
    const row = this.colliders.rowOf(entity);
    this.bodies.setMassProperties(bodyRow, shape.computeMassProperties(1, new MassProperties2()));
    this.colliders.columns.bodyRow[row] = bodyRow;
    this.colliders.updatePose(row, this.bodies.columns);
    this.colliders.columns.proxy[row] = this.broadPhase.createProxy(
      this.colliders.columns.aabb,
      row * 6,
      entity,
    );
    return entity;
  }

  /** Detects contacts and solves velocities once with the given settings. */
  solve(dt: number, settings: ContactSolverSettings): void {
    const { bodies, colliders } = this;
    this.manager.findNewPairs((a, b) => {
      const ba = colliders.columns.bodyRow[a]!;
      const bb = colliders.columns.bodyRow[b]!;
      return ba !== bb && (bodies.isDynamic(ba) || bodies.isDynamic(bb));
    });
    this.manager.collide({
      speculativeDistance: 0.02,
      edgeAxisTolerance: 0.005,
      contactMatchDistance: 0.05,
      frictionCombine: "geometric-mean",
      restitutionCombine: "maximum",
      isActive: () => true,
    });
    integrateVelocities2(bodies, new Vector2(), dt);
    prepareContactConstraints2(
      this.constraints,
      this.manager.contacts,
      colliders,
      bodies.columns,
      (row) =>
        bodies.columns.type[row] === BODY_DYNAMIC &&
        (bodies.columns.flags[row]! & BODY_AWAKE) !== 0,
      1,
    );
    this.solver.solveVelocities(this.constraints, bodies.columns, 1 / dt, settings);
  }
}

function landFlatBox(blockSolving: boolean) {
  const h = new Harness2();
  h.add(PolygonShape2.box(5, 0.5), BODY_STATIC, new Vector2(0, -0.5));
  const box = h.add(
    PolygonShape2.box(0.5, 0.5),
    BODY_DYNAMIC,
    new Vector2(0, 0.5),
    new Vector2(0, -1),
  );
  h.solve(1 / 60, { ...BASE, blockSolving });
  const row = h.bodies.rowOf(box);
  const k = h.constraints.columns;
  return {
    pointCount: k.pointCount[0]!,
    isBlock: k.isBlock[0]!,
    impulses: [k.normalImpulse[0]!, k.normalImpulse[1]!],
    vy: h.bodies.columns.linearVelocity[row * 2 + 1]!,
    w: h.bodies.columns.angularVelocity[row]!,
  };
}

describe("SequentialImpulseSolver2", () => {
  it("solves a two-point normal block exactly in one iteration", () => {
    const block = landFlatBox(true);
    expect(block.pointCount).toBe(2);
    expect(block.isBlock).toBe(1);
    // Unit box, m = 1: each point carries half of the momentum m·|v| = 1.
    expect(block.impulses[0]).toBeCloseTo(0.5, 12);
    expect(block.impulses[1]).toBeCloseTo(0.5, 12);
    expect(block.vy).toBeCloseTo(0, 12);
    expect(block.w).toBeCloseTo(0, 12);
  });

  it("leaves ordering-induced spin when points are swept sequentially", () => {
    const sequential = landFlatBox(false);
    // First point alone: λ₁ = 1 / k₁₁ = 0.4 with k₁₁ = 1 + 6·0.25; the
    // second point then cannot cancel the induced spin within one sweep.
    expect(sequential.impulses[0]! + sequential.impulses[1]!).toBeGreaterThan(0);
    expect(Math.abs(sequential.w)).toBeGreaterThan(0.1);
  });
});
