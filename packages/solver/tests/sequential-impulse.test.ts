import { describe, expect, it } from "vitest";
import { type Entity, HandleTable } from "@ningy/physics-core";
import { Vector3 } from "@ningy/physics-math";
import { MassProperties3 } from "@ningy/physics-geometry";
import {
  BODY_AWAKE,
  BODY_DYNAMIC,
  BODY_STATIC,
  RigidBodyStore3,
  clearForces3,
  integratePositions3,
  integrateVelocities3,
  updateWorldInertias3,
} from "@ningy/physics-dynamics";
import {
  BoxShape,
  ColliderStore3,
  ContactManager3,
  type Shape3,
  SphereShape,
  TreeBroadPhase,
  createDefaultDispatcher3,
} from "@ningy/physics-collision";
import {
  ContactConstraintStore3,
  prepareContactConstraints3,
  storeContactImpulses3,
} from "@ningy/physics-constraints";
import { type ContactSolverSettings, SequentialImpulseSolver3 } from "@ningy/physics-solver";

const SETTINGS: ContactSolverSettings = {
  velocityIterations: 10,
  positionIterations: 3,
  baumgarte: 0.2,
  penetrationSlop: 0.005,
  maxCorrection: 0.2,
  restitutionThreshold: 1,
  frictionModel: "cone",
  blockSolving: true,
};

/** Minimal step pipeline wiring the stores, contact manager and solver. */
class Harness {
  readonly entities = new HandleTable<"entity">();
  readonly bodies = new RigidBodyStore3();
  readonly colliders = new ColliderStore3();
  readonly broadPhase = new TreeBroadPhase({ margin: 0.1 });
  readonly manager = new ContactManager3(
    this.colliders,
    this.broadPhase,
    createDefaultDispatcher3(),
  );
  readonly constraints = new ContactConstraintStore3();
  readonly solver = new SequentialImpulseSolver3();
  gravity = new Vector3();

  add(
    shape: Shape3,
    type: number,
    position: Vector3,
    options: { velocity?: Vector3; density?: number; friction?: number; restitution?: number } = {},
  ): Entity {
    const entity = this.entities.allocate();
    this.bodies.insert(
      entity,
      { type, position, ...(options.velocity ? { linearVelocity: options.velocity } : {}) },
      0,
    );
    this.colliders.insert(
      entity,
      {
        body: entity,
        shape,
        density: options.density ?? 1,
        friction: options.friction ?? 0.5,
        restitution: options.restitution ?? 0,
      },
      0,
    );
    const bodyRow = this.bodies.rowOf(entity);
    const row = this.colliders.rowOf(entity);
    this.bodies.setMassProperties(
      bodyRow,
      shape.computeMassProperties(options.density ?? 1, new MassProperties3()),
    );
    this.colliders.columns.bodyRow[row] = bodyRow;
    this.colliders.updatePose(row, this.bodies.columns);
    this.colliders.columns.proxy[row] = this.broadPhase.createProxy(
      this.colliders.columns.aabb,
      row * 6,
      entity,
    );
    return entity;
  }

  step(dt: number): void {
    const { bodies, colliders } = this;
    for (let row = 0; row < colliders.size; row++) {
      colliders.updatePose(row, bodies.columns);
      this.broadPhase.moveProxy(colliders.columns.proxy[row]!, colliders.columns.aabb, row * 6);
    }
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
    integrateVelocities3(bodies, this.gravity, dt);
    const isSimulated = (row: number) =>
      bodies.columns.type[row] === BODY_DYNAMIC && (bodies.columns.flags[row]! & BODY_AWAKE) !== 0;
    prepareContactConstraints3(
      this.constraints,
      this.manager.contacts,
      colliders,
      bodies.columns,
      isSimulated,
      1,
    );
    this.solver.warmStart(this.constraints, bodies.columns);
    this.solver.solveVelocities(this.constraints, bodies.columns, 1 / dt, SETTINGS);
    this.solver.applyRestitution(this.constraints, bodies.columns, SETTINGS);
    storeContactImpulses3(this.constraints, this.manager.contacts);
    integratePositions3(bodies, dt);
    this.solver.solvePositions(this.constraints, bodies.columns, SETTINGS);
    updateWorldInertias3(bodies);
    clearForces3(bodies);
  }

  velocity(entity: Entity): Vector3 {
    return new Vector3().fromArray(
      this.bodies.columns.linearVelocity,
      this.bodies.rowOf(entity) * 3,
    );
  }

  position(entity: Entity): Vector3 {
    return new Vector3().fromArray(this.bodies.columns.position, this.bodies.rowOf(entity) * 3);
  }

  mass(entity: Entity): number {
    return this.bodies.columns.mass[this.bodies.rowOf(entity)]!;
  }
}

function collideHeadOn(restitution: number, densityB: number) {
  const h = new Harness();
  const sphere = new SphereShape(0.5);
  const a = h.add(sphere, BODY_DYNAMIC, new Vector3(-1, 0, 0), {
    velocity: new Vector3(3, 0, 0),
    restitution,
  });
  const b = h.add(sphere, BODY_DYNAMIC, new Vector3(1, 0, 0), {
    velocity: new Vector3(-1, 0, 0),
    restitution,
    density: densityB,
  });
  const before = h.mass(a) * 3 + h.mass(b) * -1;
  for (let i = 0; i < 120; i++) h.step(1 / 120);
  return { h, a, b, before };
}

describe("SequentialImpulseSolver3", () => {
  it("exchanges momentum elastically with the analytic result", () => {
    const { h, a, b, before } = collideHeadOn(1, 3);
    const m1 = h.mass(a);
    const m2 = h.mass(b);
    const after = m1 * h.velocity(a).x + m2 * h.velocity(b).x;
    expect(after).toBeCloseTo(before, 9);
    const v1 = ((m1 - m2) * 3 + 2 * m2 * -1) / (m1 + m2);
    const v2 = ((m2 - m1) * -1 + 2 * m1 * 3) / (m1 + m2);
    expect(h.velocity(a).x).toBeCloseTo(v1, 2);
    expect(h.velocity(b).x).toBeCloseTo(v2, 2);
  });

  it("makes bodies move together after a perfectly inelastic collision", () => {
    const { h, a, b, before } = collideHeadOn(0, 1);
    const common = before / (h.mass(a) + h.mass(b));
    expect(h.velocity(a).x).toBeCloseTo(common, 6);
    expect(h.velocity(b).x).toBeCloseTo(common, 6);
  });

  it("brings a box to rest on static ground with bounded penetration", () => {
    const h = new Harness();
    h.gravity.set(0, -10, 0);
    h.add(new BoxShape(new Vector3(5, 0.5, 5)), BODY_STATIC, new Vector3(0, -0.5, 0));
    const box = h.add(
      new BoxShape(new Vector3(0.5, 0.5, 0.5)),
      BODY_DYNAMIC,
      new Vector3(0, 0.6, 0),
    );
    for (let i = 0; i < 180; i++) h.step(1 / 60);
    expect(h.velocity(box).length()).toBeLessThan(1e-3);
    expect(h.position(box).y).toBeGreaterThan(0.5 - 2 * SETTINGS.penetrationSlop);
    expect(h.position(box).y).toBeLessThan(0.5 + 0.02);
  });

  it("decelerates a sliding box at μg", () => {
    const h = new Harness();
    h.gravity.set(0, -10, 0);
    h.add(new BoxShape(new Vector3(50, 0.5, 5)), BODY_STATIC, new Vector3(0, -0.5, 0), {
      friction: 0.5,
    });
    const box = h.add(
      new BoxShape(new Vector3(0.5, 0.5, 0.5)),
      BODY_DYNAMIC,
      new Vector3(0, 0.5, 0),
      {
        velocity: new Vector3(5, 0, 0),
        friction: 0.5,
      },
    );
    for (let i = 0; i < 180; i++) h.step(1 / 60);
    // Stopping distance v²/(2μg) = 25 / 10 = 2.5 m.
    expect(h.velocity(box).length()).toBeLessThan(1e-3);
    expect(h.position(box).x).toBeGreaterThan(2.5 * 0.97);
    expect(h.position(box).x).toBeLessThan(2.5 * 1.03);
  });
});
