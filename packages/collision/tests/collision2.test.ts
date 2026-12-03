import { describe, expect, it } from "vitest";
import { HandleTable } from "@ningy/physics-core";
import { Vector2 } from "@ningy/physics-math";
import {
  type BodyPoses2,
  CapsuleShape2,
  CircleShape2,
  ColliderStore2,
  ContactManager2,
  ManifoldBuilder2,
  PolygonShape2,
  Pose2,
  type Shape2,
  TreeBroadPhase,
  createDefaultDispatcher2,
  raycastColliders2,
} from "@ningy/physics-collision";

const settings = { speculativeDistance: 0.02, edgeAxisTolerance: 0 };
const dispatcher = createDefaultDispatcher2();

function pose(x: number, y: number, angle = 0): Pose2 {
  const p = new Pose2();
  p.position.set(x, y);
  p.cos = Math.cos(angle);
  p.sin = Math.sin(angle);
  return p;
}

function collide(a: Shape2, poseA: Pose2, b: Shape2, poseB: Pose2): ManifoldBuilder2 {
  const out = new ManifoldBuilder2();
  dispatcher.generate(a, poseA, b, poseB, settings, out);
  return out;
}

function expectConsistent(out: ManifoldBuilder2): void {
  expect(out.normal.length()).toBeCloseTo(1, 9);
  for (let k = 0; k < out.count; k++) {
    const d =
      (out.pointB[2 * k]! - out.pointA[2 * k]!) * out.normal.x +
      (out.pointB[2 * k + 1]! - out.pointA[2 * k + 1]!) * out.normal.y;
    expect(d).toBeCloseTo(out.separation[k]!, 9);
  }
}

const up = new Vector2(0, 1);

describe("2D contact generation", () => {
  it("handles circle pairs", () => {
    const circle = new CircleShape2(0.5);
    const out = collide(circle, pose(0, 0), circle, pose(0.9, 0));
    expect(out.count).toBe(1);
    expect(out.separation[0]).toBeCloseTo(-0.1, 12);
    expect(out.normal.equals(new Vector2(1, 0))).toBe(true);
    expectConsistent(out);
    expect(collide(circle, pose(0, 0), circle, pose(1.05, 0)).count).toBe(0);
  });

  it("classifies face, vertex and interior regions of polygon–circle", () => {
    const box = PolygonShape2.box(1, 0.5);
    const circle = new CircleShape2(0.25);
    const face = collide(box, pose(0, 0), circle, pose(0.3, 0.7));
    expect(face.normal.equals(up, 1e-12)).toBe(true);
    expect(face.separation[0]).toBeCloseTo(-0.05, 12);
    expectConsistent(face);
    const corner = collide(box, pose(0, 0), circle, pose(1.1, 0.6));
    expect(corner.normal.equals(new Vector2(1, 1).scale(Math.SQRT1_2), 1e-12)).toBe(true);
    expect(corner.separation[0]).toBeCloseTo(Math.SQRT2 * 0.1 - 0.25, 12);
    expectConsistent(corner);
    const inside = collide(box, pose(0, 0), circle, pose(0.2, 0.4));
    expect(inside.normal.equals(up, 1e-12)).toBe(true);
    expect(inside.separation[0]).toBeCloseTo(-0.1 - 0.25, 12);
    // Swapped order flips the manifold.
    const swapped = collide(circle, pose(0.3, 0.7), box, pose(0, 0));
    expect(swapped.normal.equals(new Vector2(0, -1), 1e-12)).toBe(true);
    expectConsistent(swapped);
  });

  it("produces two-point face manifolds for resting boxes with stable ids", () => {
    const ground = PolygonShape2.box(5, 0.5);
    const crate = PolygonShape2.box(0.5, 0.5);
    const out = collide(ground, pose(0, -0.5), crate, pose(0.3, 0.49));
    expect(out.count).toBe(2);
    expect(out.normal.equals(up, 1e-12)).toBe(true);
    for (let k = 0; k < 2; k++) expect(out.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(out);
    const moved = collide(ground, pose(0, -0.5), crate, pose(0.35, 0.495));
    expect(Array.from(moved.id).sort()).toEqual(Array.from(out.id).sort());
  });

  it("uses one point for a tilted box corner and rounded vertex contacts when separated", () => {
    const crate = PolygonShape2.box(0.5, 0.5);
    const tilted = collide(
      crate,
      pose(0, 0),
      crate,
      pose(0, 0.5 + Math.SQRT1_2 - 0.01, Math.PI / 4),
    );
    expect(tilted.count).toBe(1);
    expect(tilted.separation[0]).toBeCloseTo(-0.01, 9);
    expectConsistent(tilted);
    // Diagonal corners 0.01 apart: vertex–vertex with the diagonal normal.
    const gap = 0.01 / Math.SQRT2;
    const corners = collide(crate, pose(0, 0), crate, pose(1 + gap, 1 + gap));
    expect(corners.count).toBe(1);
    expect(corners.normal.equals(new Vector2(1, 1).scale(Math.SQRT1_2), 1e-9)).toBe(true);
    expect(corners.separation[0]).toBeCloseTo(0.01, 9);
  });

  it("treats capsules as rounded polygons", () => {
    const capsule = new CapsuleShape2(0.5, 0.25);
    const ground = PolygonShape2.box(5, 0.5);
    const lying = collide(ground, pose(0, -0.5), capsule, pose(0, 0.24, Math.PI / 2));
    expect(lying.count).toBe(2);
    expect(lying.normal.equals(up, 1e-12)).toBe(true);
    for (let k = 0; k < 2; k++) expect(lying.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(lying);
    const standing = collide(ground, pose(0, -0.5), capsule, pose(0, 0.74));
    expect(standing.count).toBe(1);
    expect(standing.separation[0]).toBeCloseTo(-0.01, 12);
    const parallel = collide(capsule, pose(0, 0), capsule, pose(0.45, 0.2));
    expect(parallel.count).toBe(2);
    expect(parallel.normal.equals(new Vector2(1, 0), 1e-12)).toBe(true);
    expectConsistent(parallel);
    const circle = collide(capsule, pose(0, 0), new CircleShape2(0.25), pose(0, 0.95));
    expect(circle.separation[0]).toBeCloseTo(-0.05, 12);
    expect(circle.normal.equals(up, 1e-12)).toBe(true);
  });

  it("collides collinear capsules end to end through their caps", () => {
    const capsule = new CapsuleShape2(1, 0.25);
    // Cores [−1, 1] and [1.6, 3.6]: a 0.1 gap, beyond the speculative distance.
    expect(collide(capsule, pose(0, 0), capsule, pose(0, 2.6)).count).toBe(0);
    const touching = collide(capsule, pose(0, 0), capsule, pose(0, 2.49));
    expect(touching.count).toBe(1);
    expect(touching.normal.equals(up, 1e-12)).toBe(true);
    expect(touching.separation[0]).toBeCloseTo(-0.01, 12);
    expectConsistent(touching);
    // The same along a tilted common line.
    const angle = 0.3;
    const dir = new Vector2(-Math.sin(angle), Math.cos(angle));
    const tilted = collide(
      capsule,
      pose(0, 0, angle),
      capsule,
      pose(dir.x * 2.49, dir.y * 2.49, angle),
    );
    expect(tilted.count).toBe(1);
    expect(tilted.normal.equals(dir, 1e-9)).toBe(true);
    expect(tilted.separation[0]).toBeCloseTo(-0.01, 9);
  });

  it("rejects degenerate polygons and builds hulls", () => {
    expect(
      () => new PolygonShape2([new Vector2(), new Vector2(1, 0), new Vector2(2, 0)]),
    ).toThrow();
    const triangle = new PolygonShape2([
      new Vector2(0, 0),
      new Vector2(1, 0),
      new Vector2(0.5, 1),
      new Vector2(0.5, 0.2),
    ]);
    expect(triangle.count).toBe(3);
  });
});

describe("ContactManager2 and ray casts", () => {
  function scene() {
    const entities = new HandleTable<"entity">();
    const colliders = new ColliderStore2();
    const broadPhase = new TreeBroadPhase({ dimension: 2 });
    const manager = new ContactManager2(colliders, broadPhase, createDefaultDispatcher2());
    const bodies: BodyPoses2 = {
      position: new Float64Array(32),
      rotation: new Float64Array(32),
      localCenter: new Float64Array(32),
    };
    let count = 0;
    const add = (shape: Shape2, x: number, y: number) => {
      const entity = entities.allocate();
      const body = count++;
      bodies.position[body * 2] = x;
      bodies.position[body * 2 + 1] = y;
      bodies.rotation[body * 2] = 1;
      colliders.insert(
        entity,
        { body: entity, shape, density: 1, friction: 0.4, restitution: 0 },
        0,
      );
      const row = colliders.rowOf(entity);
      colliders.columns.bodyRow[row] = body;
      colliders.updatePose(row, bodies);
      colliders.columns.proxy[row] = broadPhase.createProxy(
        colliders.columns.aabb,
        row * 6,
        entity,
      );
      return entity;
    };
    const step = () => {
      manager.findNewPairs(() => true);
      manager.collide({
        ...settings,
        contactMatchDistance: 0.05,
        frictionCombine: "geometric-mean",
        restitutionCombine: "maximum",
        isActive: () => true,
      });
    };
    return { colliders, broadPhase, manager, add, step };
  }

  it("creates touching contacts with events", () => {
    const s = scene();
    s.add(PolygonShape2.box(5, 0.5), 0, -0.5);
    s.add(new CircleShape2(0.5), 0, 0.49);
    s.step();
    expect(s.manager.contacts.size).toBe(1);
    expect(s.manager.beginEvents).toHaveLength(1);
    expect(s.manager.contacts.columns.pointCount[0]).toBe(1);
  });

  it("returns the closest ray hit", () => {
    const s = scene();
    const near = s.add(PolygonShape2.box(0.5, 0.5), 3, 0);
    s.add(new CapsuleShape2(0.5, 0.25), 6, 0);
    const hit = raycastColliders2(s.broadPhase, s.colliders, new Vector2(), new Vector2(1, 0), 100);
    expect(hit?.collider).toBe(near);
    expect(hit?.distance).toBeCloseTo(2.5, 12);
    expect(hit?.normal.equals(new Vector2(-1, 0), 1e-12)).toBe(true);
  });
});
