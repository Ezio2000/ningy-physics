import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { MassProperties3 } from "@ningy/physics-geometry";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  BoxShape,
  CapsuleShape,
  ConvexHullShape,
  ManifoldBuilder3,
  Pose3,
  type Shape3,
  SphereShape,
  collideConvexGjk,
  createDefaultDispatcher3,
} from "@ningy/physics-collision";

const settings = { speculativeDistance: 0.02, edgeAxisTolerance: 0.005 };
const dispatcher = createDefaultDispatcher3();

function pose(position: Vector3, rotation = new Quaternion()): Pose3 {
  const p = new Pose3();
  p.position.copy(position);
  p.rotation.copy(rotation);
  p.matrix.setFromQuaternion(rotation);
  return p;
}

function collide(a: Shape3, poseA: Pose3, b: Shape3, poseB: Pose3): ManifoldBuilder3 {
  const out = new ManifoldBuilder3();
  dispatcher.generate(a, poseA, b, poseB, settings, out);
  return out;
}

function point(out: ManifoldBuilder3, which: "A" | "B", k: number): Vector3 {
  return new Vector3().fromArray(which === "A" ? out.pointA : out.pointB, 3 * k);
}

function expectConsistent(out: ManifoldBuilder3): void {
  expect(out.normal.length()).toBeCloseTo(1, 9);
  for (let k = 0; k < out.count; k++) {
    const d = point(out, "B", k)
      .sub(point(out, "A", k))
      .dot(out.normal);
    expect(d).toBeCloseTo(out.separation[k]!, 9);
  }
}

/** Hull with the same geometry as a box of half extents (x, y, z). */
function boxHull(x: number, y: number, z: number): ConvexHullShape {
  const points: number[] = [];
  for (const sx of [-1, 1])
    for (const sy of [-1, 1]) for (const sz of [-1, 1]) points.push(sx * x, sy * y, sz * z);
  return new ConvexHullShape(points);
}

/** Unit vector along (x, y, z). */
function unit(x: number, y: number, z: number): Vector3 {
  const v = new Vector3(x, y, z);
  v.normalize();
  return v;
}

/** Deterministic pseudo-random sequence (xorshift32). */
function random(seed: number): () => number {
  let state = seed >>> 0 || 1;
  return () => {
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    return (state >>> 0) / 4294967296;
  };
}

describe("ConvexHullShape", () => {
  it("validates input and matches box mass, bounds and rays", () => {
    expect(() => new ConvexHullShape([0, 0, 0, 1, 0, 0, 0, 1, 0])).toThrow(ValidationError);
    expect(() => new ConvexHullShape([0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0])).toThrow(
      ValidationError,
    );
    expect(() => new ConvexHullShape([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, Number.NaN])).toThrow(
      ValidationError,
    );
    const hull = boxHull(1, 0.5, 0.25);
    const box = new BoxShape({ x: 1, y: 0.5, z: 0.25 });
    const a = hull.computeMassProperties(3, new MassProperties3());
    const b = box.computeMassProperties(3, new MassProperties3());
    expect(a.mass).toBeCloseTo(b.mass, 12);
    expect(a.inertia.m00).toBeCloseTo(b.inertia.m00, 12);
    const q = new Quaternion().setFromAxisAngle(unit(1, 2, 3), 0.7);
    const matrix = pose(new Vector3(), q).matrix;
    const boundsA = new Float64Array(6);
    const boundsB = new Float64Array(6);
    hull.computeAabb(new Vector3(1, 2, 3), matrix, boundsA, 0);
    box.computeAabb(new Vector3(1, 2, 3), matrix, boundsB, 0);
    for (let i = 0; i < 6; i++) expect(boundsA[i]).toBeCloseTo(boundsB[i]!, 12);
    const n = new Vector3();
    expect(hull.raycast(new Vector3(0, 5, 0), new Vector3(0, -1, 0), 10, n)).toBeCloseTo(4.5, 12);
    expect(n.y).toBe(1);
    // Vector-list input.
    const tetra = new ConvexHullShape([
      new Vector3(0, 0, 0),
      new Vector3(1, 0, 0),
      new Vector3(0, 1, 0),
      new Vector3(0, 0, 1),
    ]);
    expect(tetra.hull.faceCount).toBe(4);
  });
});

describe("hull contacts", () => {
  it("rests a hull box on a box like the dedicated box generator", () => {
    const ground = new BoxShape({ x: 5, y: 0.5, z: 5 });
    const cube = boxHull(0.5, 0.5, 0.5);
    const out = collide(
      ground,
      pose(new Vector3(0, -0.5, 0)),
      cube,
      pose(new Vector3(0.3, 0.49, 0.1)),
    );
    expect(out.count).toBe(4);
    expect(out.normal.y).toBeCloseTo(1, 12);
    for (let k = 0; k < 4; k++) expect(out.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(out);
    const reference = collide(
      ground,
      pose(new Vector3(0, -0.5, 0)),
      new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }),
      pose(new Vector3(0.3, 0.49, 0.1)),
    );
    expect(reference.count).toBe(4);
    const sortedSeparations = (m: ManifoldBuilder3) =>
      [...m.separation.subarray(0, m.count)].sort();
    expect(sortedSeparations(out)).toEqual(sortedSeparations(reference));
  });

  it("agrees with box–box on random overlapping poses", () => {
    const next = random(3);
    const box = new BoxShape({ x: 0.6, y: 0.4, z: 0.3 });
    const hull = boxHull(0.6, 0.4, 0.3);
    let compared = 0;
    for (let trial = 0; trial < 200; trial++) {
      const qa = new Quaternion().setFromAxisAngle(
        unit(next() - 0.5, next() - 0.5, next() - 0.5),
        next() * 3,
      );
      const qb = new Quaternion().setFromAxisAngle(
        unit(next() - 0.5, next() - 0.5, next() - 0.5),
        next() * 3,
      );
      const pa = pose(new Vector3(), qa);
      const pb = pose(new Vector3(next() - 0.5, next() - 0.5, next() - 0.5).scale(1.6), qb);
      const expected = collide(box, pa, box, pb);
      const actual = collide(hull, pa, hull, pb);
      expect(actual.count > 0).toBe(expected.count > 0);
      if (expected.count === 0) continue;
      compared++;
      expectConsistent(actual);
      // Same deepest separation along the same normal.
      const deepest = (m: ManifoldBuilder3) => Math.min(...m.separation.subarray(0, m.count));
      expect(deepest(actual)).toBeCloseTo(deepest(expected), 6);
      expect(Math.abs(actual.normal.dot(expected.normal))).toBeCloseTo(1, 6);
    }
    expect(compared).toBeGreaterThan(50);
  });

  it("finds edge–edge contacts of crossed wedges", () => {
    // Two triangular prisms meeting edge to edge at right angles.
    const wedge = new ConvexHullShape(
      [-1, 0, -0.5, 1, 0, -0.5, 0, 0.5, -0.5, -1, 0, 0.5, 1, 0, 0.5, 0, 0.5, 0.5].map((v, i) =>
        i % 3 === 2 ? v * 4 : v,
      ),
    );
    const below = pose(new Vector3(0, 0, 0));
    const turned = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI / 2);
    const flipped = new Quaternion()
      .setFromAxisAngle(new Vector3(1, 0, 0), Math.PI)
      .multiply(turned);
    const above = pose(new Vector3(0, 0.99, 0), flipped);
    const out = collide(wedge, below, wedge, above);
    expect(out.count).toBe(1);
    expect(out.normal.y).toBeCloseTo(1, 9);
    expect(out.separation[0]).toBeCloseTo(-0.01, 9);
    expectConsistent(out);
  });

  it("contacts spheres from outside faces, edges and inside", () => {
    const hull = boxHull(1, 1, 1);
    const sphere = new SphereShape(0.5);
    const face = collide(sphere, pose(new Vector3(0, 1.4, 0)), hull, pose(new Vector3()));
    expect(face.count).toBe(1);
    expect(face.normal.y).toBeCloseTo(-1, 12);
    expect(face.separation[0]).toBeCloseTo(-0.1, 12);
    expectConsistent(face);
    const edge = collide(sphere, pose(new Vector3(1.3, 1.3, 0)), hull, pose(new Vector3()));
    expect(edge.separation[0]).toBeCloseTo(0.3 * Math.SQRT2 - 0.5, 9);
    expect(edge.normal.x).toBeCloseTo(-Math.SQRT1_2, 9);
    expectConsistent(edge);
    const inside = collide(sphere, pose(new Vector3(0, 0.8, 0)), hull, pose(new Vector3()));
    expect(inside.separation[0]).toBeCloseTo(-0.7, 12);
    expectConsistent(inside);
    expect(collide(sphere, pose(new Vector3(0, 1.6, 0)), hull, pose(new Vector3())).count).toBe(0);
  });

  it("rests a capsule on its side with two points and touches its end with one", () => {
    const hull = boxHull(2, 0.5, 2);
    const capsule = new CapsuleShape(0.5, 0.25);
    const lying = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2);
    const side = collide(capsule, pose(new Vector3(0, 0.74, 0), lying), hull, pose(new Vector3()));
    expect(side.count).toBe(2);
    expect(side.normal.y).toBeCloseTo(-1, 12);
    for (let k = 0; k < 2; k++) expect(side.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(side);
    const standing = collide(capsule, pose(new Vector3(0, 1.24, 0)), hull, pose(new Vector3()));
    expect(standing.count).toBe(1);
    expect(standing.separation[0]).toBeCloseTo(-0.01, 9);
    expectConsistent(standing);
    // Core segment sunk into the hull: EPA.
    const sunk = collide(capsule, pose(new Vector3(0, 0.3, 0), lying), hull, pose(new Vector3()));
    expect(sunk.count).toBe(2);
    for (let k = 0; k < 2; k++) expect(sunk.separation[k]).toBeCloseTo(-0.45, 9);
    expectConsistent(sunk);
  });

  it("offers a single-point GJK/EPA generator for custom shapes", () => {
    const a = boxHull(1, 1, 1);
    const b = new SphereShape(0.5);
    const out = new ManifoldBuilder3();
    collideConvexGjk(a, pose(new Vector3()), b, pose(new Vector3(0, 1.45, 0)), settings, out);
    expect(out.count).toBe(1);
    expect(out.separation[0]).toBeCloseTo(-0.05, 9);
    expect(out.normal.y).toBeCloseTo(1, 9);
    expectConsistent(out);
    out.reset();
    collideConvexGjk(a, pose(new Vector3()), b, pose(new Vector3(0.2, 0.9, 0)), settings, out);
    expect(out.separation[0]).toBeCloseTo(-0.6, 9);
    expectConsistent(out);
  });
});
