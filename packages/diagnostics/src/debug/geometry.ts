import {
  Transform3D,
  Vector3,
  orthonormalBasis,
  rotateVector,
  type Vector3 as Vec,
} from "@ningy/physics-math";
import { transformedBounds, type Aabb, type Shape2D, type Shape3D } from "@ningy/physics-geometry";
import type { BodyId, PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";
import { integer, positive } from "@ningy/physics-core";
export type DebugLayer =
  | "shape"
  | "bounds"
  | "bvh"
  | "center"
  | "velocity"
  | "force"
  | "contact"
  | "impulse"
  | "joint"
  | "island";
export interface DebugSegment {
  readonly layer: DebugLayer;
  readonly a: Vec;
  readonly b: Vec;
  readonly body?: BodyId;
  readonly island?: number;
}
export interface DebugOptions {
  readonly layers?: readonly DebugLayer[];
  readonly segments?: number;
  readonly vectorScale?: number;
  readonly planeExtent?: number;
}
const zero: Vec = [0, 0, 0],
  axes: readonly Vec[] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
const v3 = (v: readonly number[]): Vec => [v[0]!, v[1]!, v[2] ?? 0];
type Line = (a: Vec, b: Vec) => void;
function edges(points: readonly Vec[], closed: boolean, fn: Line): void {
  for (let i = 1; i < points.length; i++) fn(points[i - 1]!, points[i]!);
  if (closed && points.length) fn(points[points.length - 1]!, points[0]!);
}
function cube(lo: Vec, hi: Vec, dimension: number, fn: Line): void {
  const v = Array.from(
    { length: 1 << dimension },
    (_, i) => [i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1], i & 4 ? hi[2] : lo[2]] as Vec,
  );
  v.forEach((a, i) => {
    for (let k = 0; k < dimension; k++) if (!(i & (1 << k))) fn(a, v[i | (1 << k)]!);
  });
}
function box(b: Aabb, dimension: number, fn: Line): void {
  cube([b.minX, b.minY, b.minZ], [b.maxX, b.maxY, b.maxZ], dimension, fn);
}
function arc(
  count: number,
  r: number,
  origin: Vec,
  u: Vec,
  v: Vec,
  line: Line,
  start = 0,
  end = Math.PI * 2,
): void {
  const point = (t: number) =>
    Vector3.add(
      origin,
      Vector3.add(Vector3.scale(u, r * Math.cos(t)), Vector3.scale(v, r * Math.sin(t))),
    );
  let a = point(start);
  for (let i = 1; i <= count; i++) {
    const b = point(start + ((end - start) * i) / count);
    line(a, b);
    a = b;
  }
}
function draw(
  shape: Shape2D | Shape3D,
  pose: Transform3D,
  dimension: number,
  count: number,
  extent: number,
  fn: Line,
): void {
  const line: Line = (a, b) => fn(Transform3D.point(pose, a), Transform3D.point(pose, b));
  switch (shape.kind) {
    case "compound":
      for (const leaf of shape.leaves)
        draw(leaf.shape, Transform3D.compose(pose, leaf.transform), dimension, count, extent, fn);
      break;
    case "mesh":
    case "heightfield":
      for (let i = 0; i < shape.triangleCount; i++) edges(shape.triangle(i), true, line);
      break;
    case "triangle":
    case "polygon":
      edges(shape.vertices.map(v3), true, line);
      break;
    case "polyhedron": {
      const used = new Set<string>();
      for (let i = 0; i < shape.indices.length; i += 3)
        for (let j = 0; j < 3; j++) {
          const a = shape.indices[i + j]!,
            b = shape.indices[i + ((j + 1) % 3)]!,
            k = Math.min(a, b) + "/" + Math.max(a, b);
          if (!used.has(k)) {
            line(shape.vertices[a]!, shape.vertices[b]!);
            used.add(k);
          }
        }
      break;
    }
    case "box": {
      const h = v3(shape.halfExtents);
      cube(Vector3.scale(h, -1), h, dimension, line);
      break;
    }
    case "half-space": {
      const n = v3(shape.normal),
        [u, v] = dimension === 2 ? [[n[1], -n[0], 0] as Vec, zero] : orthonormalBasis(n);
      line(Vector3.scale(u, -extent), Vector3.scale(u, extent));
      if (dimension === 3) {
        line(Vector3.scale(v, -extent), Vector3.scale(v, extent));
        const corners = [
          [-1, -1],
          [1, -1],
          [1, 1],
          [-1, 1],
        ].map(([x, z]) =>
          Vector3.add(Vector3.scale(u, x! * extent), Vector3.scale(v, z! * extent)),
        );
        edges(corners, true, line);
      }
      break;
    }
    case "circle":
    case "sphere":
      arc(count, shape.radius, zero, axes[0]!, axes[1]!, line);
      if (dimension === 3) {
        arc(count, shape.radius, zero, axes[0]!, axes[2]!, line);
        arc(count, shape.radius, zero, axes[1]!, axes[2]!, line);
      }
      break;
    case "capsule": {
      const r = shape.radius,
        h = shape.halfSegment;
      for (const u of dimension === 2 ? [axes[0]!] : [axes[0]!, axes[2]!]) {
        arc(count / 2, r, [0, h, 0], u, axes[1]!, line, 0, Math.PI);
        arc(count / 2, r, [0, -h, 0], u, axes[1]!, line, Math.PI, 2 * Math.PI);
        for (const sign of [-1, 1]) {
          const offset = Vector3.scale(u, sign * r);
          line(Vector3.add(offset, [0, h, 0]), Vector3.add(offset, [0, -h, 0]));
        }
      }
      if (dimension === 3) {
        arc(count, r, [0, h, 0], axes[0]!, axes[2]!, line);
        arc(count, r, [0, -h, 0], axes[0]!, axes[2]!, line);
      }
      break;
    }
    case "cone":
    case "cylinder": {
      const r = shape.radius,
        h = shape.halfHeight;
      arc(count, r, [0, -h, 0], axes[0]!, axes[2]!, line);
      if (shape.kind === "cylinder") arc(count, r, [0, h, 0], axes[0]!, axes[2]!, line);
      for (let i = 0; i < 4; i++) {
        const x = r * Math.cos((i * Math.PI) / 2),
          z = r * Math.sin((i * Math.PI) / 2);
        line([x, -h, z], shape.kind === "cylinder" ? [x, h, z] : [0, h, 0]);
      }
      break;
    }
  }
}
/** Stream world-coordinate geometry without a canvas, renderer or intermediate command buffer. */
export function visitDebugGeometry(
  world: PhysicsWorld2D | PhysicsWorld3D,
  visit: (line: DebugSegment) => void,
  options: DebugOptions = {},
): void {
  const layers = new Set(options.layers ?? ["shape"]),
    count = 2 * Math.ceil(integer(options.segments ?? 24, 4, 512, "circle segments") / 2),
    scale = positive(options.vectorScale ?? 1, "vector scale"),
    extent = positive(options.planeExtent ?? 10, "plane extent"),
    dimension = world.effectiveSettings.gravity.length;
  const emit =
    (layer: DebugLayer, body?: BodyId, island?: number): Line =>
    (a, b) =>
      visit({
        layer,
        a,
        b,
        ...(body ? { body } : {}),
        ...(island === undefined ? {} : { island }),
      });
  if (layers.has("shape") || layers.has("bounds") || layers.has("bvh"))
    for (const c of world.inspectColliders()) {
      if (layers.has("shape"))
        draw(c.shape, c.pose, dimension, count, extent, emit("shape", c.body));
      if (layers.has("bounds") && c.bounds) box(c.bounds, dimension, emit("bounds", c.body));
      if (layers.has("bvh")) {
        const line = emit("bvh", c.body);
        const tree = (shape: Shape3D | Shape2D, p: Transform3D) => {
          if (shape.kind === "mesh" || shape.kind === "compound")
            shape.nodes((bounds) => box(transformedBounds(bounds, p), dimension, line));
        };
        tree(c.shape, c.pose);
        if (c.shape.kind === "compound")
          for (const leaf of c.shape.leaves)
            tree(leaf.shape, Transform3D.compose(c.pose, leaf.transform));
      }
    }
  if (layers.has("bvh"))
    for (const node of world.inspectBroadPhase()) box(node.bounds, dimension, emit("bvh"));
  if (layers.has("center") || layers.has("velocity") || layers.has("force"))
    for (const id of world.getBodyIds()) {
      const s = world.getBody(id),
        p = v3(s.position);
      if (layers.has("center"))
        for (let i = 0; i < dimension; i++) {
          const delta = Vector3.scale(axes[i]!, 0.07);
          emit("center", id)(Vector3.subtract(p, delta), Vector3.add(p, delta));
        }
      if (layers.has("velocity"))
        emit("velocity", id)(p, Vector3.add(p, Vector3.scale(v3(s.velocity), scale)));
      if (layers.has("force"))
        emit("force", id)(p, Vector3.add(p, Vector3.scale(v3(world.getBodyForce(id)), scale)));
    }
  if (layers.has("contact") || layers.has("impulse"))
    for (const c of world.getContacts()) {
      const a = v3(c.pointA),
        b = v3(c.pointB),
        n = v3(c.normal);
      if (layers.has("contact")) {
        emit("contact", c.a)(a, b);
        emit("contact", c.a)(b, Vector3.add(b, Vector3.scale(n, 0.22)));
      }
      if (layers.has("impulse"))
        emit("impulse", c.a)(b, Vector3.add(b, Vector3.scale(n, c.normalImpulse * scale)));
    }
  if (layers.has("joint"))
    for (const joint of world.inspectJoints()) {
      const line = emit("joint", joint.a);
      line(joint.frameA.position, joint.frameB.position);
      for (const frame of [joint.frameA, joint.frameB])
        for (const axis of axes.slice(0, dimension))
          line(
            frame.position,
            Vector3.add(frame.position, Vector3.scale(rotateVector(frame.orientation, axis), 0.25)),
          );
    }
  if (layers.has("island"))
    world.getIslands().forEach((island, index) => {
      const positions = island.bodies.map((id) => v3(world.getBody(id).position)),
        center = Vector3.scale(positions.reduce(Vector3.add, zero), 1 / positions.length);
      positions.forEach((p, i) => emit("island", island.bodies[i], index)(p, center));
    });
}
