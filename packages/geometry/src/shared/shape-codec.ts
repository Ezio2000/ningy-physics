import { stateRecord, stateArray } from "@ningy/physics-core";
import { type Vector2, type Vector3 } from "@ningy/physics-math";
import { circle, sphere } from "./shapes.js";
import { box2D, box3D } from "./oriented-box.js";
import {
  capsule2D,
  capsule3D,
  cylinder,
  cone,
  triangle3D,
  type ConvexShape2D,
  type ConvexShape3D,
} from "./convex.js";
import { convexHull2D } from "../d2/polygon.js";
import { indexedConvexPolyhedron } from "../d3/hull.js";
function scalar(s: Record<string, unknown>, key: string): number {
  const x = s[key];
  if (typeof x !== "number") throw new TypeError("Invalid shape " + key);
  return x;
}
export function decodeConvex2D(value: unknown): ConvexShape2D {
  const s = stateRecord(value);
  switch (s.kind) {
    case "circle":
      return circle(scalar(s, "radius"));
    case "box":
      return box2D(stateArray(s.halfExtents) as Vector2);
    case "capsule":
      return capsule2D(scalar(s, "radius"), scalar(s, "halfSegment"));
    case "polygon":
      return convexHull2D(stateArray(s.vertices) as readonly Vector2[]);
    default:
      throw new RangeError("Unknown planar convex shape");
  }
}
export function decodeConvex3D(value: unknown): ConvexShape3D {
  const s = stateRecord(value);
  switch (s.kind) {
    case "sphere":
      return sphere(scalar(s, "radius"));
    case "box":
      return box3D(stateArray(s.halfExtents) as Vector3);
    case "capsule":
      return capsule3D(scalar(s, "radius"), scalar(s, "halfSegment"));
    case "cylinder":
      return cylinder(scalar(s, "radius"), scalar(s, "halfHeight"));
    case "cone":
      return cone(scalar(s, "radius"), scalar(s, "halfHeight"));
    case "triangle": {
      const v = stateArray(s.vertices);
      if (v.length !== 3) throw new RangeError("Expected three triangle vertices");
      return triangle3D(v[0] as Vector3, v[1] as Vector3, v[2] as Vector3);
    }
    case "polyhedron":
      return indexedConvexPolyhedron(
        stateArray(s.vertices) as readonly Vector3[],
        stateArray(s.indices) as readonly number[],
      );
    default:
      throw new RangeError("Unknown spatial convex shape");
  }
}
