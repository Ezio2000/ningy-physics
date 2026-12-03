import {
  type StateCodecExtension,
  ValidationError,
  decodeState,
  encodeState,
} from "@ningy/physics-core";
import {
  BoxShape,
  CapsuleShape,
  CapsuleShape2,
  CircleShape2,
  ConvexHullShape,
  PolygonShape2,
  SphereShape,
} from "@ningy/physics-collision";
import { type PhysicsWorldState, checkWorldStateHeader } from "./world-state.js";

function record(data: unknown, path: string): Record<string, unknown> {
  if (typeof data !== "object" || data === null || Array.isArray(data)) {
    throw new ValidationError(path, "expected a shape description");
  }
  return data as Record<string, unknown>;
}

function number(data: Record<string, unknown>, key: string, path: string): number {
  const value = data[key];
  if (typeof value !== "number") throw new ValidationError(`${path}.${key}`, "expected a number");
  return value;
}

function floats(data: Record<string, unknown>, key: string, path: string): Float64Array {
  const value = data[key];
  if (!(value instanceof Float64Array)) {
    throw new ValidationError(`${path}.${key}`, "expected a Float64Array");
  }
  return value;
}

/**
 * Built-in 3D shapes. Hulls are stored as the points they were built from,
 * so decoding reproduces the identical hull (and contact order).
 * Constructors validate decoded parameters.
 */
export const SHAPE3_CODEC: StateCodecExtension = {
  tag: "shape3",
  matches: (value) =>
    value instanceof SphereShape ||
    value instanceof CapsuleShape ||
    value instanceof BoxShape ||
    value instanceof ConvexHullShape,
  encode: (value) => {
    if (value instanceof SphereShape) return { kind: "sphere", radius: value.radius };
    if (value instanceof CapsuleShape) {
      return { kind: "capsule", halfHeight: value.halfHeight, radius: value.radius };
    }
    if (value instanceof BoxShape) {
      const h = value.halfExtents;
      return { kind: "box", halfExtents: new Float64Array([h.x, h.y, h.z]) };
    }
    return { kind: "hull", points: (value as ConvexHullShape).points };
  },
  decode: (data) => {
    const d = record(data, "shape3");
    switch (d.kind) {
      case "sphere":
        return new SphereShape(number(d, "radius", "shape3"));
      case "capsule":
        return new CapsuleShape(number(d, "halfHeight", "shape3"), number(d, "radius", "shape3"));
      case "box": {
        const h = floats(d, "halfExtents", "shape3");
        if (h.length !== 3) throw new ValidationError("shape3.halfExtents", "expected 3 values");
        return new BoxShape({ x: h[0]!, y: h[1]!, z: h[2]! });
      }
      case "hull": {
        const points = floats(d, "points", "shape3");
        if (points.length % 3 !== 0)
          throw new ValidationError("shape3.points", "expected xyz triples");
        return new ConvexHullShape(points);
      }
      default:
        throw new ValidationError("shape3.kind", `unknown shape "${String(d.kind)}"`);
    }
  },
};

/** Built-in 2D shapes; polygons rebuild identically from their own vertices. */
export const SHAPE2_CODEC: StateCodecExtension = {
  tag: "shape2",
  matches: (value) =>
    value instanceof CircleShape2 ||
    value instanceof CapsuleShape2 ||
    value instanceof PolygonShape2,
  encode: (value) => {
    if (value instanceof CircleShape2) return { kind: "circle", radius: value.radius };
    if (value instanceof CapsuleShape2) {
      return { kind: "capsule", halfHeight: value.halfHeight, radius: value.radius };
    }
    const polygon = value as PolygonShape2;
    return { kind: "polygon", vertices: polygon.vertices.slice(0, polygon.count * 2) };
  },
  decode: (data) => {
    const d = record(data, "shape2");
    switch (d.kind) {
      case "circle":
        return new CircleShape2(number(d, "radius", "shape2"));
      case "capsule":
        return new CapsuleShape2(number(d, "halfHeight", "shape2"), number(d, "radius", "shape2"));
      case "polygon": {
        const v = floats(d, "vertices", "shape2");
        if (v.length % 2 !== 0) throw new ValidationError("shape2.vertices", "expected xy pairs");
        const points: { x: number; y: number }[] = [];
        for (let i = 0; i < v.length; i += 2) points.push({ x: v[i]!, y: v[i + 1]! });
        return new PolygonShape2(points);
      }
      default:
        throw new ValidationError("shape2.kind", `unknown shape "${String(d.kind)}"`);
    }
  },
};

/**
 * Encodes world state to bytes (see `encodeState`). Built-in shapes are
 * supported; pass codecs for custom shape types and for classes held in
 * extension or object-component state.
 */
export function encodeWorldState(
  state: PhysicsWorldState,
  extensions: readonly StateCodecExtension[] = [],
): Uint8Array {
  return encodeState(state, [SHAPE3_CODEC, SHAPE2_CODEC, ...extensions]);
}

/**
 * Decodes bytes from {@link encodeWorldState}. The result is untrusted:
 * `loadState` checks it and keeps the world unchanged if it is invalid.
 */
export function decodeWorldState(
  bytes: Uint8Array,
  dimension: 2 | 3,
  extensions: readonly StateCodecExtension[] = [],
): PhysicsWorldState {
  const state = decodeState(bytes, [SHAPE3_CODEC, SHAPE2_CODEC, ...extensions]);
  return checkWorldStateHeader(state, dimension);
}
