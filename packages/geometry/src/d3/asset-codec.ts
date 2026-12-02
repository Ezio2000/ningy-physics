import { copyStateValue, stateArray, stateRecord, type StateValue } from "@ningy/physics-core";
import type { Vector2, Vector3, Transform3D } from "@ningy/physics-math";
import { decodeConvex3D } from "../shared/shape-codec.js";
import { CompoundGeometry3D, type LeafGeometry3D } from "./compound.js";
import { TriangleMesh } from "./mesh.js";
import { HeightField } from "./heightfield.js";
export type SpatialGeometry = CompoundGeometry3D | LeafGeometry3D;
/** A topologically ordered asset table preserves sharing among compound leaves and multiple colliders. */
export function encodeGeometryAssets(shapes: readonly SpatialGeometry[]): {
  assets: StateValue[];
  roots: number[];
} {
  const ids = new Map<SpatialGeometry, number>(),
    assets: StateValue[] = [];
  const add = (shape: SpatialGeometry): number => {
    const previous = ids.get(shape);
    if (previous !== undefined) return previous;
    let value: StateValue;
    switch (shape.kind) {
      case "compound":
        value = {
          kind: shape.kind,
          leaves: shape.leaves.map((l) => ({
            asset: add(l.shape),
            transform: copyStateValue(l.transform),
            layer: l.layer,
            mask: l.mask,
          })),
        };
        break;
      case "mesh":
        value = {
          kind: shape.kind,
          vertices: Array.from({ length: shape.vertexCount }, (_, i) => [...shape.vertex(i)]),
          indices: [...shape.indices()],
        };
        break;
      case "heightfield":
        value = {
          kind: shape.kind,
          rows: shape.rows,
          columns: shape.columns,
          spacing: [...shape.spacing],
          samples: [...shape.samples()],
        };
        break;
      default:
        value = copyStateValue(shape);
    }
    const id = assets.push(value) - 1;
    ids.set(shape, id);
    return id;
  };
  return { assets, roots: shapes.map(add) };
}
export function decodeGeometryAssets(input: unknown): SpatialGeometry[] {
  const data = stateArray(input),
    assets: SpatialGeometry[] = [];
  for (const item of data) {
    const s = stateRecord(item);
    let shape: SpatialGeometry;
    switch (s.kind) {
      case "compound":
        shape = new CompoundGeometry3D(
          stateArray(s.leaves).map((raw) => {
            const l = stateRecord(raw),
              id = l.asset;
            if (
              typeof id !== "number" ||
              !Number.isSafeInteger(id) ||
              id < 0 ||
              id >= assets.length ||
              typeof l.layer !== "number" ||
              typeof l.mask !== "number"
            )
              throw new RangeError("Invalid compound asset reference");
            return {
              shape: assets[id]!,
              transform: stateRecord(l.transform) as unknown as Transform3D,
              layer: l.layer,
              mask: l.mask,
            };
          }),
        );
        break;
      case "mesh":
        shape = new TriangleMesh(
          stateArray(s.vertices) as readonly Vector3[],
          stateArray(s.indices) as readonly number[],
        );
        break;
      case "heightfield":
        if (typeof s.rows !== "number" || typeof s.columns !== "number")
          throw new TypeError("Invalid saved terrain dimensions");
        {
          const samples = stateArray(s.samples);
          if (samples.some((v) => typeof v !== "number"))
            throw new TypeError("Invalid saved heights");
          shape = new HeightField(
            s.columns,
            s.rows,
            samples as readonly number[],
            stateArray(s.spacing) as Vector2,
          );
        }
        break;
      default:
        shape = decodeConvex3D(s);
    }
    assets.push(shape);
  }
  return assets;
}
