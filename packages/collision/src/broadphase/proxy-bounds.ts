import type { Aabb } from "@ningy/physics-geometry";
import type { BroadPhaseBounds } from "./strategies.js";
export function boundsAt(f: BroadPhaseBounds, i: number): Aabb {
  return {
    minX: f.x[i]! - f.extentX[i]!,
    minY: f.y[i]! - f.extentY[i]!,
    minZ: f.z[i]! - f.extentZ[i]!,
    maxX: f.x[i]! + f.extentX[i]!,
    maxY: f.y[i]! + f.extentY[i]!,
    maxZ: f.z[i]! + f.extentZ[i]!,
  };
}
export function overlapsRows(f: BroadPhaseBounds, a: number, b: number): boolean {
  return (
    Math.abs(f.x[a]! - f.x[b]!) <= f.extentX[a]! + f.extentX[b]! &&
    Math.abs(f.y[a]! - f.y[b]!) <= f.extentY[a]! + f.extentY[b]! &&
    Math.abs(f.z[a]! - f.z[b]!) <= f.extentZ[a]! + f.extentZ[b]!
  );
}
