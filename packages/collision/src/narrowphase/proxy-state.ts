import { copyStateValue, stateArray, stateRecord, type StateValue } from "@ningy/physics-core";
import { decodeConvex2D, decodeConvex3D } from "@ningy/physics-geometry";
import { checkVector, type Vector3 } from "@ningy/physics-math";
import { ConvexProxy } from "./support.js";
export function saveAdvanced(proxies: readonly (ConvexProxy | undefined)[]): StateValue {
  const result: StateValue[] = [];
  for (let row = 0; row < proxies.length; row++) {
    const p = proxies[row];
    if (p)
      result.push({
        row,
        shape: copyStateValue(p.shape),
        axes: [...p.axes],
        center: [...p.center],
      });
  }
  return result;
}
export function loadAdvanced(
  input: unknown,
  dimension: 2 | 3,
  size: number,
): (ConvexProxy | undefined)[] {
  const result = Array<ConvexProxy | undefined>(size).fill(undefined);
  if (input === undefined) return result;
  for (const entry of stateArray(input)) {
    const s = stateRecord(entry),
      row = s.row;
    if (
      typeof row !== "number" ||
      !Number.isSafeInteger(row) ||
      row < 0 ||
      row >= size ||
      result[row]
    )
      throw new RangeError("Invalid saved convex row");
    const center = stateArray(s.center) as Vector3;
    checkVector(center, 3, "convex center");
    const p =
      dimension === 2
        ? ConvexProxy.planar(decodeConvex2D(s.shape), undefined, [center[0], center[1]])
        : ConvexProxy.spatial(decodeConvex3D(s.shape), undefined, center);
    const axes = stateArray(s.axes) as number[];
    checkVector(axes, 9, "convex axes");
    for (let i = 0; i < 3; i++)
      for (let j = 0; j <= i; j++) {
        let dot = 0;
        for (let k = 0; k < 3; k++) dot += axes[3 * i + k]! * axes[3 * j + k]!;
        if (Math.abs(dot - Number(i === j)) > 1e-9) throw new RangeError("Invalid convex rotation");
      }
    const det =
      axes[0]! * (axes[4]! * axes[8]! - axes[5]! * axes[7]!) -
      axes[1]! * (axes[3]! * axes[8]! - axes[5]! * axes[6]!) +
      axes[2]! * (axes[3]! * axes[7]! - axes[4]! * axes[6]!);
    if (det < 0 || (dimension === 2 && (center[2] !== 0 || Math.abs(axes[8]! - 1) > 1e-9)))
      throw new RangeError("Invalid convex frame handedness");
    p.axes.set(axes);
    result[row] = p;
  }
  return result;
}
