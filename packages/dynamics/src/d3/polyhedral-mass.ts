import { positive } from "@ningy/physics-core";
import { checkVector, Vector3, type Symmetric3 } from "@ningy/physics-math";
import { parallelAxis3D, validateMassProperties, type MassProperties3D } from "./mass.js";

/** Uniform volume integration of an indexed, closed, consistently wound triangle surface.
 * Disconnected outer shells have the same winding. Cavity shells have the opposite winding.
 */
export function polyhedralMass(
  vertices: readonly Vector3[],
  indices: ArrayLike<number>,
  density: number,
): MassProperties3D {
  positive(density, "density");
  if (vertices.length < 4 || indices.length < 12 || indices.length % 3 !== 0)
    throw new RangeError("Expected a closed triangulated boundary");
  for (const v of vertices) checkVector(v, 3, "vertex");
  const reference = vertices[0]!,
    edges = new Map<number, Map<number, number>>(),
    first = new Float64Array(3),
    second = new Float64Array(6);
  let volume6 = 0;
  const pairs = [
    [0, 0],
    [1, 1],
    [2, 2],
    [0, 1],
    [0, 2],
    [1, 2],
  ] as const;
  for (let i = 0; i < indices.length; i += 3) {
    const ids = [indices[i]!, indices[i + 1]!, indices[i + 2]!] as const;
    for (let e = 0; e < 3; e++) {
      const u = ids[e]!,
        v = ids[(e + 1) % 3]!;
      if (!Number.isSafeInteger(u) || u < 0 || u >= vertices.length || u === v)
        throw new RangeError("Invalid triangle index");
      const lo = Math.min(u, v),
        hi = Math.max(u, v);
      let row = edges.get(lo);
      if (!row) {
        row = new Map();
        edges.set(lo, row);
      }
      const seen = row.get(hi);
      if (seen === 0 || seen === (u === lo ? 1 : -1))
        throw new RangeError("Inconsistent or non-manifold triangle edge");
      row.set(hi, seen === undefined ? (u === lo ? 1 : -1) : 0);
    }
    const a = Vector3.subtract(vertices[ids[0]]!, reference),
      b = Vector3.subtract(vertices[ids[1]]!, reference),
      c = Vector3.subtract(vertices[ids[2]]!, reference);
    const six = Vector3.dot(a, Vector3.cross(b, c)),
      sum = Vector3.add(a, Vector3.add(b, c));
    volume6 += six;
    for (let k = 0; k < 3; k++) first[k] = first[k]! + (six * sum[k]!) / 4;
    for (let k = 0; k < 6; k++) {
      const [r, t] = pairs[k]!;
      second[k] =
        second[k]! + (six * (sum[r] * sum[t] + a[r] * a[t] + b[r] * b[t] + c[r] * c[t])) / 20;
    }
  }
  for (const row of edges.values())
    for (const winding of row.values())
      if (winding !== 0) throw new RangeError("Open triangle boundary");
  const mass = positive((density * Math.abs(volume6)) / 6, "enclosed mass"),
    factor = mass / volume6,
    local: Vector3 = [first[0]! / volume6, first[1]! / volume6, first[2]! / volume6];
  const tensor: Symmetric3 = [
    factor * (second[1]! + second[2]!),
    factor * (second[0]! + second[2]!),
    factor * (second[0]! + second[1]!),
    -factor * second[3]!,
    -factor * second[4]!,
    -factor * second[5]!,
  ];
  const props = {
    mass,
    center: Vector3.add(reference, local),
    inertia: parallelAxis3D(tensor, -mass, local),
  };
  validateMassProperties(props);
  return props;
}
