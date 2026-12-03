import {
  copyStateValue,
  integer,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import {
  aabb3D,
  decodeGeometryAssets,
  encodeGeometryAssets,
  identity3D,
  transformedBounds,
  triangle3D,
  type Aabb,
  type CompoundGeometry3D,
  type TriangleMesh,
  type HeightField,
  type LeafGeometry3D,
  type TriangleVertices,
} from "@ningy/physics-geometry";
import {
  checkVector,
  rotateVector,
  Transform3D,
  Vector3,
  unitQuaternion,
  type Quaternion,
} from "@ningy/physics-math";
import { ConvexProxy, type ConvexSupport } from "../narrowphase/support.js";
export type CompositeShape = CompoundGeometry3D | TriangleMesh | HeightField;
export type SubshapeVisitor = (shape: ConvexProxy, id: number) => boolean | void;
export function convexBounds(p: ConvexSupport, expand = 0): Aabb {
  const v = { x: 0, y: 0, z: 0, feature: 0 },
    lo: [number, number, number] = [0, 0, 0],
    hi: [number, number, number] = [0, 0, 0],
    center = [p.x, p.y, p.z],
    skin = p.margin + expand;
  for (let k = 0; k < 3; k++) {
    const x = Number(k === 0),
      y = Number(k === 1),
      z = Number(k === 2);
    p.support(x, y, z, v);
    hi[k] = center[k]! + v.x * x + v.y * y + v.z * z + skin;
    p.support(-x, -y, -z, v);
    lo[k] = center[k]! + v.x * x + v.y * y + v.z * z - skin;
  }
  return aabb3D(lo, hi);
}
export interface SubshapeFilter {
  readonly layer?: number;
  readonly mask?: number;
  readonly accept?: (id: number) => boolean;
}
const all: SubshapeFilter = {};
function triangleProxy(v: TriangleVertices, pose: Transform3D): ConvexProxy {
  const center = Vector3.add(
    v[0],
    Vector3.scale(Vector3.add(Vector3.subtract(v[1], v[0]), Vector3.subtract(v[2], v[0])), 1 / 3),
  );
  return ConvexProxy.spatial(
    triangle3D(...v),
    { position: Transform3D.point(pose, center), orientation: pose.orientation },
    center,
  );
}
/** The world rigid pose places the center of mass. Asset traversal always happens in its local coordinates. */
export class CompoundCollider {
  readonly radius: number;
  readonly subshapeCount: number;
  private readonly starts: number[] = [];
  private readonly localCorners: Vector3[] = [];
  x = 0;
  y = 0;
  z = 0;
  orientation: Quaternion = [0, 0, 0, 1];
  private pose: Transform3D = identity3D;
  private inverse: Transform3D = identity3D;
  bounds: Aabb;
  constructor(
    readonly shape: CompositeShape,
    readonly center: Vector3 = [0, 0, 0],
  ) {
    checkVector(center, 3, "geometry center");
    const b = shape.bounds;
    for (const x of [b.minX, b.maxX])
      for (const y of [b.minY, b.maxY])
        for (const z of [b.minZ, b.maxZ]) this.localCorners.push([x, y, z]);
    this.radius = Math.max(
      ...this.localCorners.map((p) => Vector3.length(Vector3.subtract(p, center))),
    );
    let total = 0;
    if (shape.kind === "compound")
      for (const l of shape.leaves) {
        this.starts.push(total);
        total +=
          l.shape.kind === "mesh" || l.shape.kind === "heightfield" ? l.shape.triangleCount : 1;
      }
    else total = shape.triangleCount;
    this.subshapeCount = total;
    this.bounds = b;
    this.setPose(0, 0, 0, 0, 0, 0, 1, true);
  }
  setPose(
    x: number,
    y: number,
    z: number,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
    force = false,
  ): void {
    const old = this.orientation;
    if (
      !force &&
      x === this.x &&
      y === this.y &&
      z === this.z &&
      qx === old[0] &&
      qy === old[1] &&
      qz === old[2] &&
      qw === old[3]
    )
      return;
    this.x = x;
    this.y = y;
    this.z = z;
    this.orientation = [qx, qy, qz, qw];
    const offset = rotateVector(this.orientation, this.center);
    this.pose = {
      position: [x - offset[0], y - offset[1], z - offset[2]],
      orientation: this.orientation,
    };
    this.inverse = Transform3D.inverse(this.pose);
    this.bounds = transformedBounds(this.shape.bounds, this.pose);
  }
  filterAt(id: number): { readonly layer: number; readonly mask: number } | undefined {
    if (this.shape.kind !== "compound") return;
    let lo = 0,
      hi = this.starts.length;
    while (hi - lo > 1) {
      const middle = (lo + hi) >>> 1;
      if (this.starts[middle]! <= id) lo = middle;
      else hi = middle;
    }
    return this.shape.leaves[lo];
  }
  copy(): CompoundCollider {
    const c = new CompoundCollider(this.shape, this.center);
    c.setPose(this.x, this.y, this.z, ...this.orientation);
    return c;
  }
  visit(area: Aabb | undefined, fn: SubshapeVisitor, filter: SubshapeFilter = all): void {
    const traverse = (shape: LeafGeometry3D, frame: Transform3D, base: number, box: Aabb) => {
      if (shape.kind === "mesh" || shape.kind === "heightfield") {
        let done = false;
        shape.query(box, (id, v) => {
          if (filter.accept && !filter.accept(id + base)) return;
          if (fn(triangleProxy(v, frame), base + id) === false) {
            done = true;
            return false;
          }
          return;
        });
        return !done;
      }
      if (filter.accept && !filter.accept(base)) return true;
      return fn(ConvexProxy.spatial(shape, frame), base) !== false;
    };
    this.visitGeometry(area, traverse, filter);
  }
  visitGeometry(
    area: Aabb | undefined,
    traverse: (
      shape: LeafGeometry3D,
      pose: Transform3D,
      base: number,
      local: Aabb,
    ) => boolean | void,
    filter: SubshapeFilter = all,
  ): void {
    const local = area ? transformedBounds(area, this.inverse) : this.shape.bounds;
    if (this.shape.kind === "compound") {
      const layer = filter.layer ?? 0xffffffff,
        mask = filter.mask ?? 0xffffffff;
      this.shape.query(local, (id, l) => {
        if (!(l.layer & mask) || !(l.mask & layer)) return;
        return traverse(
          l.shape,
          Transform3D.compose(this.pose, l.transform),
          this.starts[id]!,
          transformedBounds(local, Transform3D.inverse(l.transform)),
        );
      });
    } else traverse(this.shape, this.pose, 0, local);
  }
}
export function saveAggregates(rows: readonly (CompoundCollider | undefined)[]): StateValue {
  const shapes: CompositeShape[] = [],
    records: { row: number; center: Vector3; orientation: Quaternion }[] = [];
  rows.forEach((p, row) => {
    if (p) {
      shapes.push(p.shape);
      records.push({ row, center: p.center, orientation: p.orientation });
    }
  });
  const { assets, roots } = encodeGeometryAssets(shapes);
  return copyStateValue({ assets, rows: records.map((r, i) => ({ ...r, asset: roots[i]! })) });
}
export function loadAggregates(input: unknown, size: number): (CompoundCollider | undefined)[] {
  const rows = Array<CompoundCollider | undefined>(size).fill(undefined);
  if (input === undefined) return rows;
  const s = stateRecord(input),
    assets = decodeGeometryAssets(s.assets);
  for (const item of stateArray(s.rows)) {
    const r = stateRecord(item);
    if (typeof r.row !== "number" || typeof r.asset !== "number")
      throw new TypeError("Invalid composite reference");
    const row = integer(r.row, 0, size - 1, "composite row"),
      asset = assets[integer(r.asset, 0, assets.length - 1, "geometry asset")];
    if (
      rows[row] ||
      !asset ||
      (asset.kind !== "mesh" && asset.kind !== "heightfield" && asset.kind !== "compound")
    )
      throw new RangeError("Invalid composite geometry");
    const center = stateArray(r.center) as Vector3,
      q = stateArray(r.orientation) as Quaternion;
    unitQuaternion(q);
    if (Math.abs(Math.hypot(...q) - 1) > 1e-9)
      throw new RangeError("Nonunit aggregate orientation");
    const p = new CompoundCollider(asset, center);
    p.setPose(0, 0, 0, ...q);
    rows[row] = p;
  }
  return rows;
}
