import { CompoundCollider } from "../midphase/compound-collider.js";
import { ConvexProxy } from "../narrowphase/support.js";
import {
  Vector3,
  checkVector,
  rotateVector,
  unitQuaternion,
  type Quaternion,
} from "@ningy/physics-math";
import { OrientedBox, type Shape3D } from "@ningy/physics-geometry";
import {
  ColliderStore,
  type ColliderOptions,
  type ContactGeometry,
  type ProxyFields,
  type RayHit,
} from "../shared/colliders.js";

export class Colliders3D extends ColliderStore {
  readonly dimension = 3;
  readonly stateKind = "colliders-3d/1";
  add(
    key: number,
    shape: Shape3D,
    orientation: Quaternion = [0, 0, 0, 1],
    options: ColliderOptions = {},
    center: Vector3 = [0, 0, 0],
  ): void {
    if (shape.kind === "mesh" || shape.kind === "heightfield" || shape.kind === "compound") {
      const p = new CompoundCollider(shape, center);
      p.setPose(0, 0, 0, ...unitQuaternion(orientation));
      this.insert(key, p.radius, 0, 0, 0, options, undefined, undefined, p);
      return;
    }
    if (shape.kind === "box" && center.every((x) => x === 0)) {
      const box = new OrientedBox(shape.halfExtents);
      box.setQuaternion(...unitQuaternion(orientation));
      this.insert(key, Math.hypot(...shape.halfExtents), 0, 0, 0, options, box);
      return;
    }
    if (shape.kind === "sphere" && center.every((x) => x === 0)) {
      this.insert(key, this.radius(shape.radius), 0, 0, 0, options);
      return;
    }
    if (shape.kind !== "half-space") {
      const proxy = ConvexProxy.spatial(shape, { position: [0, 0, 0], orientation }, center);
      this.insert(key, proxy.radius, 0, 0, 0, options, undefined, proxy);
      return;
    }
    const [nx, ny, nz] = rotateVector(unitQuaternion(orientation), Vector3.normalize(shape.normal));
    this.insert(key, 0, nx, ny, nz, options);
  }
  protected roundPair(f: ProxyFields, a: number, b: number, out: ContactGeometry): boolean {
    const x = f.x[b]! - f.x[a]!,
      y = f.y[b]! - f.y[a]!,
      z = f.z[b]! - f.z[a]!,
      r = f.radius[a]! + f.radius[b]!,
      d2 = x * x + y * y + z * z;
    if (d2 > r * r) return false;
    const d = Math.sqrt(d2);
    out.depth = r - d;
    out.nx = d > 0 ? x / d : 1;
    out.ny = d > 0 ? y / d : 0;
    out.nz = d > 0 ? z / d : 0;
    return true;
  }
  raycast(
    origin: Vector3,
    direction: Vector3,
    maxDistance = Infinity,
    mask = 0xffffffff,
  ): RayHit | undefined {
    checkVector(origin, 3, "origin");
    const d = Vector3.normalize(direction);
    return this.cast(origin[0], origin[1], origin[2], d[0], d[1], d[2], maxDistance, mask);
  }
}
