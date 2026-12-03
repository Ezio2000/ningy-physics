import { ConvexProxy } from "../narrowphase/support.js";
import { Vector2, checkVector } from "@ningy/physics-math";
import { OrientedBox, type Shape2D } from "@ningy/physics-geometry";
import { finite } from "@ningy/physics-core";
import {
  ColliderStore,
  type ColliderOptions,
  type ContactGeometry,
  type ProxyFields,
  type RayHit,
} from "../shared/colliders.js";

export class Colliders2D extends ColliderStore {
  readonly dimension = 2;
  readonly stateKind = "colliders-2d/1";
  add(
    key: number,
    shape: Shape2D,
    angle = 0,
    options: ColliderOptions = {},
    center: Vector2 = [0, 0],
  ): void {
    if (shape.kind === "box" && center.every((x) => x === 0)) {
      const box = new OrientedBox(shape.halfExtents);
      box.setAngle(finite(angle, "angle"));
      this.insert(key, Math.hypot(...shape.halfExtents), 0, 0, 0, options, box);
      return;
    }
    if (shape.kind === "circle" && center.every((x) => x === 0)) {
      this.insert(key, this.radius(shape.radius), 0, 0, 0, options);
      return;
    }
    if (shape.kind !== "half-space") {
      const proxy = ConvexProxy.planar(shape, { position: [0, 0], angle }, center);
      this.insert(key, proxy.radius, 0, 0, 0, options, undefined, proxy);
      return;
    }
    const [nx, ny] = Vector2.rotate(Vector2.normalize(shape.normal), finite(angle, "angle"));
    this.insert(key, 0, nx, ny, 0, options);
  }
  protected roundPair(f: ProxyFields, a: number, b: number, out: ContactGeometry): boolean {
    const x = f.x[b]! - f.x[a]!,
      y = f.y[b]! - f.y[a]!,
      r = f.radius[a]! + f.radius[b]!,
      d2 = x * x + y * y;
    if (d2 > r * r) return false;
    const d = Math.sqrt(d2);
    out.depth = r - d;
    out.nx = d > 0 ? x / d : 1;
    out.ny = d > 0 ? y / d : 0;
    out.nz = 0;
    return true;
  }
  raycast(
    origin: Vector2,
    direction: Vector2,
    maxDistance = Infinity,
    mask = 0xffffffff,
  ): RayHit | undefined {
    checkVector(origin, 2, "origin");
    const d = Vector2.normalize(direction);
    return this.cast(origin[0], origin[1], 0, d[0], d[1], 0, maxDistance, mask);
  }
}
