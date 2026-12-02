import { integer, nonnegative } from "@ningy/physics-core";
import { decodeConvex3D, type ConvexShape3D } from "@ningy/physics-geometry";
import { checkVector, unitQuaternion, type Transform3D, type Vector3 } from "@ningy/physics-math";
import { identityFrame } from "./link.js";
export interface LinkColliderOptions {
  readonly shape: ConvexShape3D;
  readonly frame?: Transform3D;
  readonly mask?: number;
  readonly friction?: number;
  readonly restitution?: number;
}
export interface ArticulationCollider {
  readonly link: number;
  readonly shape: ConvexShape3D;
  readonly frame: Transform3D;
  readonly mask: number;
  readonly friction: number;
  readonly restitution: number;
}
export function linkCollider(link: number, source: LinkColliderOptions): ArticulationCollider {
  const shape = decodeConvex3D(source.shape),
    t = source.frame ?? identityFrame;
  checkVector(t.position, 3, "link collider frame");
  const position = Object.freeze([...t.position]) as unknown as Vector3;
  const frame = Object.freeze({
    position,
    orientation: Object.freeze(unitQuaternion(t.orientation)),
  });
  const e = nonnegative(source.restitution ?? 0, "link restitution");
  if (e > 1) throw new RangeError("Restitution exceeds one");
  return Object.freeze({
    link,
    shape,
    frame,
    mask: integer(source.mask ?? 0xffffffff, 0, 0xffffffff, "link mask"),
    friction: nonnegative(source.friction ?? 0.5, "link friction"),
    restitution: e,
  });
}
