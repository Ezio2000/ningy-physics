import type { ContactGeometry } from "../contact/geometry.js";
import type { MaterialMixer } from "../material/material.js";
export interface CollisionProxyInfo {
  readonly key: number;
  readonly layer: number;
  readonly mask: number;
  readonly group: number;
  readonly sensor: boolean;
  readonly motion: "static" | "kinematic" | "dynamic";
}
export interface CollisionHooks {
  readonly pair?: (a: CollisionProxyInfo, b: CollisionProxyInfo) => boolean;
  readonly subshape?: (a: number, subshapeA: number, b: number, subshapeB: number) => boolean;
  readonly material?: MaterialMixer;
  /** Return false to suppress the contact or update its surface response before solving. */
  readonly modify?: (contact: ContactGeometry) => boolean | void;
}
