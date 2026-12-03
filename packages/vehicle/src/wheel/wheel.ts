import { integer, positive } from "@ningy/physics-core";
import { cylinder, type Cylinder } from "@ningy/physics-geometry";
import { checkVector, type Vector3 } from "@ningy/physics-math";
export interface WheelDefinition {
  /** Chassis-local upper suspension mount in the +Y-up, +Z-forward chassis frame. */
  readonly anchor: Vector3;
  readonly axle: number;
  readonly radius?: number;
  readonly width?: number;
  readonly mass?: number;
  readonly restLength?: number;
  readonly travel?: number;
  readonly steer?: boolean;
  readonly driven?: boolean;
  readonly handbrake?: boolean;
  readonly contact?: "ray" | "wheel";
}
export class VehicleWheel {
  readonly anchor: Vector3;
  readonly axle: number;
  readonly radius: number;
  readonly width: number;
  readonly inertia: number;
  readonly rest: number;
  readonly travel: number;
  readonly steer: boolean;
  readonly driven: boolean;
  readonly handbrake: boolean;
  readonly contact: "ray" | "wheel";
  readonly shape: Cylinder;
  constructor(o: WheelDefinition) {
    checkVector(o.anchor, 3, "wheel anchor");
    this.anchor = [...o.anchor];
    this.axle = integer(o.axle, 0, 1024, "axle");
    this.radius = positive(o.radius ?? 0.32, "wheel radius");
    this.width = positive(o.width ?? 0.2, "wheel width");
    this.inertia = 0.5 * positive(o.mass ?? 16, "wheel mass") * this.radius ** 2;
    this.rest = positive(o.restLength ?? 0.4, "suspension rest length");
    this.travel = positive(o.travel ?? 0.22, "suspension travel");
    if (this.travel > this.rest) throw new RangeError("Wheel travel exceeds strut length");
    this.steer = o.steer ?? false;
    this.driven = o.driven ?? false;
    this.handbrake = o.handbrake ?? false;
    if ([this.steer, this.driven, this.handbrake].some((v) => typeof v !== "boolean"))
      throw new TypeError("Expected wheel flags");
    this.contact = o.contact ?? "ray";
    if (this.contact !== "ray" && this.contact !== "wheel")
      throw new RangeError("Unknown wheel contact strategy");
    this.shape = cylinder(this.radius, this.width / 2);
  }
}
/** Four wheels grouped by axle, front steering and rear drive. */
export function fourWheelLayout(
  track = 1.55,
  wheelbase = 2.55,
  mountHeight = 0,
): WheelDefinition[] {
  positive(track, "track");
  positive(wheelbase, "wheelbase");
  return [0, 1].flatMap((axle) =>
    [-1, 1].map((side) => ({
      axle,
      anchor: [(side * track) / 2, mountHeight, ((axle ? -1 : 1) * wheelbase) / 2] as Vector3,
      steer: axle === 0,
      driven: axle === 1,
      handbrake: axle === 1,
    })),
  );
}
