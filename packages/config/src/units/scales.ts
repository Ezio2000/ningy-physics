import { positive, finite } from "@ningy/physics-core";
export type Dimension = readonly [length: number, mass: number, time: number];
export const dimensions = {
  dimensionless: [0, 0, 0],
  length: [1, 0, 0],
  area: [2, 0, 0],
  volume: [3, 0, 0],
  mass: [0, 1, 0],
  time: [0, 0, 1],
  speed: [1, 0, -1],
  acceleration: [1, 0, -2],
  force: [1, 1, -2],
  torque: [2, 1, -2],
  inertia: [2, 1, 0],
  density: [-3, 1, 0],
  pressure: [-1, 1, -2],
  impulse: [1, 1, -1],
} as const;
/** SI units per one host unit; dimensions are integer powers of length, mass and time. */
export class UnitSystem {
  constructor(
    readonly length = 1,
    readonly mass = 1,
    readonly time = 1,
  ) {
    positive(length, "length unit");
    positive(mass, "mass unit");
    positive(time, "time unit");
  }
  factor(d: Dimension): number {
    if (d.length !== 3 || d.some((n) => !Number.isSafeInteger(n)))
      throw new RangeError("Invalid physical dimension");
    return this.length ** d[0] * this.mass ** d[1] * this.time ** d[2];
  }
  toSI(value: number, d: Dimension): number {
    return finite(value, "quantity") * this.factor(d);
  }
  fromSI(value: number, d: Dimension): number {
    return finite(value, "quantity") / this.factor(d);
  }
}
