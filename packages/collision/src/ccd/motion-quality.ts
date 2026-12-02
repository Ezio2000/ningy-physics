import { withNumericGuides } from "@ningy/physics-config";
import { copyStateValue, stateRecord, stateArray, type StateValue } from "@ningy/physics-core";
import { enumParameter, numberParameter } from "@ningy/physics-config";
import { ConvexProxy } from "../narrowphase/support.js";
export const ccdModes = ["discrete", "speculative", "sweep"] as const;
export type CcdMode = (typeof ccdModes)[number];
export const motionParameters = withNumericGuides(
  {
    ccdMode: enumParameter(ccdModes, "discrete", { description: "Continuous collision strategy" }),
    ccdMotionThreshold: numberParameter(0, 0, 1e9, {
      description: "Minimum relative swept travel per substep",
      unit: "m",
    }),
    sweptRadius: numberParameter(0, 0, 1e9, {
      description: "Optional radius of a spherical continuous proxy at the center of mass",
      unit: "m",
    }),
  },
  {
    ccdMotionThreshold: [[0, 0.1], [0, 1], 0.001],
    sweptRadius: [[0, 0.1], [0, 1], 0.001],
  },
);
export interface BodyMotionQuality {
  readonly ccdMode?: CcdMode;
  readonly ccdMotionThreshold?: number;
  readonly sweptRadius?: number;
}
interface Entry {
  readonly quality: BodyMotionQuality;
  readonly proxy?: ConvexProxy;
}
/** Sparse per-body choices. Only explicit overrides consume storage. */
export class MotionQualities {
  private readonly entries = new Map<number, Entry>();
  private readonly counts = { discrete: 0, sweep: 0, speculative: 0 };
  constructor(private readonly dimension: 2 | 3) {}
  get size(): number {
    return this.entries.size;
  }
  hasMode(mode: CcdMode): boolean {
    return this.counts[mode] > 0;
  }
  get(key: number): BodyMotionQuality | undefined {
    return this.entries.get(key)?.quality;
  }
  sphere(key: number): ConvexProxy | undefined {
    return this.entries.get(key)?.proxy;
  }
  set(key: number, patch: BodyMotionQuality): void {
    const value = { ...this.get(key), ...patch };
    for (const [k, v] of Object.entries(value)) {
      if (!Object.hasOwn(motionParameters, k)) throw new Error("Unknown motion quality " + k);
      motionParameters[k as keyof BodyMotionQuality].parse(v);
    }
    this.remove(key);
    if (!Object.keys(value).length) return;
    if (value.ccdMode) this.counts[value.ccdMode]++;
    const radius = value.sweptRadius;
    const proxy = radius
      ? this.dimension === 2
        ? ConvexProxy.planar({ kind: "circle", radius })
        : ConvexProxy.spatial({ kind: "sphere", radius })
      : undefined;
    this.entries.set(key, { quality: Object.freeze(value), ...(proxy ? { proxy } : {}) });
  }
  remove(key: number): void {
    const mode = this.get(key)?.ccdMode;
    if (mode) this.counts[mode]--;
    this.entries.delete(key);
  }
  capture(): StateValue {
    return [...this.entries].map(([key, e]) => [key, copyStateValue(e.quality)]);
  }
  restore(input: unknown, validate: (key: number) => void): void {
    for (const item of stateArray(input)) {
      const [key, x] = stateArray(item);
      if (typeof key !== "number" || !Number.isSafeInteger(key) || key < 0 || this.entries.has(key))
        throw new RangeError("Invalid saved CCD body");
      validate(key);
      this.set(key, stateRecord(x));
    }
  }
}
