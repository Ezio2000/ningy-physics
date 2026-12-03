import {
  positive,
  nonnegative,
  integer,
  finite,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import type { VehicleSettings } from "../vehicle/settings.js";
export interface TransmissionOptions {
  readonly forward?: readonly number[];
  readonly reverse?: number;
  readonly finalDrive?: number;
  readonly efficiency?: number;
  readonly engineInertia?: number;
  readonly idleRpm?: number;
  readonly redlineRpm?: number;
  readonly clutchCapacity?: number;
  readonly torqueCurve?: readonly (readonly [number, number])[];
}
const unit = (2 * Math.PI) / 60;
export class Powertrain {
  readonly forward: readonly number[];
  readonly reverse: number;
  readonly finalDrive: number;
  readonly efficiency: number;
  readonly engineInertia: number;
  readonly idleRpm: number;
  readonly redlineRpm: number;
  readonly clutchCapacity: number;
  readonly curve: readonly (readonly [number, number])[];
  private omega: number;
  private selected = 1;
  private shiftTime = 0;
  constructor(o: TransmissionOptions = {}) {
    this.forward = Object.freeze([...(o.forward ?? [3.4, 2.1, 1.4, 1, 0.78])]);
    if (!this.forward.length || this.forward.length > 32)
      throw new RangeError("Invalid gear count");
    for (const g of this.forward) positive(g, "forward ratio");
    this.reverse = positive(o.reverse ?? 3.2, "reverse ratio");
    this.finalDrive = positive(o.finalDrive ?? 3.7, "final drive");
    this.efficiency = positive(o.efficiency ?? 0.92, "efficiency");
    if (this.efficiency > 1) throw new RangeError("Invalid transmission efficiency");
    this.engineInertia = positive(o.engineInertia ?? 0.32, "engine inertia");
    this.idleRpm = positive(o.idleRpm ?? 900, "idle RPM");
    this.redlineRpm = positive(o.redlineRpm ?? 6600, "redline RPM");
    if (this.idleRpm >= this.redlineRpm) throw new RangeError("Idle speed exceeds redline");
    this.clutchCapacity = positive(o.clutchCapacity ?? 480, "clutch capacity");
    const curve = o.torqueCurve ?? [
      [0, 0.45],
      [0.25, 0.85],
      [0.55, 1],
      [0.8, 0.92],
      [1, 0.55],
    ];
    if (curve.length < 2 || curve[0]?.[0] !== 0 || curve[curve.length - 1]?.[0] !== 1)
      throw new RangeError("Torque curve must span normalized RPM [0,1]");
    this.curve = Object.freeze(
      curve.map(([x, y], i) => {
        finite(x, "normalized RPM");
        nonnegative(y, "torque factor");
        if (i && x <= curve[i - 1]![0]) throw new RangeError("Unordered torque curve");
        return Object.freeze([x, y] as const);
      }),
    );
    this.omega = this.idleRpm * unit;
  }
  get gear() {
    return this.selected;
  }
  get rpm() {
    return this.omega / unit;
  }
  setGear(gear: number): void {
    integer(gear, -1, this.forward.length, "gear");
    if (gear !== this.selected) {
      this.selected = gear;
      this.shiftTime = 0.16;
    }
  }
  torqueFactor(rpm: number): number {
    const x = Math.min(1, Math.max(0, rpm / this.redlineRpm));
    for (let i = 1; i < this.curve.length; i++) {
      const p = this.curve[i - 1]!,
        q = this.curve[i]!;
      if (x <= q[0]) return p[1] + ((q[1] - p[1]) * (x - p[0])) / (q[0] - p[0]);
    }
    return this.curve[this.curve.length - 1]![1];
  }
  step(dt: number, throttle: number, axleSpeed: number, cfg: VehicleSettings): number {
    this.shiftTime = Math.max(0, this.shiftTime - dt);
    const rpm = this.rpm;
    if (cfg.automatic && this.selected > 0 && this.shiftTime === 0) {
      if (rpm > 0.88 * this.redlineRpm && this.selected < this.forward.length)
        this.setGear(this.selected + 1);
      else if (rpm < 0.31 * this.redlineRpm && this.selected > 1) this.setGear(this.selected - 1);
    }
    const ratio =
      this.selected === 0
        ? 0
        : (this.selected < 0 ? -this.reverse : this.forward[this.selected - 1]!) * this.finalDrive;
    const demand = throttle * cfg.peakTorque * this.torqueFactor(rpm),
      governor = Math.max(0, (this.idleRpm * unit - this.omega) * 8),
      drag = 0.055 * this.omega;
    const engagement =
      this.shiftTime > 0
        ? 0
        : Math.max(
            throttle,
            Math.min(1, Math.abs(axleSpeed * ratio) / (this.idleRpm * unit)) * 0.25,
          );
    // The clutch transfers a bounded angular impulse. Its idle governor supports launch torque.
    const capacity = this.clutchCapacity * engagement,
      clutch = ratio
        ? Math.max(
            -capacity,
            Math.min(
              capacity,
              Math.max(
                0,
                demand +
                  governor -
                  drag +
                  ((this.omega - this.idleRpm * unit) * this.engineInertia) / dt,
              ),
              ((this.omega - axleSpeed * ratio) * this.engineInertia) / (dt + 0.045),
            ),
          )
        : 0;
    this.omega = Math.max(
      this.idleRpm * unit,
      Math.min(
        this.redlineRpm * unit,
        this.omega + ((demand + governor - drag - clutch) * dt) / this.engineInertia,
      ),
    );
    return clutch * ratio * this.efficiency;
  }
  capture(): StateValue {
    return { gear: this.selected, omega: this.omega, shiftTime: this.shiftTime };
  }
  restore(value: unknown): void {
    const s = stateRecord(value);
    if (
      typeof s.gear !== "number" ||
      typeof s.omega !== "number" ||
      typeof s.shiftTime !== "number"
    )
      throw new TypeError("Invalid powertrain state");
    const g = integer(s.gear, -1, this.forward.length, "gear"),
      w = positive(s.omega, "engine angular speed"),
      t = nonnegative(s.shiftTime, "shift delay");
    if (w < this.idleRpm * unit - 1e-10 || w > this.redlineRpm * unit + 1e-10)
      throw new RangeError("Saved RPM out of range");
    this.selected = g;
    this.omega = w;
    this.shiftTime = t;
  }
}
