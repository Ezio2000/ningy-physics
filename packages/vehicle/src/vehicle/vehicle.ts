import { Configuration } from "@ningy/physics-config";
import {
  copyStateValue,
  integer,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import {
  Vector3,
  axisAngle,
  rotateVector,
  multiplyQuaternion,
  Transform3D,
  type Quaternion,
} from "@ningy/physics-math";
import type {
  PhysicsWorld3D,
  PhysicsExtension,
  BodyId,
  QueryFilter,
  QueryRequest,
} from "@ningy/physics-world";
import type { ConvexShape3D } from "@ningy/physics-geometry";
import { Powertrain, type TransmissionOptions } from "../drivetrain/powertrain.js";
import { VehicleWheel, type WheelDefinition } from "../wheel/wheel.js";
import { reaction, solveTire, type WheelSurface } from "../tire/friction.js";
import { vehicleParameters, type VehicleSettings } from "./settings.js";
export interface VehicleOptions {
  readonly chassis: BodyId;
  readonly wheels: readonly WheelDefinition[];
  readonly transmission?: TransmissionOptions;
  readonly mask?: number;
  readonly settings?: Partial<VehicleSettings>;
}
export interface VehicleInput {
  readonly throttle: number;
  readonly brake: number;
  readonly steer: number;
  readonly handbrake: number;
}
export interface WheelState {
  readonly omega: number;
  readonly spin: number;
  readonly compression: number;
  readonly normalForce: number;
  readonly steer: number;
  readonly slip: number;
  readonly sideSlip: number;
  readonly longitudinalForce: number;
  readonly lateralForce: number;
  readonly contact: WheelSurface | undefined;
}
const columns = [
  "omega",
  "spin",
  "compression",
  "normalForce",
  "steer",
  "slip",
  "sideSlip",
  "longitudinalForce",
  "lateralForce",
] as const;
const axleRotation: Quaternion = [0, 0, -Math.SQRT1_2, Math.SQRT1_2],
  up: Vector3 = [0, 1, 0];
function readVector(value: unknown): Vector3 {
  const a = stateArray(value);
  if (a.length !== 3 || a.some((n) => typeof n !== "number" || !Number.isFinite(n)))
    throw new TypeError("Invalid saved wheel vector");
  return a as Vector3;
}
function resolve(world: PhysicsWorld3D, input: unknown): BodyId {
  const b = stateRecord(input);
  if (typeof b.index !== "number" || typeof b.generation !== "number")
    throw new TypeError("Invalid chassis reference");
  return world.resolveBody(b.index, b.generation);
}
function inputValues(s: Partial<VehicleInput>, previous: VehicleInput): VehicleInput {
  const next = { ...previous, ...s };
  for (const [k, v] of Object.entries(next))
    if (
      !["throttle", "brake", "steer", "handbrake"].includes(k) ||
      typeof v !== "number" ||
      !Number.isFinite(v) ||
      v < (k === "steer" ? -1 : 0) ||
      v > 1
    )
      throw new RangeError("Invalid vehicle input " + k);
  return Object.freeze(next);
}
/** Suspended wheels exchange normal and tire impulses with the chassis and their supporting rigid body. */
export class RaycastVehicle implements PhysicsExtension {
  readonly kind = "vehicle";
  readonly stage = "before-substep";
  readonly bodies: readonly BodyId[];
  readonly configuration = new Configuration(vehicleParameters, "object");
  readonly chassis: BodyId;
  readonly drivetrain: Powertrain;
  readonly wheelCount: number;
  private readonly wheels: VehicleWheel[];
  private readonly model: StateValue;
  private readonly filter: QueryFilter;
  private input: VehicleInput = Object.freeze({ throttle: 0, brake: 0, steer: 0, handbrake: 0 });
  private readonly data: Record<(typeof columns)[number], Float64Array>;
  private readonly contacts: (WheelSurface | undefined)[];
  private readonly tireImpulses: (Vector3 | undefined)[];
  private readonly driven: number[] = [];
  private readonly axles: number[][];
  private readonly wheelbase: number;
  private constructor(
    private readonly world: PhysicsWorld3D,
    readonly name: string,
    options: VehicleOptions,
  ) {
    if (!name || world.getExtension(name) || world.getBodyType(options.chassis) !== "dynamic")
      throw new RangeError("Vehicle requires an unused name and dynamic chassis");
    if (!Array.isArray(options.wheels) || !options.wheels.length)
      throw new RangeError("Vehicle needs wheels");
    this.chassis = options.chassis;
    this.bodies = [this.chassis];
    this.wheels = options.wheels.map((w) => new VehicleWheel(w));
    this.wheelCount = this.wheels.length;
    this.drivetrain = new Powertrain(options.transmission);
    if (options.settings) this.configuration.update(options.settings);
    const mask = integer(options.mask ?? 0xffffffff, 0, 0xffffffff, "wheel mask");
    this.model = copyStateValue({
      wheels: options.wheels,
      transmission: options.transmission ?? {},
      mask,
    });
    this.filter = { exclude: this.chassis, sensors: "exclude", mask };
    this.data = Object.fromEntries(
      columns.map((k) => [k, new Float64Array(this.wheelCount)]),
    ) as typeof this.data;
    this.contacts = Array(this.wheelCount).fill(undefined);
    this.tireImpulses = Array(this.wheelCount).fill(undefined);
    const groups = new Map<number, number[]>();
    let lo = Infinity,
      hi = -Infinity;
    this.wheels.forEach((wheel, i) => {
      if (wheel.driven) this.driven.push(i);
      let axle = groups.get(wheel.axle);
      if (!axle) {
        axle = [];
        groups.set(wheel.axle, axle);
      }
      axle.push(i);
      lo = Math.min(lo, wheel.anchor[2]);
      hi = Math.max(hi, wheel.anchor[2]);
    });
    this.axles = [...groups.values()];
    this.wheelbase = hi - lo;
  }
  static create(world: PhysicsWorld3D, name: string, options: VehicleOptions): RaycastVehicle {
    const v = new RaycastVehicle(world, name, options);
    world.addExtension(v, (target, entry) => {
      RaycastVehicle.installSaved(target, entry.name, entry.state);
    });
    return v;
  }
  static installSaved(world: PhysicsWorld3D, name: string, state: unknown): RaycastVehicle {
    const s = stateRecord(state),
      m = stateRecord(s.model);
    if (typeof m.mask !== "number") throw new TypeError("Invalid saved vehicle mask");
    return RaycastVehicle.create(world, name, {
      chassis: resolve(world, s.chassis),
      wheels: stateArray(m.wheels) as readonly WheelDefinition[],
      transmission: stateRecord(m.transmission) as TransmissionOptions,
      mask: m.mask,
    });
  }
  setInput(patch: Partial<VehicleInput>): void {
    this.input = inputValues(patch, this.input);
  }
  get controls(): VehicleInput {
    return this.input;
  }
  wheelState(index: number): WheelState {
    integer(index, 0, this.wheelCount - 1, "wheel");
    const d = this.data;
    return {
      omega: d.omega[index]!,
      spin: d.spin[index]!,
      compression: d.compression[index]!,
      normalForce: d.normalForce[index]!,
      steer: d.steer[index]!,
      slip: d.slip[index]!,
      sideSlip: d.sideSlip[index]!,
      longitudinalForce: d.longitudinalForce[index]!,
      lateralForce: d.lateralForce[index]!,
      contact: this.contacts[index],
    };
  }
  private suspension(dt: number, cfg: VehicleSettings): void {
    const state = this.world.getBody(this.chassis),
      pose = { position: state.position, orientation: state.orientation },
      down = rotateVector(pose.orientation, [0, -1, 0]),
      steer = cfg.maxSteer * this.input.steer;
    const queries: QueryRequest<Vector3, ConvexShape3D, Transform3D>[] = [],
      headings: Vector3[] = [],
      d = this.data;
    for (let i = 0; i < this.wheelCount; i++) {
      const w = this.wheels[i]!,
        angle = !w.steer
          ? 0
          : this.wheelbase && Math.abs(steer) > 1e-6
            ? Math.atan(this.wheelbase / (this.wheelbase / Math.tan(steer) - w.anchor[0]))
            : steer;
      d.steer[i] = angle;
      const heading = multiplyQuaternion(pose.orientation, axisAngle(up, angle));
      headings.push(rotateVector(heading, [0, 0, 1]));
      const mount = Transform3D.point(pose, w.anchor);
      if (w.contact === "ray")
        queries.push({
          kind: "ray",
          origin: mount,
          direction: down,
          limit: w.rest + w.travel + w.radius,
          filter: this.filter,
        });
      else
        queries.push({
          kind: "cast",
          shape: w.shape,
          pose: { position: mount, orientation: multiplyQuaternion(heading, axleRotation) },
          displacement: Vector3.scale(down, w.rest + w.travel),
          filter: this.filter,
        });
    }
    const hits = this.world.queries.batch(queries);
    for (let i = 0; i < this.wheelCount; i++) {
      const hit = hits[i],
        w = this.wheels[i]!;
      this.contacts[i] = undefined;
      d.normalForce[i] = 0;
      d.compression[i] = -w.travel;
      if (!hit || !("distance" in hit)) continue;
      const alignment = -Vector3.dot(hit.normal, down);
      if (alignment <= 0.12) continue;
      const length = hit.distance - (w.contact === "ray" ? w.radius : 0),
        compression = w.rest - length;
      let surfacePoint = hit.point;
      if (w.contact === "wheel") {
        const axis = Vector3.cross(headings[i]!, down);
        if (Math.abs(Vector3.dot(axis, hit.normal)) < 1e-6) {
          const mount = Transform3D.point(pose, w.anchor),
            hub = Vector3.add(mount, Vector3.scale(down, length));
          const central = this.world.queries.raycast(
            hub,
            Vector3.scale(hit.normal, -1),
            w.radius + 1e-6,
            { ...this.filter, accept: (id) => id === hit.body },
          );
          if (central && Math.abs(central.distance - w.radius) < 1e-6) surfacePoint = central.point;
        }
      }
      const rel = Vector3.subtract(
          this.world.velocityAtPoint(this.chassis, surfacePoint),
          this.world.velocityAtPoint(hit.body, surfacePoint),
        ),
        opening = Vector3.dot(rel, hit.normal) / alignment;
      d.compression[i] = Math.max(-w.travel, Math.min(w.travel, compression));
      d.normalForce[i] = Math.max(
        0,
        (cfg.spring * compression +
          cfg.bumpStiffness * Math.max(0, compression - w.travel) -
          cfg.damper * opening) /
          alignment,
      );
      this.contacts[i] = {
        body: hit.body,
        point: surfacePoint,
        normal: hit.normal,
        heading: headings[i]!,
      };
    }
    for (const group of this.axles) {
      if (group.length < 2) continue;
      let sum = 0;
      for (const i of group) sum += d.compression[i]!;
      const mean = sum / group.length;
      for (const i of group)
        if (this.contacts[i])
          d.normalForce[i] = Math.max(
            0,
            d.normalForce[i]! + cfg.antiRoll * (d.compression[i]! - mean),
          );
    }
    for (let i = 0; i < this.wheelCount; i++) {
      const h = this.contacts[i];
      if (h && d.normalForce[i]! > 0)
        reaction(
          this.world,
          this.chassis,
          h.body,
          h.point,
          Vector3.scale(h.normal, d.normalForce[i]! * dt),
        );
    }
  }
  step(dt: number): void {
    const cfg = this.configuration.resolve(),
      d = this.data;
    this.suspension(dt, cfg);
    const activeWheels = this.contacts.reduce(
      (n, s, i) => n + Number(!!s && d.normalForce[i]! > 0),
      0,
    );
    let mean = 0,
      slip = 0;
    for (const i of this.driven) {
      mean += d.omega[i]!;
      slip = Math.max(slip, Math.abs(d.slip[i]!));
    }
    if (this.driven.length) mean /= this.driven.length;
    const traction = cfg.tractionControl && slip > cfg.tractionSlip ? cfg.tractionSlip / slip : 1,
      drive = this.drivetrain.step(dt, this.input.throttle * traction, mean, cfg);
    for (let i = 0; i < this.wheelCount; i++) {
      const w = this.wheels[i]!,
        surface = this.contacts[i];
      let omega = d.omega[i]!;
      if (w.driven)
        omega +=
          ((drive / this.driven.length + cfg.differentialLock * (mean - omega)) * dt) / w.inertia;
      const braking =
        cfg.brakeTorque * Math.max(this.input.brake, w.handbrake ? this.input.handbrake : 0) +
        cfg.rollingResistance * d.normalForce[i]! * w.radius;
      const change = (braking * dt) / w.inertia;
      omega -= Math.sign(omega) * Math.min(Math.abs(omega), change);
      if (surface) {
        const tire = solveTire(
          this.world,
          this.chassis,
          w,
          surface,
          omega,
          d.normalForce[i]!,
          dt,
          cfg,
          activeWheels,
        );
        this.tireImpulses[i] = tire.impulse;
        omega = tire.omega;
        d.slip[i] = tire.slip;
        d.sideSlip[i] = tire.sideSlip;
        d.longitudinalForce[i] = tire.longitudinal;
        d.lateralForce[i] = tire.lateral;
      } else d.slip[i] = d.sideSlip[i] = d.longitudinalForce[i] = d.lateralForce[i] = 0;
      d.omega[i] = omega;
      d.spin[i] = d.spin[i]! + omega * dt;
    }
    // All tires use the same chassis velocity, preserving left-right symmetry on straight ground.
    for (let i = 0; i < this.wheelCount; i++) {
      const s = this.contacts[i],
        imp = this.tireImpulses[i];
      if (s && imp) reaction(this.world, this.chassis, s.body, s.point, imp);
    }
  }
  capture(): StateValue {
    return copyStateValue({
      chassis: this.chassis,
      model: this.model,
      configuration: this.configuration.snapshot(),
      input: this.input,
      drive: this.drivetrain.capture(),
      wheels: Object.fromEntries(columns.map((k) => [k, [...this.data[k]]])),
      contacts: this.contacts.map((s) => (s && this.world.hasBody(s.body) ? s : null)),
    });
  }
  restore(value: StateValue): void {
    const s = stateRecord(value);
    if (resolve(this.world, s.chassis) !== this.chassis)
      throw new RangeError("Invalid vehicle chassis");
    const input = inputValues(stateRecord(s.input), this.input),
      fields = stateRecord(s.wheels),
      values = columns.map((key) => {
        const v = stateArray(fields[key]);
        if (
          v.length !== this.wheelCount ||
          v.some((x) => typeof x !== "number" || !Number.isFinite(x))
        )
          throw new RangeError("Invalid wheel state");
        return v as readonly number[];
      });
    const entries = stateArray(s.contacts);
    if (entries.length !== this.wheelCount) throw new RangeError("Invalid wheel contacts");
    const contacts = entries.map((entry) => {
      if (entry === null) return undefined;
      const e = stateRecord(entry);
      return {
        body: resolve(this.world, e.body),
        point: readVector(e.point),
        normal: readVector(e.normal),
        heading: readVector(e.heading),
      };
    });
    const candidate = new Configuration(vehicleParameters, "object");
    candidate.restore(s.configuration);
    this.drivetrain.restore(s.drive);
    this.configuration.restore(s.configuration);
    this.input = input;
    columns.forEach((k, i) => this.data[k].set(values[i]!));
    for (let i = 0; i < this.wheelCount; i++) this.contacts[i] = contacts[i];
  }
}
