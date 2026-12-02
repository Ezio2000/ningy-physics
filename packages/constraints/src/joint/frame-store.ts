import {
  HandleTable,
  SparseIndex,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
  type Handle,
} from "@ningy/physics-core";
import {
  checkVector,
  multiplyQuaternion,
  type Quaternion,
  type Transform3D,
  type Vector3,
} from "@ningy/physics-math";
import { ConstraintRows } from "../row/rows.js";
import {
  degreesOfFreedom,
  makeFrameJoint,
  tuneFrameJoint,
  type FrameJointOptions,
  type FrameJointTuning,
  type FrameDefinition,
} from "./frame-parameters.js";
import { frameRows, type FrameState } from "./frame-rows.js";
export type JointHandle = Handle<"joint">;
const identity: Transform3D = { position: [0, 0, 0], orientation: [0, 0, 0, 1] };
function numbers(value: unknown, n: number): number[] {
  const v = stateArray(value) as number[];
  checkVector(v, n, "joint state");
  return [...v];
}
function orientation(value: unknown): Quaternion {
  const q = numbers(value, 4) as unknown as Quaternion;
  if (Math.abs(Math.hypot(...q) - 1) > 1e-9)
    throw new RangeError("Invalid saved joint orientation");
  return q;
}
function encoded(d: FrameDefinition, dim: number) {
  const axes = Object.fromEntries(
    degreesOfFreedom.flatMap((k, i) =>
      dim === 2 && (i === 2 || i === 3 || i === 4) ? [] : [[k, d.axes[i]]],
    ),
  );
  return {
    kind: d.kind,
    anchorA: d.anchorA.slice(0, dim),
    anchorB: d.anchorB.slice(0, dim),
    frameA: d.frameA,
    frameB: d.frameB,
    groundA: d.groundA.slice(0, dim),
    groundB: d.groundB.slice(0, dim),
    axes,
    length: d.rest,
    ratio: d.ratio,
    swingLimit: d.swingLimit,
    compliance: d.compliance,
    frequency: d.frequency,
    dampingRatio: d.dampingRatio,
    stiffness: d.stiffness,
    damping: d.damping,
    priority: d.priority,
    ...(Number.isFinite(d.breakForce) ? { breakForce: d.breakForce } : {}),
    ...(Number.isFinite(d.breakTorque) ? { breakTorque: d.breakTorque } : {}),
  };
}
export class FrameConstraints {
  private readonly slots = new SparseIndex();
  private readonly states: FrameState[] = [];
  private readonly order: number[] = [];
  private reorder = true;
  private wrenchWork = new Float64Array(0);
  constructor(
    private readonly handles: HandleTable<"joint">,
    private readonly dimension: 2 | 3,
  ) {}
  slotsInUse(): number[] {
    return this.slots.keys();
  }
  get size(): number {
    return this.states.length;
  }
  create(
    a: number,
    b: number,
    pa: Transform3D,
    pb: Transform3D,
    opts: FrameJointOptions<readonly number[]>,
  ): JointHandle {
    if (a === b) throw new RangeError("A joint needs distinct endpoints");
    const d = makeFrameJoint(opts, pa, pb, this.dimension);
    const id = this.handles.allocate();
    this.slots.add(id.index);
    this.states.push(
      this.fresh(
        a,
        b,
        d,
        multiplyQuaternion(pa.orientation, d.frameA),
        multiplyQuaternion(pb.orientation, d.frameB),
      ),
    );
    this.reorder = true;
    return id;
  }
  private fresh(
    a: number,
    b: number,
    definition: FrameDefinition,
    initialA: Quaternion,
    initialB: Quaternion,
  ): FrameState {
    return {
      keyA: a,
      keyB: b,
      definition,
      initialA,
      initialB,
      impulses: new Float64Array(20),
      previous: new Float64Array(3),
      turns: new Float64Array(3),
      coordinates: new Float64Array(6),
      force: [0, 0, 0],
      torque: [0, 0, 0],
      error: 0,
    };
  }
  private require(id: JointHandle): number {
    const i = this.slots.rowOf(this.handles.require(id));
    if (i < 0) throw new RangeError("Not a frame joint");
    return i;
  }
  has(id: JointHandle): boolean {
    return this.handles.has(id) && this.slots.rowOf(id.index) >= 0;
  }
  configure(id: JointHandle, patch: FrameJointTuning): void {
    const state = this.states[this.require(id)]!,
      next = tuneFrameJoint(state.definition, patch, this.dimension);
    state.definition = next;
    state.impulses.fill(0);
    this.reorder = true;
  }
  destroy(id: JointHandle): void {
    const i = this.require(id);
    this.slots.remove(id.index);
    this.states[i] = this.states[this.size - 1]!;
    this.states.pop();
    this.handles.release(id);
    this.reorder = true;
  }
  forget(key: number): void {
    for (let i = this.size - 1; i >= 0; i--) {
      const s = this.states[i]!;
      if (s.keyA === key || s.keyB === key) this.destroy(this.handles.at(this.slots.keyAt(i))!);
    }
  }
  endpoints(id: JointHandle): readonly [number, number] {
    const s = this.states[this.require(id)]!;
    return [s.keyA, s.keyB];
  }
  shiftCenter(key: number, delta: Vector3): void {
    const shifted = (r: Vector3): Vector3 => [r[0] - delta[0], r[1] - delta[1], r[2] - delta[2]];
    for (const s of this.states) {
      if (s.keyA !== key && s.keyB !== key) continue;
      const d = s.definition;
      s.definition = {
        ...d,
        ...(s.keyA === key ? { anchorA: shifted(d.anchorA) } : { anchorB: shifted(d.anchorB) }),
      };
      s.impulses.fill(0);
    }
  }
  localFrames(id: JointHandle) {
    const s = this.states[this.require(id)]!,
      d = s.definition;
    return {
      kind: d.kind,
      frameA: { position: [...d.anchorA] as Vector3, orientation: [...d.frameA] as Quaternion },
      frameB: { position: [...d.anchorB] as Vector3, orientation: [...d.frameB] as Quaternion },
    };
  }
  feedback(id: JointHandle) {
    const s = this.states[this.require(id)]!;
    return {
      force: [...s.force] as Vector3,
      torque: [...s.torque] as Vector3,
      coordinates: [...s.coordinates],
      error: s.error,
    };
  }
  get maximumError(): number {
    let n = 0;
    for (const s of this.states) n = Math.max(n, s.error);
    return n;
  }
  edges(visit: (a: number, b: number, motor: boolean) => void): void {
    for (const s of this.states)
      visit(
        s.keyA,
        s.keyB,
        s.definition.axes.some((a) => a.drive !== undefined),
      );
  }
  compile(
    batch: ConstraintRows,
    index: SparseIndex,
    pose: (row: number) => Transform3D,
    dt: number,
    bias: number,
    maxBias: number,
  ): void {
    batch.clear();
    if (this.reorder) {
      this.order.length = 0;
      for (let i = 0; i < this.size; i++) this.order.push(i);
      this.order.sort(
        (a, b) =>
          this.states[b]!.definition.priority - this.states[a]!.definition.priority ||
          this.slots.keyAt(a) - this.slots.keyAt(b),
      );
      this.reorder = false;
    }
    for (const i of this.order) {
      const s = this.states[i]!,
        a = index.rowOf(s.keyA),
        b = index.rowOf(s.keyB);
      frameRows(batch, s, i, a, b, pose(a), pose(b), this.dimension, dt, bias, maxBias);
    }
  }
  /** Cache solved impulses and accumulate wrench on B, expressed about its center. */
  finish(rows: ConstraintRows, dt: number, end = rows.size): void {
    const f = rows.data.fields;
    if (this.wrenchWork.length < 6 * this.size)
      this.wrenchWork = new Float64Array(Math.max(6 * this.size, this.wrenchWork.length * 2));
    const forces = this.wrenchWork;
    forces.fill(0, 0, 6 * this.size);
    for (const s of this.states) s.impulses.fill(0);
    for (let i = 0; i < end; i++) {
      const s = this.states[f.joint[i]!]!,
        lambda = f.impulse[i]!,
        j = f.joint[i]! * 6,
        scale = lambda / dt;
      s.impulses[f.channel[i]!] = lambda;
      forces[j] = forces[j]! + scale * f.lbx[i]!;
      forces[j + 1] = forces[j + 1]! + scale * f.lby[i]!;
      forces[j + 2] = forces[j + 2]! + scale * f.lbz[i]!;
      forces[j + 3] = forces[j + 3]! + scale * f.abx[i]!;
      forces[j + 4] = forces[j + 4]! + scale * f.aby[i]!;
      forces[j + 5] = forces[j + 5]! + scale * f.abz[i]!;
    }
    for (let i = this.size - 1; i >= 0; i--) {
      const s = this.states[i]!,
        j = 6 * i;
      s.force = [forces[j]!, forces[j + 1]!, forces[j + 2]!];
      s.torque = [forces[j + 3]!, forces[j + 4]!, forces[j + 5]!];
      if (
        Math.hypot(...s.force) > s.definition.breakForce ||
        Math.hypot(...s.torque) > s.definition.breakTorque
      )
        this.destroy(this.handles.at(this.slots.keyAt(i))!);
    }
  }
  capture(): StateValue {
    return copyStateValue(
      this.states.map((s, i) => ({
        slot: this.slots.keyAt(i),
        a: s.keyA,
        b: s.keyB,
        definition: encoded(s.definition, this.dimension),
        initialA: s.initialA,
        initialB: s.initialB,
        impulses: [...s.impulses],
        previous: [...s.previous],
        turns: [...s.turns],
        coordinates: [...s.coordinates],
        force: s.force,
        torque: s.torque,
        error: s.error,
      })),
    );
  }
  load(input: unknown, validate: (key: number) => void): void {
    if (this.size) throw new Error("Expected empty frame store");
    for (const raw of stateArray(input)) {
      const v = stateRecord(raw);
      if (
        typeof v.slot !== "number" ||
        !this.handles.at(v.slot) ||
        typeof v.a !== "number" ||
        typeof v.b !== "number" ||
        v.a === v.b ||
        typeof v.error !== "number" ||
        !Number.isFinite(v.error) ||
        v.error < 0
      )
        throw new RangeError("Invalid saved frame joint");
      validate(v.a);
      validate(v.b);
      const options = stateRecord(v.definition),
        d = makeFrameJoint(
          options as unknown as FrameJointOptions<readonly number[]>,
          identity,
          identity,
          this.dimension,
        ),
        s = this.fresh(
          v.a,
          v.b,
          { ...d, frameA: orientation(options.frameA), frameB: orientation(options.frameB) },
          orientation(v.initialA),
          orientation(v.initialB),
        );
      s.impulses.set(numbers(v.impulses, 20));
      s.previous.set(numbers(v.previous, 3));
      s.turns.set(numbers(v.turns, 3));
      s.coordinates.set(numbers(v.coordinates, 6));
      s.force = numbers(v.force, 3) as unknown as Vector3;
      s.torque = numbers(v.torque, 3) as unknown as Vector3;
      s.error = v.error;
      this.slots.add(v.slot);
      this.states.push(s);
    }
  }
}
