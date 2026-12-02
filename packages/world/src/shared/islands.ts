import type { RealArray } from "@ningy/physics-core";
import type { SparseIndex } from "@ningy/physics-core";
import {
  enumParameter,
  booleanParameter,
  numberParameter,
  type Values,
} from "@ningy/physics-config";
import type {
  FrameConstraints,
  CustomConstraints,
  ContactBatch,
  DistanceConstraints,
} from "@ningy/physics-constraints";
export const sleepParameters = {
  islandSleeping: booleanParameter(true, { description: "Sleep linked dynamic bodies together" }),
  sleepEnergyThreshold: numberParameter(0, 0, 1e12, {
    description: "Maximum per-body kinetic energy for sleep; zero disables",
    unit: "J",
  }),
  wakeImpulseThreshold: numberParameter(0, 0, 1e12, {
    description: "Minimum external impulse to wake a sleeping body",
    unit: "N s",
  }),
  wakePropagationMode: enumParameter(["island", "body"] as const, "island", {
    description: "Propagate explicit wake through the island or only the body",
  }),
  sleepingEnabled: booleanParameter(true, { description: "Enable island sleeping" }),
  linearSleepThreshold: numberParameter(0.035, 0, 1e6, {
    description: "Linear sleep threshold",
    unit: "m/s",
  }),
  angularSleepThreshold: numberParameter(0.035, 0, 1e6, {
    description: "Angular sleep threshold",
    unit: "rad/s",
  }),
  deformationSleepThreshold: numberParameter(1e-6, 0, 1e6, {
    description: "Maximum compliant joint extension speed for sleep",
    unit: "m/s",
  }),
  sleepDelay: numberParameter(0.5, 0, 1e6, {
    description: "Time below both sleep thresholds",
    unit: "s",
  }),
};
const ANCHORED = 1,
  MOVING_ANCHOR = 2,
  HAS_SLEEPING = 4,
  HAS_AWAKE = 8,
  DEFORMING = 16;
export interface IslandMotion {
  readonly linearLock?: RealArray;
  readonly linearSleepThreshold?: RealArray;
  readonly angularSleepThreshold?: RealArray;
  readonly sleepDelay?: RealArray;
  readonly invMass: RealArray;
  readonly gravityFactor: RealArray;
  readonly sleeping: RealArray;
  readonly quietTime: RealArray;
  readonly vx: RealArray;
  readonly vy: RealArray;
  readonly vz?: RealArray;
  readonly omega?: RealArray;
  readonly wx?: RealArray;
  readonly wy?: RealArray;
  readonly wz?: RealArray;
}
function angularSpeed2(f: IslandMotion, row: number): number {
  if (f.omega) return f.omega[row]! ** 2;
  return f.wx![row]! ** 2 + f.wy![row]! ** 2 + f.wz![row]! ** 2;
}
function linearSpeed2(f: IslandMotion, row: number): number {
  return f.vx[row]! ** 2 + f.vy[row]! ** 2 + (f.vz?.[row] ?? 0) ** 2;
}

/** Union-find over dynamic bodies. A static floor anchors independent islands without joining them. */
export class IslandGraph {
  private parent = new Int32Array(0);
  private sizes = new Int32Array(0);
  private head = new Int32Array(0);
  private next = new Int32Array(0);
  private component = new Int32Array(0);
  private anchoring = new Uint8Array(0);
  private rootFlags = new Uint8Array(0);
  private roots: number[] = [];
  get size(): number {
    return this.roots.length;
  }
  rebuild(
    index: SparseIndex,
    f: IslandMotion,
    contacts: ContactBatch,
    joints: DistanceConstraints<"joint">,
    frames: FrameConstraints,
    custom?: CustomConstraints,
  ): void {
    let max = -1;
    for (let row = 0; row < index.size; row++) max = Math.max(max, index.keyAt(row));
    if (max >= this.parent.length) {
      const cap = Math.max(16, max + 1, this.parent.length * 2);
      this.parent = new Int32Array(cap);
      this.sizes = new Int32Array(cap);
      this.head = new Int32Array(cap);
      this.next = new Int32Array(cap);
      this.component = new Int32Array(cap);
      this.anchoring = new Uint8Array(cap);
      this.rootFlags = new Uint8Array(cap);
    }
    this.roots.length = 0;
    for (let row = 0; row < index.size; row++) {
      const key = index.keyAt(row);
      this.parent[key] = f.invMass[row] ? key : -1;
      this.component[key] = -1;
      this.sizes[key] = 1;
      this.head[key] = -1;
      this.anchoring[key] = 0;
      this.rootFlags[key] = 0;
    }
    const c = contacts.data.fields,
      j = joints.data.fields;
    for (let i = 0; i < contacts.size; i++)
      if (!c.sensor[i]) this.edge(c.keyA[i]!, c.keyB[i]!, index, f);
    for (let i = 0; i < joints.size; i++) this.edge(j.keyA[i]!, j.keyB[i]!, index, f);
    const join = (a: number, b: number) => this.edge(a, b, index, f);
    frames.edges(join);
    custom?.edges(join);
    for (let row = 0; row < index.size; row++) {
      const key = index.keyAt(row);
      if (this.parent[key] === -1) continue;
      const root = this.find(key);
      this.component[key] = root;
      this.next[key] = this.head[root]!;
      this.head[root] = key;
      this.rootFlags[root] =
        this.rootFlags[root]! | this.anchoring[key]! | (f.sleeping[row] ? HAS_SLEEPING : HAS_AWAKE);
      if (root === key) this.roots.push(root);
    }
  }
  private find(key: number): number {
    while (this.parent[key] !== key) {
      const p = this.parent[key]!;
      key = this.parent[key] = this.parent[p]!;
    }
    return key;
  }
  private edge(a: number, b: number, index: SparseIndex, f: IslandMotion): void {
    const da = this.parent[a] !== -1,
      db = this.parent[b] !== -1;
    if (da && db) {
      let x = this.find(a),
        y = this.find(b);
      if (x === y) return;
      if (this.sizes[y]! > this.sizes[x]! || (this.sizes[y] === this.sizes[x] && y < x)) {
        const swap = x;
        x = y;
        y = swap;
      }
      this.parent[y] = x;
      this.sizes[x] = this.sizes[x]! + this.sizes[y]!;
      return;
    }
    if (da || db) {
      const key = da ? a : b,
        anchor = index.rowOf(da ? b : a);
      this.anchoring[key] = this.anchoring[key]! | ANCHORED;
      if (linearSpeed2(f, anchor) + angularSpeed2(f, anchor) > 0)
        this.anchoring[key] = ANCHORED | MOVING_ANCHOR;
    }
  }
  wake(key: number, index: SparseIndex, f: IslandMotion): void {
    const root = this.component[key] ?? -1;
    if (root < 0) return;
    this.wakeRoot(root, index, f);
  }
  private wakeRoot(root: number, index: SparseIndex, f: IslandMotion): void {
    for (let key = this.head[root]!; key >= 0; key = this.next[key]!) {
      const row = index.rowOf(key);
      f.sleeping[row] = 0;
      f.quietTime[row] = 0;
    }
  }
  synchronizeWake(index: SparseIndex, f: IslandMotion): void {
    for (const root of this.roots) {
      const flags = this.rootFlags[root]!;
      if (flags & MOVING_ANCHOR || (flags & HAS_SLEEPING && flags & HAS_AWAKE))
        this.wakeRoot(root, index, f);
    }
  }
  evaluate(
    joints: DistanceConstraints<"joint">,
    index: SparseIndex,
    f: IslandMotion,
    s: Values<typeof sleepParameters>,
    gravity: boolean | readonly number[],
    h: number,
    frames: FrameConstraints,
    custom?: CustomConstraints,
    energy?: (i: number) => number,
  ): void {
    if (!s.sleepingEnabled) return;
    const mark = (a: number, b: number, motor: boolean) => {
      if (motor) {
        const root = this.component[f.invMass[index.rowOf(a)] ? a : b]!;
        if (root >= 0) this.rootFlags[root] = this.rootFlags[root]! | DEFORMING;
      }
    };
    frames.edges(mark);
    custom?.edges(mark);
    const j = joints.data.fields;
    for (let n = 0; n < joints.size; n++)
      if (j.compliance[n]) {
        const a = index.rowOf(j.keyA[n]!),
          b = index.rowOf(j.keyB[n]!);
        const speed =
          (f.vx[b]! - f.vx[a]!) * j.nx[n]! +
          (f.vy[b]! - f.vy[a]!) * j.ny[n]! +
          (f.vz ? (f.vz[b]! - f.vz[a]!) * j.nz[n]! : 0);
        if (Math.abs(speed) > s.deformationSleepThreshold) {
          const root = this.component[f.invMass[a] ? j.keyA[n]! : j.keyB[n]!]!;
          if (root >= 0) this.rootFlags[root] = this.rootFlags[root]! | DEFORMING;
        }
      }
    const needsSupport = (i: number) =>
      typeof gravity === "boolean"
        ? gravity
        : gravity.some((g, k) => g !== 0 && !((f.linearLock?.[i] ?? 0) & (1 << k)));
    const sleepBody = (i: number) => {
      f.sleeping[i] = 1;
      f.vx[i] = f.vy[i] = 0;
      if (f.vz) f.vz[i] = 0;
      if (f.omega) f.omega[i] = 0;
      else {
        f.wx![i] = f.wy![i] = f.wz![i] = 0;
      }
    };
    const linear = s.linearSleepThreshold ** 2,
      angular = s.angularSleepThreshold ** 2;
    for (const root of this.roots) {
      const flags = this.rootFlags[root]!;
      let ready = true,
        quiet = true;
      for (let key = this.head[root]!; key >= 0; key = this.next[key]!) {
        const i = index.rowOf(key);
        if (
          flags & (MOVING_ANCHOR | DEFORMING) ||
          (!(flags & ANCHORED) && needsSupport(i) && f.gravityFactor[i] !== 0) ||
          (s.sleepEnergyThreshold > 0 && energy && energy(i) > s.sleepEnergyThreshold) ||
          linearSpeed2(f, i) >
            ((f.linearSleepThreshold?.[i] ?? -1) >= 0
              ? f.linearSleepThreshold![i]! ** 2
              : linear) ||
          angularSpeed2(f, i) >
            ((f.angularSleepThreshold?.[i] ?? -1) >= 0
              ? f.angularSleepThreshold![i]! ** 2
              : angular)
        ) {
          if (!s.islandSleeping) {
            f.sleeping[i] = 0;
            f.quietTime[i] = 0;
            continue;
          }
          quiet = false;
          break;
        }
        if (!f.sleeping[i]) {
          f.quietTime[i] = f.quietTime[i]! + h;
          if (f.quietTime[i]! < ((f.sleepDelay?.[i] ?? -1) >= 0 ? f.sleepDelay![i]! : s.sleepDelay))
            ready = false;
          else if (!s.islandSleeping) sleepBody(i);
        }
      }
      if (!s.islandSleeping) continue;
      if (!quiet) {
        this.wakeRoot(root, index, f);
        continue;
      }
      if (!ready) continue;
      for (let key = this.head[root]!; key >= 0; key = this.next[key]!) {
        const i = index.rowOf(key);
        sleepBody(i);
      }
    }
  }
  groups<T>(
    id: (key: number) => T,
    index: SparseIndex,
    f: IslandMotion,
  ): { bodies: T[]; sleeping: boolean }[] {
    return this.roots.map((root) => {
      const bodies: T[] = [];
      let sleeping = true;
      for (let key = this.head[root]!; key >= 0; key = this.next[key]!) {
        bodies.push(id(key));
        if (!f.sleeping[index.rowOf(key)]) sleeping = false;
      }
      return { bodies, sleeping };
    });
  }
}
