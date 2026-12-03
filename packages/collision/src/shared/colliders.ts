import { SceneQueryIndex } from "../query/scene-index.js";
import { CollisionDispatch, discreteRule, type DispatchShape } from "../narrowphase/dispatch.js";
import type { RealArray } from "@ningy/physics-core";
import {
  ColliderMaterials,
  PhysicsMaterial,
  decodeMixedMaterial,
  materialParameters,
  type MaterialOptions,
  type MaterialPatch,
} from "../material/material.js";
import type { CollisionHooks, CollisionProxyInfo } from "./filter.js";
import {
  createContactGeometry,
  type ContactGeometry,
  type ContactVisitor,
} from "../contact/geometry.js";
import { CollisionPolicy } from "./policy.js";
import { ContactReduction } from "../contact/reduction.js";
import { compositeContacts } from "../midphase/aggregate-contact.js";
import { boundsAt } from "../broadphase/proxy-bounds.js";
import { Vector3, rotateVector, type Transform3D } from "@ningy/physics-math";
import { aggregateRay } from "../midphase/aggregate-query.js";
import { CompoundCollider, saveAggregates, loadAggregates } from "../midphase/compound-collider.js";
import { convexContacts } from "../narrowphase/contact-patch.js";

import {
  PointSupport,
  convexPlaneContacts,
  type PlaneSurface,
} from "../narrowphase/convex-contact.js";
import { ConvexProxy } from "../narrowphase/support.js";
import { castConvex } from "../ccd/convex-cast.js";
import { loadAdvanced, saveAdvanced } from "../narrowphase/proxy-state.js";
import { box2D, box3D, circle, sphere, supportPoint, OrientedBox } from "@ningy/physics-geometry";
import { BoxManifold } from "../box/manifold.js";
import { SweepAndPrune, type BroadPhase } from "../broadphase/strategies.js";
import {
  SparseIndex,
  integer,
  positive,
  copyStateValue,
  stateRecord,
  stateArray,
  type StateValue,
} from "@ningy/physics-core";

import { Float64Columns } from "@ningy/physics-memory";

export interface ColliderInspection extends CollisionProxyInfo {
  readonly shape:
    import("@ningy/physics-geometry").Shape2D | import("@ningy/physics-geometry").Shape3D;
  readonly pose: Transform3D;
  readonly bounds: import("@ningy/physics-geometry").Aabb | undefined;
}
export interface ColliderOptions extends MaterialOptions {
  readonly group?: number;
  readonly layer?: number;
  readonly mask?: number;
  readonly sensor?: boolean;
}
export {
  createContactGeometry,
  type ContactGeometry,
  type ContactVisitor,
} from "../contact/geometry.js";
const columns = [
  "x",
  "y",
  "z",
  "radius",
  "extentX",
  "extentY",
  "extentZ",
  "nx",
  "ny",
  "nz",
  "friction",
  "restitution",
  "layer",
  "mask",
  "sensor",
] as const;
export type ProxyFields = Readonly<Record<(typeof columns)[number], Float64Array>>;
export interface ColliderPose {
  readonly motion?: RealArray;
  readonly x: RealArray;
  readonly y: RealArray;
  readonly z?: RealArray;
  readonly angle?: RealArray;
  readonly qx?: RealArray;
  readonly qy?: RealArray;
  readonly qz?: RealArray;
  readonly qw?: RealArray;
}
export interface RayHit {
  readonly key: number;
  readonly distance: number;
}

/** Cached world-space proxies. A radius of zero encodes an infinite static half-space. */
export abstract class ColliderStore {
  readonly index = new SparseIndex();
  readonly sceneIndex = new SceneQueryIndex();
  abstract readonly dimension: 2 | 3;
  private aggregates: (CompoundCollider | undefined)[] = [];
  aggregateAt(row: number): CompoundCollider | undefined {
    return this.aggregates[row];
  }
  private advanced: (ConvexProxy | undefined)[] = [];
  private readonly basic = new Map<number, ConvexProxy>();
  private motions = new Float64Array(0);
  readonly policy: CollisionPolicy;
  readonly materials = new ColliderMaterials();
  hooks: CollisionHooks = {};
  dispatch: CollisionDispatch | undefined;
  private poseIndex: SparseIndex | undefined;
  private poseFields: ColliderPose | undefined;
  private tags = new Map<number, { type: string; parameters: StateValue }>();
  private groups: number[] = [];
  get convexQuery() {
    return this.policy.query;
  }
  private readonly reduction = new ContactReduction();
  private readonly supportWork = supportPoint();
  advancedAt(row: number): ConvexProxy | undefined {
    return this.advanced[row];
  }
  /** Borrow a posed convex support for an indexed finite collider. */
  convexAt(row: number): ConvexProxy {
    const f = this.data.fields,
      box = this.boxes[row],
      advanced = this.advanced[row];
    if (advanced) return advanced;
    let p = this.basic.get(row);
    if (!p) {
      const r = f.radius[row]!;
      if (!r) throw new RangeError("A plane has no finite support");
      p =
        this.dimension === 2
          ? ConvexProxy.planar(box ? box2D([box.half[0]!, box.half[1]!]) : circle(r))
          : ConvexProxy.spatial(
              box ? box3D([box.half[0]!, box.half[1]!, box.half[2]!]) : sphere(r),
            );
      this.basic.set(row, p);
    }
    p.x = f.x[row]!;
    p.y = f.y[row]!;
    p.z = f.z[row]!;
    if (box) p.axes.set(box.axes);
    return p;
  }
  describe(row: number, pose: Transform3D): ColliderInspection {
    const f = this.data.fields,
      info = this.proxyInfo(row);
    if (!f.radius[row]) {
      const p = this.planeAt(row);
      return {
        ...info,
        shape: { kind: "half-space" as const, normal: p.normal },
        pose: { position: p.position, orientation: [0, 0, 0, 1] as const },
        bounds: undefined,
      };
    }
    const geometry = this.aggregates[row] ?? this.convexAt(row),
      center = geometry.center;
    return {
      ...info,
      shape: geometry.shape,
      pose: {
        position: Vector3.subtract(pose.position, rotateVector(pose.orientation, center)),
        orientation: pose.orientation,
      },
      bounds: boundsAt(f, row),
    };
  }
  tagShape(key: number, type: string, parameters: StateValue): void {
    if (!type || this.index.rowOf(key) < 0) throw new RangeError("Invalid custom shape tag");
    this.tags.set(key, { type, parameters: copyStateValue(parameters) });
  }
  shapeType(row: number): string {
    return (
      this.tags.get(this.index.keyAt(row))?.type ??
      this.aggregates[row]?.shape.kind ??
      this.advanced[row]?.shape.kind ??
      (this.boxes[row]
        ? "box"
        : this.data.fields.radius[row]
          ? this.dimension === 2
            ? "circle"
            : "sphere"
          : "half-space")
    );
  }
  dispatchShape(row: number, pose?: Transform3D): DispatchShape {
    const key = this.index.keyAt(row),
      f = this.data.fields,
      tag = this.tags.get(key);
    if (!pose) {
      const p = this.poseFields!,
        i = this.poseIndex!.rowOf(key),
        a = p.angle?.[i];
      pose = {
        position: [f.x[row]!, f.y[row]!, f.z[row]!],
        orientation:
          a === undefined
            ? [p.qx?.[i] ?? 0, p.qy?.[i] ?? 0, p.qz?.[i] ?? 0, p.qw?.[i] ?? 1]
            : [0, 0, Math.sin(a / 2), Math.cos(a / 2)],
      };
    }
    const info = this.describe(row, pose);
    return {
      key,
      type: this.shapeType(row),
      center: pose.position,
      shape: info.shape,
      pose: info.pose,
      ...(tag ? { parameters: copyStateValue(tag.parameters) } : {}),
    };
  }
  massGeometry(key: number) {
    const row = this.index.rowOf(key);
    if (row < 0 || !this.data.fields.radius[row]) return;
    return this.aggregates[row] ?? this.convexAt(row);
  }
  /** Build new support data before changing an installed collider. Its body transform is synchronized at the next query. */
  prepareCenter(key: number, center: Vector3): () => void {
    const row = this.index.rowOf(key),
      geometry = this.massGeometry(key);
    if (!geometry) throw new RangeError("A center override requires finite geometry");
    const shape = geometry.shape,
      centered = center.every((x) => x === 0);
    let aggregate: CompoundCollider | undefined,
      advanced: ConvexProxy | undefined,
      box: OrientedBox | undefined,
      radius: number;
    if (shape.kind === "compound" || shape.kind === "mesh" || shape.kind === "heightfield") {
      aggregate = new CompoundCollider(shape, center);
      radius = aggregate.radius;
    } else if (centered && shape.kind === "box") {
      box = new OrientedBox(shape.halfExtents);
      radius = Math.hypot(...shape.halfExtents);
    } else if (centered && (shape.kind === "sphere" || shape.kind === "circle"))
      radius = shape.radius;
    else {
      advanced =
        this.dimension === 2
          ? ConvexProxy.planar(
              shape as import("@ningy/physics-geometry").ConvexShape2D,
              undefined,
              [center[0], center[1]],
            )
          : ConvexProxy.spatial(
              shape as import("@ningy/physics-geometry").ConvexShape3D,
              undefined,
              center,
            );
      radius = advanced.radius;
    }
    return () => {
      this.aggregates[row] = aggregate;
      this.advanced[row] = advanced;
      this.boxes[row] = box;
      this.basic.delete(row);
      this.data.fields.radius[row] = radius;
      this.updateBounds(row, box, radius);
      this.isDirty = true;
      this.sceneIndex.invalidate();
    };
  }
  planeAt(row: number): PlaneSurface {
    const f = this.data.fields;
    return {
      position: [f.x[row]!, f.y[row]!, f.z[row]!],
      normal: [f.nx[row]!, f.ny[row]!, f.nz[row]!],
    };
  }
  private readonly boxes: (OrientedBox | undefined)[] = [];
  private readonly manifolds = new BoxManifold();
  boxAt(i: number): OrientedBox | undefined {
    return this.boxes[i];
  }
  readonly data: Float64Columns<(typeof columns)[number]>;
  private readonly finite: number[] = [];
  private readonly planes: number[] = [];
  private isDirty = true;
  private readonly scratch = createContactGeometry();
  abstract readonly stateKind: string;
  captureState(): StateValue {
    return {
      keys: this.index.keys(),
      columns: this.data.captureState(),
      materials: this.materials.capture(),
      groups: [...this.groups],
      ...(this.tags.size
        ? { shapeTags: [...this.tags].map(([key, t]) => [key, t.type, t.parameters]) }
        : {}),
      advanced: saveAdvanced(this.advanced),
      aggregates: saveAggregates(this.aggregates),
      boxes: this.boxes.map((box) =>
        box
          ? { half: Array.from(box.half.subarray(0, box.dimension)), axes: Array.from(box.axes) }
          : null,
      ),
      dirty: this.isDirty,
      finite: this.isDirty ? [] : [...this.finite],
      planes: this.isDirty ? [] : [...this.planes],
      candidates: this.candidateCount,
    };
  }
  loadState(input: StateValue, validate?: (key: number) => void): void {
    if (this.index.size) throw new Error("Expected an empty collider store");
    const saved = stateRecord(input);
    this.data.loadState(copyStateValue(saved.columns));
    const n = this.data.size;
    this.index.restoreKeys(saved.keys, n, validate);
    this.materials.load(saved.materials, n);
    for (const raw of stateArray(saved.shapeTags ?? [])) {
      const [key, type, param] = stateArray(raw);
      if (typeof key !== "number" || typeof type !== "string" || this.tags.has(key))
        throw new RangeError("Invalid saved shape tag");
      this.tagShape(key, type, copyStateValue(param));
    }
    this.groups =
      saved.groups === undefined
        ? Array<number>(n).fill(0)
        : stateArray(saved.groups).map((v) => {
            if (typeof v !== "number") throw new TypeError("Invalid saved collision group");
            return integer(v, -0x80000000, 0x7fffffff, "group");
          });
    if (this.groups.length !== n) throw new RangeError("Collider group count mismatch");
    this.aggregates = loadAggregates(saved.aggregates, n);
    this.advanced = loadAdvanced(saved.advanced, this.dimension, n);
    const boxes = stateArray(saved.boxes);
    if (
      boxes.length !== n ||
      typeof saved.dirty !== "boolean" ||
      typeof saved.candidates !== "number"
    )
      throw new RangeError("Invalid proxy archive");
    this.candidateCount = integer(saved.candidates, 0, Number.MAX_SAFE_INTEGER, "candidates");
    this.isDirty = saved.dirty;
    const seen = new Set<number>();
    for (const [array, raw, plane] of [
      [this.finite, saved.finite, false],
      [this.planes, saved.planes, true],
    ] as const)
      for (const key of stateArray(raw)) {
        if (
          typeof key !== "number" ||
          !Number.isInteger(key) ||
          key < 0 ||
          key >= n ||
          seen.has(key) ||
          (this.data.fields.radius[key] === 0) !== plane
        )
          throw new RangeError("Invalid broad-phase partition");
        seen.add(key);
        array.push(key);
      }
    if (!this.isDirty && seen.size !== n) throw new RangeError("Incomplete broad-phase partition");
    const f = this.data.fields;
    for (let i = 0; i < n; i++) {
      const r = f.radius[i]!;
      const surface = this.aggregates[i];
      if (surface) {
        if (
          this.dimension !== 3 ||
          this.advanced[i] ||
          boxes[i] !== null ||
          Math.abs(r - surface.radius) > r * 1e-10
        )
          throw new RangeError("Invalid aggregate row");
        surface.setPose(f.x[i]!, f.y[i]!, f.z[i]!, ...surface.orientation);
      }
      const shape = this.advanced[i];
      if (shape) {
        if (boxes[i] !== null || Math.abs(r - shape.radius) > shape.radius * 1e-10)
          throw new RangeError("Invalid saved convex radius");
        shape.x = f.x[i]!;
        shape.y = f.y[i]!;
        shape.z = f.z[i]!;
      }
      if (
        r < 0 ||
        f.friction[i]! < 0 ||
        f.restitution[i]! < 0 ||
        f.restitution[i]! > 1 ||
        (f.sensor[i] !== 0 && f.sensor[i] !== 1)
      )
        throw new RangeError("Invalid collider material or radius");
      integer(f.layer[i]!, 0, 0xffffffff, "saved layer");
      integer(f.mask[i]!, 0, 0xffffffff, "saved mask");
      if (!r && Math.abs(Math.hypot(f.nx[i]!, f.ny[i]!, f.nz[i]!) - 1) > 1e-9)
        throw new RangeError("Invalid plane normal");
      if (boxes[i] === null) {
        this.boxes.push(undefined);
        continue;
      }
      const box = stateRecord(boxes[i]),
        h = stateArray(box.half),
        axes = stateArray(box.axes);
      if (
        h.length !== (this.stateKind === "colliders-2d/1" ? 2 : 3) ||
        axes.length !== 9 ||
        axes.some((v) => typeof v !== "number" || !Number.isFinite(v))
      )
        throw new RangeError("Invalid box archive");
      const frame = new OrientedBox(
        h as readonly [number, number] | readonly [number, number, number],
      );
      frame.axes.set(axes as number[]);
      if (Math.abs(Math.hypot(...frame.half) - r) > 1e-9 * r)
        throw new RangeError("Invalid box radius");
      for (let j = 0; j < 3; j++)
        for (let k = 0; k <= j; k++)
          if (
            Math.abs(
              frame.dotAxis(j, frame.axes[3 * k]!, frame.axes[3 * k + 1]!, frame.axes[3 * k + 2]!) -
                Number(j === k),
            ) > 1e-9
          )
            throw new RangeError("Invalid box axes");
      this.boxes.push(frame);
    }
  }
  motionAt(row: number): number {
    return this.motions[row] ?? 2;
  }
  proxyInfo(row: number): CollisionProxyInfo {
    const f = this.data.fields,
      m = this.motions[row];
    return {
      key: this.index.keyAt(row),
      group: this.groups[row]!,
      layer: f.layer[row]!,
      mask: f.mask[row]!,
      sensor: !!f.sensor[row],
      motion: m === 0 ? "static" : m === 1 ? "kinematic" : "dynamic",
    };
  }
  groupForces(a: number, b: number): boolean {
    return this.groups[a]! > 0 && this.groups[a] === this.groups[b];
  }
  pairAllowed(a: number, b: number): boolean {
    const f = this.data.fields,
      g = this.groups[a]!,
      allowed =
        g && g === this.groups[b]
          ? g > 0
          : !!(f.layer[a]! & f.mask[b]!) && !!(f.layer[b]! & f.mask[a]!);
    return allowed && (!this.hooks.pair || this.hooks.pair(this.proxyInfo(a), this.proxyInfo(b)));
  }
  mixContact(a: number, b: number, c: ContactGeometry): void {
    const f = this.data.fields,
      m = this.materials.combine(a, b, f);
    if (m) {
      c.material = m;
      c.friction = m.dynamicFriction;
      c.restitution = m.restitution;
    } else {
      delete c.material;
      c.friction = Math.sqrt(f.friction[a]!) * Math.sqrt(f.friction[b]!);
      c.restitution = Math.max(f.restitution[a]!, f.restitution[b]!);
    }
  }
  modified(c: Readonly<ContactGeometry>): ContactGeometry | undefined {
    if (!this.hooks.modify) return c;
    const p = { ...c };
    if (this.hooks.modify(p) === false) return;
    if (
      p.a !== c.a ||
      p.b !== c.b ||
      p.subshapeA !== c.subshapeA ||
      p.subshapeB !== c.subshapeB ||
      !Number.isFinite(p.depth) ||
      p.depth < 0 ||
      !Number.isFinite(p.friction) ||
      p.friction < 0 ||
      !(p.restitution >= 0 && p.restitution <= 1) ||
      typeof p.sensor !== "boolean" ||
      Math.abs(Math.hypot(p.nx, p.ny, p.nz) - 1) > 1e-8 ||
      ![p.nx, p.ny, p.nz, p.rax, p.ray, p.raz, p.rbx, p.rby, p.rbz].every(Number.isFinite)
    )
      throw new RangeError("Invalid modified contact");
    if (p.material !== c.material && p.material) p.material = decodeMixedMaterial(p.material);
    return p;
  }
  configure(key: number, o: ColliderOptions): void {
    const row = this.index.rowOf(key);
    if (row < 0) throw new RangeError("Body has no collider");
    const f = this.data.fields,
      layer = integer(o.layer ?? f.layer[row]!, 0, 0xffffffff, "layer"),
      mask = integer(o.mask ?? f.mask[row]!, 0, 0xffffffff, "mask"),
      group = integer(o.group ?? this.groups[row]!, -0x80000000, 0x7fffffff, "group");
    if (o.sensor !== undefined && typeof o.sensor !== "boolean")
      throw new TypeError("Invalid collider sensor");
    this.materials.update(row, f, o);
    f.layer[row] = layer;
    f.mask[row] = mask;
    this.groups[row] = group;
    if (o.sensor !== undefined) f.sensor[row] = Number(o.sensor);
  }
  setMaterial(key: number, material: PhysicsMaterial, patch: MaterialPatch = {}): void {
    const i = this.index.rowOf(key);
    if (i < 0) throw new RangeError("Body has no collider");
    this.materials.assign(i, material, patch);
  }
  candidateCount = 0;
  constructor(
    broadPhase: BroadPhase = new SweepAndPrune(),
    options: number | import("@ningy/physics-memory").ColumnOptions = 16,
  ) {
    this.data = new Float64Columns(columns, options);
    this.policy = new CollisionPolicy(broadPhase);
  }

  protected insert(
    key: number,
    radius: number,
    nx: number,
    ny: number,
    nz: number,
    options: ColliderOptions,
    box?: OrientedBox,
    advanced?: ConvexProxy,
    aggregate?: CompoundCollider,
  ): void {
    const friction = materialParameters.dynamicFriction.parse(
      options.friction ?? materialParameters.dynamicFriction.defaultValue,
    );
    const restitution = materialParameters.restitution.parse(
      options.restitution ?? materialParameters.restitution.defaultValue,
    );
    const layer = integer(options.layer ?? 1, 0, 0xffffffff, "layer"),
      mask = integer(options.mask ?? 0xffffffff, 0, 0xffffffff, "mask");
    if (options.sensor !== undefined && typeof options.sensor !== "boolean")
      throw new TypeError("Expected a boolean sensor flag");
    const binding = this.materials.bind(options),
      group = integer(options.group ?? 0, -0x80000000, 0x7fffffff, "collision group");
    this.data.ensureAdditional();
    const i = this.index.add(key);
    this.materials.append(binding);
    this.groups.push(group);
    this.data.append();
    const f = this.data.fields;
    f.radius[i] = radius;
    this.boxes.push(box);
    this.advanced.push(advanced);
    this.aggregates.push(aggregate);
    this.updateBounds(i, box, radius);
    f.nx[i] = nx;
    f.ny[i] = ny;
    f.nz[i] = nz;
    f.friction[i] = friction;
    f.restitution[i] = restitution;
    f.layer[i] = layer;
    f.mask[i] = mask;
    f.sensor[i] = options.sensor ? 1 : 0;
    this.isDirty = true;
    this.sceneIndex.invalidate();
  }
  remove(key: number): void {
    this.tags.delete(key);
    const row = this.index.remove(key);
    if (row >= 0) {
      this.materials.remove(row);
      this.groups[row] = this.groups[this.groups.length - 1]!;
      this.groups.pop();
      this.boxes[row] = this.boxes[this.boxes.length - 1];
      this.boxes.pop();
      this.advanced[row] = this.advanced[this.advanced.length - 1];
      this.advanced.pop();
      this.aggregates[row] = this.aggregates[this.aggregates.length - 1];
      this.aggregates.pop();
      this.basic.delete(row);
      this.basic.delete(this.advanced.length);
      this.data.remove(row);
      this.isDirty = true;
      this.sceneIndex.invalidate();
    }
  }
  private updateBounds(i: number, box: OrientedBox | undefined, radius: number): void {
    const f = this.data.fields;
    const agg = this.aggregates[i];
    if (agg) {
      const b = agg.bounds;
      f.extentX[i] = Math.max(agg.x - b.minX, b.maxX - agg.x);
      f.extentY[i] = Math.max(agg.y - b.minY, b.maxY - agg.y);
      f.extentZ[i] = Math.max(agg.z - b.minZ, b.maxZ - agg.z);
      return;
    }
    const p = this.advanced[i];
    if (p) {
      const w = this.supportWork;
      for (let axis = 0; axis < this.dimension; axis++) {
        const x = Number(axis === 0),
          y = Number(axis === 1),
          z = Number(axis === 2);
        p.support(x, y, z, w);
        const hi = x * w.x + y * w.y + z * w.z;
        p.support(-x, -y, -z, w);
        const lo = x * w.x + y * w.y + z * w.z,
          extent = Math.max(hi, -lo) + p.margin;
        if (axis === 0) f.extentX[i] = extent;
        else if (axis === 1) f.extentY[i] = extent;
        else f.extentZ[i] = extent;
      }
      if (this.dimension === 2) f.extentZ[i] = 0;
      return;
    }
    f.extentX[i] = box ? box.projectionRadius(1, 0, 0) : radius;
    f.extentY[i] = box ? box.projectionRadius(0, 1, 0) : radius;
    f.extentZ[i] = box ? box.projectionRadius(0, 0, 1) : radius;
  }
  sync(index: SparseIndex, p: ColliderPose, wake?: (key: number) => void): void {
    if (this.motions.length < this.index.size) this.motions = new Float64Array(this.data.capacity);
    this.sceneIndex.invalidate();
    this.poseIndex = index;
    this.poseFields = p;
    const f = this.data.fields,
      single = p.qw instanceof Float32Array;
    for (let i = 0; i < this.index.size; i++) {
      const row = index.rowOf(this.index.keyAt(i));
      this.motions[i] = p.motion?.[row] ?? 2;
      let qx = p.qx?.[row] ?? 0,
        qy = p.qy?.[row] ?? 0,
        qz = p.qz?.[row] ?? 0,
        qw = p.qw?.[row] ?? 1;
      if (single) {
        const n = 1 / Math.hypot(qx, qy, qz, qw);
        qx *= n;
        qy *= n;
        qz *= n;
        qw *= n;
      }
      if (this.materials.sync(i, f, p.angle?.[row], qx, qy, qz, qw)) wake?.(this.index.keyAt(i));
      f.x[i] = p.x[row]!;
      f.y[i] = p.y[row]!;
      if (p.z) f.z[i] = p.z[row]!;
      const agg = this.aggregates[i];
      if (agg) {
        agg.setPose(f.x[i]!, f.y[i]!, f.z[i]!, qx, qy, qz, qw);
        this.updateBounds(i, undefined, f.radius[i]!);
        continue;
      }
      const box = this.boxes[i];
      const shape = this.advanced[i];
      if (shape) {
        if (p.angle) shape.setPlanar(f.x[i]!, f.y[i]!, p.angle[row]!);
        else shape.setSpatial(f.x[i]!, f.y[i]!, f.z[i]!, qx, qy, qz, qw);
        this.updateBounds(i, undefined, f.radius[i]!);
        continue;
      }
      if (!box) continue;
      if (p.angle) box.setAngle(p.angle[row]!);
      else if (p.qw) box.setQuaternion(qx, qy, qz, qw);
      this.updateBounds(i, box, f.radius[i]!);
    }
  }
  /** Finite intervals are sorted by their left endpoint. Half-spaces stay outside the sort. */
  private readonly orderedPairs: {
    a: number;
    b: number;
    lo: number;
    hi: number;
    plane: boolean;
  }[] = [];
  detect(visit: ContactVisitor, ordered = false): void {
    const f = this.data.fields;
    if (this.isDirty) {
      this.finite.length = 0;
      this.planes.length = 0;
      for (let i = 0; i < this.index.size; i++)
        (f.radius[i] === 0 ? this.planes : this.finite).push(i);
      this.isDirty = false;
    }
    this.manifolds.axisTolerance = this.policy.settings.degenerateGeometryTolerance;
    this.candidateCount = 0;
    const order = this.orderedPairs;
    let count = 0;
    const pair = (a: number, b: number, plane: boolean) => {
      if (!ordered) {
        this.test(a, b, plane, visit);
        return;
      }
      const ka = this.index.keyAt(a),
        kb = this.index.keyAt(b),
        p = order[count] ?? (order[count] = { a, b, lo: 0, hi: 0, plane });
      p.a = a;
      p.b = b;
      p.lo = Math.min(ka, kb);
      p.hi = Math.max(ka, kb);
      p.plane = plane;
      count++;
    };
    this.policy.active.pairs(
      this.policy.bounds({ ...f, motion: this.motions }, this.index.size),
      this.finite,
      (a, b) => {
        if (this.index.keyAt(a) < this.index.keyAt(b)) pair(a, b, false);
        else pair(b, a, false);
      },
    );
    for (const a of this.finite) for (const b of this.planes) pair(a, b, true);
    if (ordered) {
      order.length = count;
      order.sort((a, b) => a.lo - b.lo || a.hi - b.hi);
      for (const p of order) this.test(p.a, p.b, p.plane, visit);
    }
  }
  protected abstract roundPair(f: ProxyFields, a: number, b: number, out: ContactGeometry): boolean;
  private test(a: number, b: number, plane: boolean, visit: ContactVisitor): void {
    const f = this.data.fields,
      c = this.scratch;
    if (!this.pairAllowed(a, b)) return;
    if (
      !this.aggregates[a] &&
      !this.aggregates[b] &&
      this.hooks.subshape &&
      !this.hooks.subshape(this.index.keyAt(a), 0, this.index.keyAt(b), 0)
    )
      return;
    this.candidateCount++;
    c.subshapeA = 0;
    c.subshapeB = 0;
    c.a = this.index.keyAt(a);
    c.b = this.index.keyAt(b);
    this.mixContact(a, b, c);
    c.sensor = !!(f.sensor[a] || f.sensor[b]);
    const max = this.policy.settings.maximumManifoldPoints,
      generation =
        this.policy.generationDistance +
        (this.boxes[a] && this.boxes[b] ? this.policy.settings.satTolerance : 0),
      rest = this.policy.settings.restOffset;
    const deliver: ContactVisitor = this.hooks.modify
      ? (p) => {
          const value = this.modified(p);
          if (value) visit(value);
        }
      : visit;
    const sink: ContactVisitor =
      generation || rest
        ? (p) => {
            const gap =
              (f.x[b]! - f.x[a]! + p.rbx - p.rax) * p.nx +
              (f.y[b]! - f.y[a]! + p.rby - p.ray) * p.ny +
              (f.z[b]! - f.z[a]! + p.rbz - p.raz) * p.nz;
            deliver({ ...p, restGap: rest, depth: Math.max(0, rest - gap) });
          }
        : deliver;
    if (max < 4)
      this.reduction.run(max, sink, (emit) => this.geometry(a, b, plane, emit, generation));
    else this.geometry(a, b, plane, sink, generation);
  }
  private geometry(
    a: number,
    b: number,
    plane: boolean,
    visit: ContactVisitor,
    generation: number,
  ): void {
    const f = this.data.fields,
      c = this.scratch;
    const rule = this.dispatch?.match(this.shapeType(a), this.shapeType(b));
    if (rule) {
      discreteRule(rule, this, a, b, c, generation, visit);
      return;
    }
    if (plane && this.boxes[a]) {
      this.manifolds.plane(
        this.boxes[a]!,
        f.x[b]! - f.x[a]!,
        f.y[b]! - f.y[a]!,
        f.z[b]! - f.z[a]!,
        f.nx[b]!,
        f.ny[b]!,
        f.nz[b]!,
        c,
        visit,
        generation,
      );
      return;
    }
    if (this.aggregates[a] || this.aggregates[b]) {
      compositeContacts(this, a, b, plane, c, visit, generation);
      return;
    }
    if (this.boxes[a] && this.boxes[b]) {
      this.manifolds.boxes(
        this.boxes[a]!,
        this.boxes[b]!,
        f.x[b]! - f.x[a]!,
        f.y[b]! - f.y[a]!,
        f.z[b]! - f.z[a]!,
        c,
        visit,
        generation,
      );
      return;
    }
    if (
      this.advanced[a] ||
      this.advanced[b] ||
      generation > 0 ||
      this.policy.settings.restOffset !== 0
    ) {
      const first = this.convexAt(a);
      if (plane) {
        convexPlaneContacts(first, this.planeAt(b), c, visit, generation);
        return;
      }
      const other = this.convexAt(b),
        hit = this.convexQuery.distance(first, other);
      if (hit.distance <= generation) {
        convexContacts(first, other, hit, c, visit);
      }
      return;
    }
    const boxA = this.boxes[a],
      boxB = this.boxes[b];
    if (boxA || boxB) {
      const dx = f.x[b]! - f.x[a]!,
        dy = f.y[b]! - f.y[a]!,
        dz = f.z[b]! - f.z[a]!;
      if (boxA && plane)
        this.manifolds.plane(boxA, dx, dy, dz, f.nx[b]!, f.ny[b]!, f.nz[b]!, c, visit);
      else if (boxA) this.manifolds.round(boxA, f.radius[b]!, dx, dy, dz, false, c, visit);
      else this.manifolds.round(boxB!, f.radius[a]!, -dx, -dy, -dz, true, c, visit);
      return;
    }
    if (plane) {
      c.nx = -f.nx[b]!;
      c.ny = -f.ny[b]!;
      c.nz = -f.nz[b]!;
      const distance =
        (f.x[b]! - f.x[a]!) * c.nx + (f.y[b]! - f.y[a]!) * c.ny + (f.z[b]! - f.z[a]!) * c.nz;
      c.depth = f.radius[a]! - distance;
      if (c.depth < 0) return;
    } else if (!this.roundPair(f, a, b, c)) return;

    c.feature = 0;
    const ra = f.radius[a]!,
      rb = f.radius[b]!;
    c.rax = ra * c.nx;
    c.ray = ra * c.ny;
    c.raz = ra * c.nz;
    if (plane) {
      c.rbx = f.x[a]! - f.x[b]! + c.rax - c.depth * c.nx;
      c.rby = f.y[a]! - f.y[b]! + c.ray - c.depth * c.ny;
      c.rbz = f.z[a]! - f.z[b]! + c.raz - c.depth * c.nz;
    } else {
      c.rbx = -rb * c.nx;
      c.rby = -rb * c.ny;
      c.rbz = -rb * c.nz;
    }

    visit(c);
  }
  protected cast(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    limit: number,
    mask: number,
  ): RayHit | undefined {
    if (!(limit >= 0)) throw new RangeError("Invalid ray distance");
    integer(mask, 0, 0xffffffff, "mask");
    const f = this.data.fields;
    let best = limit,
      found = -1;
    this.sceneIndex.visit(
      this,
      { kind: "ray", origin: [ox, oy, oz], direction: [dx, dy, dz], limit },
      (i) => {
        if (!(mask & f.layer[i]!)) return true;
        const x = ox - f.x[i]!,
          y = oy - f.y[i]!,
          z = oz - f.z[i]!,
          r = f.radius[i]!;
        let distance = 0;
        const box = this.boxes[i];
        if (this.aggregates[i]) {
          const cap = Math.min(
            best,
            Math.max(0, -x * dx - y * dy - z * dz + r) + this.convexQuery.tolerance,
          );
          const hit = aggregateRay(
            [ox, oy, oz],
            [dx, dy, dz],
            cap,
            this.aggregates[i]!,
            this.convexQuery,
            { mask },
          );
          if (!hit) return true;
          distance = hit.fraction * cap;
        } else if (this.advanced[i]) {
          const cap = Math.min(
            best,
            Math.max(0, -x * dx - y * dy - z * dz + r) + this.convexQuery.tolerance,
          );
          const hit = castConvex(
            new PointSupport(this.dimension, ox, oy, oz),
            this.advanced[i]!,
            [dx * cap, dy * cap, dz * cap],
            this.convexQuery,
          );
          if (!hit) return true;
          distance = hit.fraction * cap;
        } else if (box) {
          distance = box.rayDistance(x, y, z, dx, dy, dz);
          if (distance === Infinity) return true;
        } else if (r === 0) {
          const s = x * f.nx[i]! + y * f.ny[i]! + z * f.nz[i]!;
          if (s > 0) {
            const approach = dx * f.nx[i]! + dy * f.ny[i]! + dz * f.nz[i]!;
            if (approach >= 0) return true;
            distance = -s / approach;
          }
        } else {
          const c = x * x + y * y + z * z - r * r;
          if (c > 0) {
            const b = x * dx + y * dy + z * dz,
              disc = b * b - c;
            if (b >= 0 || disc < 0) return true;
            // Rationalized smaller quadratic root avoids cancellation near the surface.
            distance = c / (-b + Math.sqrt(disc));
          }
        }
        const key = this.index.keyAt(i);
        if (distance < best || (distance === best && (found < 0 || key < found))) {
          found = key;
          best = distance;
        }
        return true;
      },
      () => best,
    );
    return found < 0 ? undefined : { key: found, distance: best };
  }
  protected radius(value: number): number {
    return positive(value, "radius");
  }
}
