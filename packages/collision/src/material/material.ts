import { withNumericGuides } from "@ningy/physics-config";
import {
  Configuration,
  enumParameter,
  numberParameter,
  vectorParameter,
  type Parameter,
  type Patch,
  type Values,
} from "@ningy/physics-config";
import { copyStateValue, stateRecord, stateArray, type StateValue } from "@ningy/physics-core";
import {
  checkVector,
  rotateVector,
  writeQuaternionAxes,
  type Symmetric3,
  type Quaternion,
  type Vector3,
} from "@ningy/physics-math";
const modes = ["geometric", "average", "minimum", "multiply", "maximum"] as const;
export type CombineMode = (typeof modes)[number];
const coefficient = (v: number, description: string, unit?: string) =>
  numberParameter(v, 0, Number.MAX_VALUE, { description, ...(unit ? { unit } : {}) });
const scales = vectorParameter<Vector3>([1, 1, 1], {
  description: "Local directional friction multipliers",
});
const anisotropy: Parameter<Vector3> = {
  ...scales,
  parse(input) {
    const s = scales.parse(input);
    if (s.some((x) => x < 1e-6 || x > 1e6))
      throw new RangeError("Invalid directional friction multiplier");
    return s;
  },
};
const threshold: Parameter<number | "inherit"> = {
  type: "threshold",
  description: "Impact threshold or inherited solver threshold",
  defaultValue: "inherit",
  parse(value) {
    if (value === "inherit") return value;
    if (typeof value !== "number" || value < 0 || !Number.isFinite(value))
      throw new RangeError("Invalid restitution threshold");
    return value;
  },
};
export const materialParameters = withNumericGuides(
  {
    density: numberParameter(1000, 1e-12, 1e12, {
      description: "Mass per volume (per area for a shell)",
      unit: "kg/m³",
    }),
    staticFriction: coefficient(0.5, "Static friction"),
    dynamicFriction: coefficient(0.5, "Dynamic friction"),
    rollingFriction: coefficient(0, "Rolling friction"),
    spinningFriction: coefficient(0, "Spinning friction"),
    restitution: numberParameter(0, 0, 1, { description: "Normal restitution coefficient" }),
    restitutionThreshold: threshold,
    contactCompliance: coefficient(0, "Contact compliance", "m/N"),
    contactStiffness: coefficient(0, "Contact stiffness", "N/m"),
    contactDamping: coefficient(0, "Contact damping", "N s/m"),
    surfaceVelocity: vectorParameter<Vector3>([0, 0, 0], {
      description: "Surface velocity in local material axes",
      unit: "m/s",
    }),
    anisotropicFriction: anisotropy,
    frictionCombineMode: enumParameter(modes, "geometric", {
      description: "Friction combination rule",
    }),
    restitutionCombineMode: enumParameter(modes, "maximum", {
      description: "Restitution combination rule",
    }),
  },
  {
    density: [[100, 2000], [1, 10000], 1],
    staticFriction: [[0.1, 1], [0, 2], 0.01],
    dynamicFriction: [[0.05, 0.9], [0, 2], 0.01],
    rollingFriction: [[0, 0.05], [0, 0.25], 0.001],
    spinningFriction: [[0, 0.05], [0, 0.25], 0.001],
    restitution: [[0, 0.9], [0, 1], 0.01],
    contactCompliance: [[0, 0.001], [0, 0.01], 0.00001],
    contactStiffness: [[0, 100000], [0, 1000000], 10],
    contactDamping: [[0, 100], [0, 1000], 0.1],
  },
);
export type MaterialSettings = Values<typeof materialParameters>;
export type MaterialPatch = Patch<typeof materialParameters>;
/** A shared resource. Local collider overrides inherit future material updates. */
export class PhysicsMaterial {
  readonly configuration = new Configuration(materialParameters, "group");
  constructor(settings: MaterialPatch = {}) {
    this.configuration.update(settings);
  }
  configure(settings: MaterialPatch): void {
    this.configuration.update(settings);
  }
  get settings(): MaterialSettings {
    return this.configuration.resolve();
  }
}
export interface MaterialOptions {
  readonly material?: PhysicsMaterial;
  readonly materialOverride?: MaterialPatch;
  readonly friction?: number;
  readonly restitution?: number;
}
export interface MixedMaterial {
  readonly staticFriction: number;
  readonly dynamicFriction: number;
  readonly rollingFriction: number;
  readonly spinningFriction: number;
  readonly restitution: number;
  readonly threshold: number | "inherit";
  readonly compliance: number;
  readonly damping: number;
  readonly radius: number;
  readonly surface: Vector3;
  readonly metric: Symmetric3;
}
export type MaterialMixer = (
  a: MaterialSettings,
  b: MaterialSettings,
  standard: MixedMaterial,
) => MixedMaterial;
const defaults = new PhysicsMaterial().settings;
/** Combine nonnegative coefficients under the two material priority rules. */
export function mixMaterialCoefficient(
  a: number,
  b: number,
  one: CombineMode,
  two: CombineMode,
): number {
  const mode = modes[Math.max(modes.indexOf(one), modes.indexOf(two))];
  switch (mode) {
    case "average":
      return (a + b) / 2;
    case "minimum":
      return Math.min(a, b);
    case "maximum":
      return Math.max(a, b);
    case "multiply":
      return a * b;
    default:
      return Math.sqrt(a) * Math.sqrt(b);
  }
}
const identity: Quaternion = [0, 0, 0, 1],
  unit: Symmetric3 = [1, 1, 1, 0, 0, 0];
function metric(s: Vector3, q: Quaternion): Symmetric3 {
  if (s[0] === 1 && s[1] === 1 && s[2] === 1) return unit;
  const u = new Float64Array(9);
  writeQuaternionAxes(...q, u);
  const v = s.map((x) => 1 / (x * x));
  const at = (r: number, c: number) =>
    v[0]! * u[r]! * u[c]! + v[1]! * u[3 + r]! * u[3 + c]! + v[2]! * u[6 + r]! * u[6 + c]!;
  return [at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(0, 2), at(1, 2)];
}
function responseFlags(v: MaterialSettings): number {
  const oriented =
    v.surfaceVelocity.some((x) => x !== 0) || v.anisotropicFriction.some((x) => x !== 1);
  if (oriented) return 3;
  return v.staticFriction !== v.dynamicFriction ||
    v.rollingFriction ||
    v.spinningFriction ||
    v.contactCompliance ||
    v.contactStiffness ||
    v.contactDamping ||
    v.frictionCombineMode !== "geometric" ||
    v.restitutionCombineMode !== "maximum" ||
    v.restitutionThreshold !== "inherit"
    ? 2
    : 0;
}
interface Binding {
  providesDensity: boolean;
  flags: number;
  material: PhysicsMaterial;
  layer: Configuration<typeof materialParameters>;
  last: MaterialSettings | undefined;
  orientation: Quaternion;
}
interface Columns {
  readonly radius: Float64Array;
  readonly friction: Float64Array;
  readonly restitution: Float64Array;
}
export class ColliderMaterials {
  private rows: (Binding | undefined)[] = [];
  private readonly defaultMaterial = new PhysicsMaterial();
  mixer: MaterialMixer | undefined;
  bind(o: MaterialOptions): Binding | undefined {
    if (!o.material && !o.materialOverride) return;
    const material = o.material ?? this.defaultMaterial;
    if (!(material instanceof PhysicsMaterial)) throw new TypeError("Invalid material resource");
    const layer = material.configuration.child("object");
    layer.update({
      ...(o.friction === undefined
        ? {}
        : { staticFriction: o.friction, dynamicFriction: o.friction }),
      ...(o.restitution === undefined ? {} : { restitution: o.restitution }),
      ...o.materialOverride,
    });
    return {
      material,
      layer,
      last: undefined,
      flags: 0,
      orientation: identity,
      providesDensity: o.material !== undefined || o.materialOverride?.density !== undefined,
    };
  }
  append(binding: Binding | undefined): void {
    this.rows.push(binding);
  }
  remove(row: number): void {
    this.rows[row] = this.rows[this.rows.length - 1];
    this.rows.pop();
  }
  providesDensity(row: number): boolean {
    return this.rows[row]?.providesDensity ?? false;
  }
  shared(row: number): PhysicsMaterial | undefined {
    return this.rows[row]?.material;
  }
  resolved(row: number, f: Columns): MaterialSettings {
    return (
      this.rows[row]?.layer.resolve() ?? {
        ...defaults,
        staticFriction: f.friction[row]!,
        dynamicFriction: f.friction[row]!,
        restitution: f.restitution[row]!,
      }
    );
  }
  assign(row: number, material: PhysicsMaterial, overrides: MaterialPatch = {}): void {
    this.rows[row] = this.bind({ material, materialOverride: overrides });
  }
  update(row: number, f: Columns, o: MaterialOptions): void {
    const patch: MaterialPatch = {
      ...(o.friction === undefined
        ? {}
        : { staticFriction: o.friction, dynamicFriction: o.friction }),
      ...(o.restitution === undefined ? {} : { restitution: o.restitution }),
      ...o.materialOverride,
    };
    if (o.material) {
      this.assign(row, o.material, patch);
      return;
    }
    const b = this.rows[row];
    if (b) {
      b.layer.update(patch);
      if (patch.density !== undefined) b.providesDensity = true;
      return;
    }
    if (o.materialOverride) {
      this.rows[row] = this.bind({
        materialOverride: {
          staticFriction: f.friction[row]!,
          dynamicFriction: f.friction[row]!,
          restitution: f.restitution[row]!,
          ...patch,
        },
      });
      return;
    }
    const mu = materialParameters.dynamicFriction.parse(o.friction ?? f.friction[row]!),
      e = materialParameters.restitution.parse(o.restitution ?? f.restitution[row]!);
    f.friction[row] = mu;
    f.restitution[row] = e;
  }
  sync(
    row: number,
    f: Columns,
    angle: number | undefined,
    qx: number,
    qy: number,
    qz: number,
    qw: number,
  ): boolean {
    const b = this.rows[row];
    if (!b) return false;
    const value = b.layer.resolve(),
      changed = b.last !== undefined && b.last !== value;
    if (b.last !== value) {
      f.friction[row] = value.dynamicFriction;
      f.restitution[row] = value.restitution;
      b.last = value;
      b.flags = responseFlags(value);
    }
    if (b.flags & 1)
      b.orientation =
        angle === undefined ? [qx, qy, qz, qw] : [0, 0, Math.sin(angle / 2), Math.cos(angle / 2)];
    return changed;
  }
  surface(row: number): Vector3 {
    const b = this.rows[row];
    return b ? rotateVector(b.orientation, b.layer.resolve().surfaceVelocity) : [0, 0, 0];
  }
  combine(a: number, b: number, f: Columns): MixedMaterial | undefined {
    const ba = this.rows[a],
      bb = this.rows[b];
    if (!ba?.flags && !bb?.flags && !this.mixer) return;
    const A = this.resolved(a, f),
      B = this.resolved(b, f),
      fr = (x: number, y: number) =>
        mixMaterialCoefficient(x, y, A.frictionCombineMode, B.frictionCombineMode),
      ma = metric(A.anisotropicFriction, ba?.orientation ?? identity),
      mb = metric(B.anisotropicFriction, bb?.orientation ?? identity),
      va = this.surface(a),
      vb = this.surface(b);
    const compliance = (p: MaterialSettings) =>
      p.contactCompliance + (p.contactStiffness ? 1 / p.contactStiffness : 0);
    const radius = Math.min(f.radius[a] || Infinity, f.radius[b] || Infinity);
    const result: MixedMaterial = {
      staticFriction: fr(A.staticFriction, B.staticFriction),
      dynamicFriction: fr(A.dynamicFriction, B.dynamicFriction),
      rollingFriction: fr(A.rollingFriction, B.rollingFriction),
      spinningFriction: fr(A.spinningFriction, B.spinningFriction),
      restitution: mixMaterialCoefficient(
        A.restitution,
        B.restitution,
        A.restitutionCombineMode,
        B.restitutionCombineMode,
      ),
      threshold:
        A.restitutionThreshold === "inherit"
          ? B.restitutionThreshold
          : B.restitutionThreshold === "inherit"
            ? A.restitutionThreshold
            : Math.max(A.restitutionThreshold, B.restitutionThreshold),
      compliance: compliance(A) + compliance(B),
      damping: (A.contactDamping + B.contactDamping) / 2,
      radius: Number.isFinite(radius) ? radius : 0,
      surface: [va[0] - vb[0], va[1] - vb[1], va[2] - vb[2]],
      metric:
        ma === unit && mb === unit
          ? unit
          : (ma.map((x, k) => (x + mb[k]!) / 2) as unknown as Symmetric3),
    };
    return this.mixer ? decodeMixedMaterial(this.mixer(A, B, result)) : result;
  }
  capture(): StateValue {
    const ids = new Map<PhysicsMaterial, number>(),
      assets: StateValue[] = [],
      rows: StateValue[] = [];
    this.rows.forEach((b, row) => {
      if (!b) return;
      let id = ids.get(b.material);
      if (id === undefined) {
        id = assets.length;
        ids.set(b.material, id);
        assets.push(copyStateValue(b.material.configuration.snapshot()));
      }
      rows.push({
        row,
        asset: id,
        providesDensity: b.providesDensity,
        layer: copyStateValue(b.layer.snapshot()),
        orientation: [...b.orientation],
      });
    });
    return { assets, rows };
  }
  load(input: unknown, n: number): void {
    this.rows = Array<Binding | undefined>(n).fill(undefined);
    if (input === undefined) return;
    const s = stateRecord(input),
      assets = stateArray(s.assets).map((x) => {
        const m = new PhysicsMaterial();
        m.configuration.restore(x);
        return m;
      });
    for (const item of stateArray(s.rows)) {
      const r = stateRecord(item);
      if (
        typeof r.row !== "number" ||
        !Number.isSafeInteger(r.row) ||
        r.row < 0 ||
        r.row >= n ||
        this.rows[r.row] ||
        typeof r.asset !== "number" ||
        !Number.isSafeInteger(r.asset) ||
        !assets[r.asset]
      )
        throw new RangeError("Invalid saved material binding");
      const b = this.bind({ material: assets[r.asset]! })!,
        q = stateArray(r.orientation) as Quaternion;
      checkVector(q, 4, "material orientation");
      if (Math.abs(Math.hypot(...q) - 1) > 1e-9) throw new RangeError("Invalid material rotation");
      if (r.providesDensity !== undefined) {
        if (typeof r.providesDensity !== "boolean")
          throw new TypeError("Invalid material density source");
        b.providesDensity = r.providesDensity;
      }
      b.orientation = [...q];
      b.layer.restore(r.layer);
      b.last = b.layer.resolve();
      b.flags = responseFlags(b.last);
      this.rows[r.row] = b;
    }
  }
}
export function decodeMixedMaterial(input: unknown): MixedMaterial {
  const m = stateRecord(input);
  for (const k of [
    "staticFriction",
    "dynamicFriction",
    "rollingFriction",
    "spinningFriction",
    "restitution",
    "compliance",
    "damping",
    "radius",
  ])
    if (typeof m[k] !== "number" || !Number.isFinite(m[k]) || (m[k] as number) < 0)
      throw new RangeError("Invalid mixed material " + k);
  if (
    (m.restitution as number) > 1 ||
    (m.threshold !== "inherit" &&
      (typeof m.threshold !== "number" || !Number.isFinite(m.threshold) || m.threshold < 0))
  )
    throw new RangeError("Invalid impact parameters");
  const surface = stateArray(m.surface) as Vector3,
    tensor = stateArray(m.metric) as Symmetric3;
  checkVector(surface, 3, "material velocity");
  checkVector(tensor, 6, "friction metric");
  const [x, y, z, xy, xz, yz] = tensor;
  if (!(
    x > 0 &&
    x * y > xy * xy &&
    x * (y * z - yz * yz) - xy * (xy * z - yz * xz) + xz * (xy * yz - y * xz) > 0
  ))
    throw new RangeError("Non-positive friction metric");
  return { ...m, surface: [...surface], metric: [...tensor] } as unknown as MixedMaterial;
}
