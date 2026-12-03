import { numericSlider } from "./numeric-slider.js";
import {
  bodyParameters,
  planarMassParameters,
  sleepParameters,
  collisionParameters,
  ccdParameters,
  solverParameters,
  Fluid2D,
  PlanarEmitter,
  SoftMesh2D,
  connectedParticles2D,
  distanceJointParameters,
  computeParameters,
} from "@ningy/physics";
import { Configuration, type Schema, type Patch } from "@ningy/physics/configuration";
import type { Simulation } from "./scenes.js";
type RecordValues = Readonly<Record<string, unknown>>;
export interface Binding {
  schema: Schema;
  values(): RecordValues;
  local(): RecordValues;
  replace(v: RecordValues): void;
  set?(k: string, v: unknown): void;
  reset(key: string): void;
}
const labels: Record<string, string> = {
  body: "刚体",
  group: "刚体组",
  material: "共享材质",
  island: "物理岛",
  mass: "刚体质量与惯量",
  "group-mass": "组质量与惯量",
  joint: "距离关节",
  particles: "粒子组",
  fluid: "流体组",
  mesh: "弹性网",
  emitter: "发射器",
  solver: "求解器",
  collision: "碰撞系统",
  compute: "计算后端",
  world: "世界",
};
export const scopes = (s: Simulation) => [
  "world",
  "solver",
  "collision",
  "compute",
  "group",
  "body",
  "island",
  "group-mass",
  "mass",
  "material",
  ...(s.world.jointCount ? ["joint"] : []),
  ...(s.isFluid ? ["particles", "fluid", "mesh", "emitter"] : []),
];
export const scopeLabel = (k: string) => labels[k] ?? k;
const fields: Record<string, string> = {
  length: "静止长度",
  breakForce: "破断力",
  compliance: "柔度",
  linearDamping: "线性阻尼",
  angularDamping: "角阻尼",
  gravityFactor: "重力倍率",
  linearLock: "平移锁定位",
  angularLock: "转动锁定位",
  maxLinearSpeed: "最大线速度",
  maxAngularSpeed: "最大角速度",
  solverIterationOverride: "局部迭代预算",
  density: "材质密度",
  dynamicFriction: "动摩擦",
  staticFriction: "静摩擦",
  rollingFriction: "滚动摩擦",
  spinningFriction: "自旋摩擦",
  restitution: "恢复系数",
  restitutionThreshold: "恢复速度阈值",
  surfaceVelocity: "表面速度",
  anisotropicFriction: "各向异性摩擦",
  frictionCombineMode: "摩擦混合",
  restitutionCombineMode: "恢复系数混合",
  contactStiffness: "接触刚度",
  contactDamping: "接触阻尼",
  method: "流体算法",
  restDensity: "静止面积密度",
  smoothingRadius: "光滑核半径",
  mass: "质量",
  inertia: "转动惯量",
  centerOfMass: "局部质心",
  radius: "新粒子半径",
  damping: "阻尼",
  viscosity: "黏度",
  pressureStiffness: "压力刚度",
  densityIterations: "密度迭代",
  densityCompliance: "密度柔度",
  relaxation: "松弛系数",
  rate: "发射率",
  origin: "发射中心",
  spread: "发射半径",
  velocity: "初速度",
  maximum: "粒子数上限",
  lifetime: "寿命",
  stretchCompliance: "拉伸柔度",
  areaCompliance: "面积柔度",
  iterations: "约束迭代",
};
function config<S extends Schema>(c: Configuration<S>): Binding {
  return {
    schema: c.schema,
    values: () => c.resolve(),
    local: () => c.snapshot().overrides,
    replace: (v) => c.replace(v as Patch<S>),
    reset: (k) => c.reset(k),
  };
}
const unset = (o: RecordValues, k: string) =>
  Object.fromEntries(Object.entries(o).filter(([key]) => key !== k));
export function binding(s: Simulation, kind: string, n: number): Binding {
  const w = s.world;
  if (kind === "solver" || kind === "collision" || kind === "compute") {
    const schema =
        kind === "solver"
          ? solverParameters
          : kind === "compute"
            ? computeParameters
            : { ...collisionParameters, ...ccdParameters },
      store = w.configuration.parameters;
    return {
      schema,
      values: () => store.requested(kind),
      local: () => store.overrides(kind),
      replace(v) {
        const validated = new Configuration(schema);
        validated.replace(v as Patch<typeof schema>);
        store.transaction([
          {
            scope: kind,
            reset: Object.keys(store.overrides(kind)) as (keyof typeof w.configuration.schema)[],
            set: v as Patch<typeof w.configuration.schema>,
          },
        ]);
      },
      reset: (k) => store.reset(kind, k as keyof typeof w.configuration.schema),
    };
  }
  const b = s.objects[n]?.id ?? s.objects[0]!.id;
  if (kind === "island")
    return {
      schema: sleepParameters,
      values: () => w.getIslandParameters(b),
      local: () => w.islandOverrides(b),
      replace: (v) => w.replaceIslandParameters(b, v),
      reset: (k) => w.resetIslandParameters(b, k as keyof typeof sleepParameters),
    };
  if (kind === "mass" || kind === "group-mass") {
    const isGroup = kind === "group-mass",
      current = () => ({
        ...(isGroup ? w.getBodyGroupMassParameters("lab") : w.getBodyMassOverrides(b)),
      }),
      replace = (v: RecordValues) =>
        isGroup ? w.replaceBodyGroupMassOverrides("lab", v) : w.replaceBodyMassOverrides(b, v);
    return {
      schema: planarMassParameters,
      local: current,
      replace,
      values: () => {
        if (isGroup) return { ...new Configuration(planarMassParameters).resolve(), ...current() };
        const m = w.getMassDistribution(b),
          r = (s.objects[n] ?? s.objects[0]!).radius;
        return {
          mass: m.mass,
          density: m.mass / (Math.PI * r * r),
          inertia: m.inertia,
          centerOfMass: m.centerOfMass,
        };
      },
      set(k, v) {
        const patch = { [k]: v };
        if (isGroup) w.configureBodyGroup("lab", patch);
        else w.configureBody(b, patch);
      },
      reset(k) {
        replace(unset(current(), k));
      },
    };
  }
  if (kind === "group" || kind === "body") {
    const group = kind === "group",
      current = () => (group ? w.bodyGroupOverrides("lab") : w.bodyOverrides(b));
    return {
      schema: bodyParameters,
      values: () => (group ? w.getBodyGroupParameters("lab") : w.getBodyParameters(b)),
      local: current,
      replace: (v) => {
        if (group) w.replaceBodyGroupParameters("lab", v);
        else w.replaceBodyParameters(b, v);
      },
      reset: (k) => {
        if (group) w.replaceBodyGroupParameters("lab", unset(current(), k));
        else w.resetBodyParameters(b, k as keyof typeof bodyParameters);
      },
    };
  }
  if (kind === "material") {
    const m = w.getColliderMaterial(b)!;
    return config(m.configuration);
  }
  if (kind === "joint") {
    const j = w.getJointIds()[n] ?? w.getJointIds()[0]!,
      value = () => w.distanceJointSettings(j);
    return {
      schema: distanceJointParameters,
      values: value,
      local: value,
      replace: (v) => {
        const c = new Configuration(distanceJointParameters);
        c.replace(v as Patch<typeof distanceJointParameters>);
        w.configureJoint(j, c.resolve());
      },
      reset: (k) =>
        w.configureJoint(j, {
          [k]:
            k === "length"
              ? 0.42
              : distanceJointParameters[k as keyof typeof distanceJointParameters].defaultValue,
        }),
    };
  }
  const p = connectedParticles2D(w, kind === "mesh" ? "net" : "water");
  if (kind === "particles") return config(p.configuration);
  const stage = p.stagesOf(
    kind === "mesh" ? "planar-mesh" : kind === "fluid" ? "planar-fluid" : "planar-emitter",
  )[0];
  if (stage instanceof SoftMesh2D || stage instanceof Fluid2D || stage instanceof PlanarEmitter)
    return config(stage.configuration as Configuration<Schema>);
  throw new Error("所选场景缺少参数对象");
}
export function importScoped(b: Binding, raw: unknown, scope: string): void {
  if (
    !raw ||
    typeof raw !== "object" ||
    !("scope" in raw) ||
    raw.scope !== scope ||
    !("values" in raw) ||
    typeof raw.values !== "object" ||
    !raw.values
  )
    throw new RangeError("参数作用域不匹配");
  const parsed: Record<string, unknown> = {};
  for (const [k, v] of Object.entries(raw.values)) {
    const p = b.schema[k];
    if (!p) throw new RangeError("未知参数 " + k);
    parsed[k] = p.parse(v);
  }
  b.replace(parsed);
}
export function renderScope(
  root: HTMLElement,
  b: Binding,
  filter: string,
  names: Record<string, string>,
  action: (fn: () => void) => void,
  onChange: (note: string) => void,
): void {
  const values = b.values();
  for (const [k, meta] of Object.entries(b.schema)) {
    const name = fields[k] ?? names[k] ?? k;
    if (!(name + k).toLowerCase().includes(filter)) continue;
    const box = document.createElement("div"),
      head = document.createElement("div"),
      label = document.createElement("label"),
      initial = document.createElement("small"),
      reset = document.createElement("button"),
      controls = document.createElement("div");
    box.className = "param";
    box.dataset.key = k;
    head.className = "param-head";
    label.htmlFor = "scoped-" + k;
    label.textContent = name;
    initial.textContent = "默认 " + String(meta.defaultValue);
    reset.type = "button";
    reset.textContent = "恢复继承";
    reset.onclick = () =>
      action(() => {
        b.reset(k);
        onChange(name + " 已恢复");
      });
    head.append(label, initial, reset);
    box.append(head, controls);
    root.append(box);
    const v = values[k],
      write = (value: unknown) => {
        const parsed = meta.parse(value);
        if (b.set) b.set(k, parsed);
        else b.replace({ ...b.local(), [k]: parsed });
        return parsed;
      },
      set = (value: unknown) =>
        action(() => {
          onChange(name + " → " + String(write(value)));
        });
    if ("choices" in meta && Array.isArray(meta.choices)) {
      const select = document.createElement("select");
      for (const c of meta.choices) select.add(new Option(String(c), String(c)));
      select.value = String(v);
      select.id = label.htmlFor;
      select.onchange = () => set(select.value);
      controls.append(select);
    } else if (Array.isArray(v)) {
      for (const [i, x] of v.entries()) {
        const input = document.createElement("input");
        input.type = "number";
        input.step = "any";
        input.value = String(x);
        if (!i) input.id = label.htmlFor;
        input.setAttribute("aria-label", name + " " + "XYZ"[i]);
        input.onchange = () => {
          const next = [...v];
          next[i] = input.valueAsNumber;
          set(next);
        };
        controls.append(input);
      }
    } else {
      const input = document.createElement("input");
      input.id = label.htmlFor;
      if (typeof v === "boolean") {
        input.type = "checkbox";
        input.checked = v;
        input.onchange = () => set(input.checked);
      } else if (meta.type === "integer" || meta.type === "float") {
        input.type = "number";
        input.step =
          meta.step === undefined ? (meta.type === "integer" ? "1" : "any") : String(meta.step);
        if ("min" in meta) input.min = String(meta.min);
        if ("max" in meta) input.max = String(meta.max);
        input.value = String(v);
        input.onchange = () => set(input.valueAsNumber);
      } else {
        input.value = v === Infinity ? "unlimited" : String(v);
        input.onchange = () =>
          set(Number.isFinite(Number(input.value)) ? Number(input.value) : input.value);
      }
      controls.append(input);
      if (typeof v === "number") {
        const slider = numericSlider(
          meta,
          v,
          name,
          (n) => {
            input.value = String(n);
            action(() => {
              write(n);
            });
          },
          (n) => onChange(name + " → " + n),
        );
        if (slider) controls.append(slider);
      }
    }
  }
}
