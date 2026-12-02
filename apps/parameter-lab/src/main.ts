import { collisionParameters } from "@ningy/physics-collision";
import {
  Fluid2D,
  connectedParticles2D,
  restorePlanarExtensions,
  createParameterCatalog,
  sampleWorld,
  solverParameters,
  type PhysicsWorld2D,
  type WorldPreset,
} from "@ningy/physics";
import { binding, scopes, scopeLabel, renderScope, importScoped } from "./scope-editor.js";
import { draw, makeScene, type Scene } from "./scenes.js";

function element<T extends HTMLElement>(id: string): T {
  return document.getElementById(id) as T;
}
const views = element("views"),
  controls = element("controls"),
  metrics = element("metrics"),
  history = element("history");
const status = element("status"),
  scene = element<HTMLSelectElement>("scene"),
  active = element<HTMLSelectElement>("active"),
  preset = element<HTMLSelectElement>("preset"),
  search = element<HTMLInputElement>("search"),
  json = element<HTMLTextAreaElement>("json");
let simulations = [makeScene("stack", "default"), makeScene("stack", "high-precision")];
let running = true,
  lastFrame = 0,
  lastReport = 0;
const scope = element<HTMLSelectElement>("scope"),
  target = element<HTMLSelectElement>("scope-target");
const selected = () => simulations[Number(active.value)]!;
function refreshScopes() {
  const sim = selected(),
    last = scope.value,
    targets = target.value;
  scope.replaceChildren(...scopes(sim).map((k) => new Option(scopeLabel(k), k)));
  scope.value = scopes(sim).includes(last) ? last : "world";
  const values =
    scope.value === "joint"
      ? sim.world.getJointIds()
      : scope.value === "body" || scope.value === "mass"
        ? sim.objects.map((o) => o.id)
        : [];
  element("target-label").hidden = !values.length;
  target.replaceChildren(
    ...values.map(
      (id, i) => new Option((scope.value === "joint" ? "关节 " : "刚体 ") + id.index, String(i)),
    ),
  );
  if (Number(targets) < values.length) target.value = targets || "0";
}
const currentBinding = () => binding(selected(), scope.value, Number(target.value) || 0);

const colors = ["#8ccec3", "#f5bf78"];
const canvases: HTMLCanvasElement[] = [],
  times: HTMLElement[] = [];
for (const name of ["A", "B"]) {
  const view = document.createElement("article");
  view.className = "view";
  view.innerHTML =
    '<div class="view-title"><strong>方案 ' +
    name +
    '</strong><time></time></div><canvas width="480" height="360" aria-label="方案 ' +
    name +
    ' 模拟"></canvas>';
  views.append(view);
  canvases.push(view.querySelector("canvas")!);
  times.push(view.querySelector("time")!);
}
type Settings = ReturnType<PhysicsWorld2D["configuration"]["resolve"]>;
type Key = keyof Settings;
const groups: Record<string, readonly Key[]> = {
  世界: [
    "integrator",
    "computeBackend",
    "simdMode",
    "workerCount",
    "batchSize",
    "parallelThreshold",
    "islandSchedulingStrategy",
    "simulationMode",
    "determinismMode",
    "worldBounds",
    "boundsPolicy",
    "lengthScale",
    "massScale",
    "timeUnitScale",
    "gravity",
    "timeStep",
    "substeps",
    "timeScale",
    "maxFrameDelta",
    "maxStepsPerFrame",
  ],
  内存: [
    "storagePrecision",
    "initialEntityCapacity",
    "initialBodyCapacity",
    "initialColliderCapacity",
    "initialContactCapacity",
    "initialConstraintCapacity",
    "bufferGrowthFactor",
    "chunkSize",
    "memoryBudget",
  ],
  碰撞检测: [
    "broadPhaseStrategy",
    "fatAabbMargin",
    "aabbExtension",
    "spatialHashCellSize",
    "gridCellSize",
    "bvhLeafCapacity",
    "bvhRebuildThreshold",
    "collisionMargin",
    "contactOffset",
    "restOffset",
    "contactBreakingThreshold",
    "contactPersistence",
    "maximumManifoldPoints",
    "satTolerance",
    "degenerateGeometryTolerance",
    "gjkIterations",
    "gjkTolerance",
    "epaIterations",
    "epaTolerance",
  ],
  约束求解: [
    "solverStrategy",
    "temporalSubsteps",
    "temporalIterations",
    "relaxation",
    "convergenceThreshold",
    "splitImpulse",
    "baumgarteFactor",
    "maximumBiasVelocity",
    "contactCompliance",
    "shockPropagation",
    "shockFactor",
    "frictionModel",
    "restitutionModel",
    "velocityIterations",
    "positionIterations",
    "jointIterations",
    "blockSolving",
    "warmStarting",
    "warmStartFactor",
    "penetrationSlop",
    "positionCorrection",
    "maxCorrection",
    "restitutionThreshold",
  ],
  休眠: [
    "islandSleeping",
    "sleepEnergyThreshold",
    "wakeImpulseThreshold",
    "wakePropagationMode",
    "sleepingEnabled",
    "linearSleepThreshold",
    "angularSleepThreshold",
    "deformationSleepThreshold",
    "sleepDelay",
  ],
  连续碰撞: [
    "ccdEnabled",
    "ccdMode",
    "ccdMotionThreshold",
    "ccdSlop",
    "speculativeContactDistance",
    "ccdSubsteps",
    "angularSweepMode",
    "toiTolerance",
    "toiIterations",
    "maxToiEvents",
  ],
};
const names: Record<Key, string> = {
  ccdEnabled: "启用连续碰撞",
  ccdMotionThreshold: "最小扫掠位移",
  ccdSlop: "扫掠接触间隙",
  speculativeContactDistance: "预测保留间距",
  ccdSubsteps: "连续碰撞子步",
  angularSweepMode: "角扫掠策略",
  storagePrecision: "刚体存储精度",
  initialEntityCapacity: "初始实体容量",
  initialBodyCapacity: "初始刚体容量",
  initialColliderCapacity: "初始碰撞体容量",
  initialContactCapacity: "初始接触容量",
  initialConstraintCapacity: "初始约束容量",
  bufferGrowthFactor: "扩容倍率",
  chunkSize: "扩容行数粒度",
  memoryBudget: "物理缓冲预算",
  integrator: "平移积分器",
  broadPhaseStrategy: "宽相策略",
  fatAabbMargin: "动态树外扩",
  aabbExtension: "代理外扩",
  spatialHashCellSize: "哈希单元边长",
  gridCellSize: "均匀网格边长",
  bvhLeafCapacity: "BVH 叶容量",
  bvhRebuildThreshold: "BVH 重建倍率",
  collisionMargin: "碰撞裕量",
  contactOffset: "接触生成距离",
  restOffset: "静止表面间距",
  contactBreakingThreshold: "流形失效距离",
  contactPersistence: "保留接触缓存",
  maximumManifoldPoints: "流形点数上限",
  satTolerance: "SAT 接触容差",
  degenerateGeometryTolerance: "退化轴容差",
  islandSleeping: "整岛休眠",
  sleepEnergyThreshold: "休眠能量上限",
  wakeImpulseThreshold: "唤醒冲量阈值",
  wakePropagationMode: "唤醒传播",
  gjkIterations: "GJK 迭代上限",
  gjkTolerance: "GJK 距离容差",
  epaIterations: "EPA 迭代上限",
  epaTolerance: "EPA 穿透容差",
  solverStrategy: "求解算法",
  temporalSubsteps: "时间切片数",
  temporalIterations: "每切片迭代",
  relaxation: "冲量松弛系数",
  convergenceThreshold: "收敛速度阈值",
  splitImpulse: "单独修正位置",
  baumgarteFactor: "速度偏差修正比例",
  maximumBiasVelocity: "偏差修正速度上限",
  contactCompliance: "接触柔度",
  shockPropagation: "堆叠冲击传播",
  shockFactor: "支撑逆质量比例",
  frictionModel: "摩擦模型",
  restitutionModel: "恢复模型",
  simdMode: "SIMD 选择",
  workerCount: "工作线程数",
  batchSize: "批大小",
  parallelThreshold: "并行启动阈值",
  islandSchedulingStrategy: "并行调度",
  computeBackend: "计算后端",
  simulationMode: "时钟模式",
  determinismMode: "确定性顺序",
  worldBounds: "世界边界",
  boundsPolicy: "越界处理",
  lengthScale: "宿主长度单位",
  massScale: "宿主质量单位",
  timeUnitScale: "宿主时间单位",
  gravity: "重力",
  timeStep: "固定步长",
  substeps: "子步数",
  timeScale: "时间倍率",
  maxFrameDelta: "最大帧间隔",
  maxStepsPerFrame: "追赶步数上限",
  velocityIterations: "速度迭代",
  positionIterations: "位置迭代",
  jointIterations: "关节迭代",
  blockSolving: "流形块求解",
  warmStarting: "接触热启动",
  warmStartFactor: "热启动比例",
  penetrationSlop: "允许穿透",
  positionCorrection: "位置校正比例",
  maxCorrection: "单次校正上限",
  restitutionThreshold: "反弹速度阈值",
  sleepingEnabled: "物理岛休眠",
  linearSleepThreshold: "休眠线速度阈值",
  angularSleepThreshold: "休眠角速度阈值",
  deformationSleepThreshold: "柔性关节休眠阈值",
  sleepDelay: "休眠等待时间",
  ccdMode: "连续碰撞模式",
  toiTolerance: "撞击距离容差",
  toiIterations: "撞击迭代上限",
  maxToiEvents: "碰撞事件上限",
};
const ranges: Partial<Record<Key, [number, number, number]>> = {
  substeps: [1, 12, 1],
  timeScale: [0, 4, 0.05],
  velocityIterations: [1, 48, 1],
  positionIterations: [0, 24, 1],
  jointIterations: [1, 48, 1],
  warmStartFactor: [0, 1, 0.01],
  positionCorrection: [0, 1, 0.01],
  penetrationSlop: [0, 0.05, 0.0001],
  maxCorrection: [0, 1, 0.01],
  restitutionThreshold: [0, 8, 0.05],
};
function pretty(v: unknown): string {
  return Array.isArray(v)
    ? v.join(", ")
    : typeof v === "number"
      ? Number(v.toPrecision(5)).toString()
      : String(v);
}
function log(text: string) {
  const item = document.createElement("li");
  item.textContent = "方案 " + (active.value === "0" ? "A" : "B") + " · " + text;
  history.prepend(item);
  while (history.children.length > 25) history.lastElementChild!.remove();
}
function action(run: () => void) {
  try {
    run();
    status.textContent = "";
  } catch (e) {
    status.textContent = e instanceof Error ? e.message : String(e);
  }
}
function update(key: Key, value: unknown) {
  const w = selected().world;
  if (Object.hasOwn(solverParameters, key)) w.configure({ solver: { [key]: value } });
  else if (Object.hasOwn(collisionParameters, key)) w.configure({ collision: { [key]: value } });
  else w.configure({ [key]: value });
  if (w.configuration.schema[key].updatePolicy === "restart") applyStorage(selected());
  log(names[key] + " → " + pretty(w.configuration.resolve()[key]));
  showMetrics();
}
function renderControls() {
  const sim = selected(),
    w = sim.world,
    settings = w.configuration.resolve(),
    filter = search.value.trim().toLowerCase();
  controls.replaceChildren();
  refreshScopes();
  const presetLabels: Record<string, string> = {
    default: "默认",
    performance: "性能",
    balanced: "均衡",
    "high-precision": "高精度",
    mobile: "移动端",
    desktop: "桌面端",
    "low-memory": "低内存",
    "stable-stacking": "稳定堆叠",
    "high-speed": "高速运动",
    "large-world": "大尺度",
    "soft-body": "软体",
    fluid: "流体",
    deterministic: "确定性",
    debug: "调试",
  };
  preset.replaceChildren(
    ...w.configuration.presetNames().map((name) => new Option(presetLabels[name] ?? name, name)),
  );
  preset.value = w.configuration.presetName;
  if (scope.value !== "world") {
    renderScope(controls, currentBinding(), filter, names, action, (note) => {
      log(scopeLabel(scope.value) + " · " + note);
      renderControls();
      showMetrics();
    });
    return;
  }
  for (const [group, keys] of Object.entries(groups)) {
    const matches = keys.filter((k) => (names[k] + k).toLowerCase().includes(filter));
    if (!matches.length) continue;
    const title = document.createElement("h3");
    title.textContent = group;
    controls.append(title);
    for (const key of matches) {
      const value = settings[key],
        meta = w.configuration.schema[key],
        box = document.createElement("div");
      box.className = "param";
      box.dataset.key = key;
      const head = document.createElement("div");
      head.className = "param-head";
      const label = document.createElement("label");
      label.textContent = names[key];
      label.htmlFor = "field-" + key;
      const defaults = document.createElement("small");
      defaults.textContent = "默认 " + pretty(meta.defaultValue);
      const reset = document.createElement("button");
      reset.textContent = "恢复继承";
      reset.onclick = () =>
        action(() => {
          w.configuration.resetWorld(key);
          log(names[key] + "恢复继承");
          renderControls();
        });
      head.append(label, defaults, reset);
      box.append(head);
      const inputs = document.createElement("div");
      inputs.className = "inputs";
      box.append(inputs);
      const submit = (next: unknown) =>
        action(() => {
          update(key, next);
          renderControls();
        });
      if (typeof value === "number") {
        const input = document.createElement("input");
        input.type = "number";
        input.step = meta.type === "integer" ? "1" : "any";
        input.value = String(value);
        input.id = label.htmlFor;
        input.onchange = () => submit(input.valueAsNumber);
        inputs.append(input);
        const range = ranges[key];
        if (range) {
          const slider = document.createElement("input");
          slider.type = "range";
          slider.min = String(range[0]);
          slider.max = String(range[1]);
          slider.step = String(range[2]);
          slider.value = String(value);
          slider.setAttribute("aria-label", names[key] + "滑块");
          slider.oninput = () => {
            input.value = slider.value;
            action(() => update(key, slider.valueAsNumber));
          };
          inputs.append(slider);
        }
      } else if (typeof value === "boolean") {
        const input = document.createElement("input");
        input.type = "checkbox";
        input.id = label.htmlFor;
        input.checked = value;
        input.onchange = () => submit(input.checked);
        inputs.append(input);
      } else if ("choices" in meta) {
        const select = document.createElement("select");
        select.id = label.htmlFor;
        const titles: Record<string, string> = {
          discrete: "离散检测",
          sweep: "连续扫掠",
          javascript: "JavaScript",
          wasm: "WASM",
          "wasm-simd": "WASM SIMD",
          auto: "自动",
        };
        for (const choice of meta.choices) select.add(new Option(titles[choice] ?? choice, choice));
        select.value = String(value);
        select.onchange = () => submit(select.value);
        inputs.append(select);
      } else if (key === "worldBounds") {
        const input = document.createElement("input");
        input.id = label.htmlFor;
        input.value = JSON.stringify(value);
        input.setAttribute("aria-label", "世界边界 JSON");
        input.onchange = () => action(() => update(key, JSON.parse(input.value)));
        inputs.append(input);
      } else if (Array.isArray(value)) {
        value.forEach((v, index) => {
          const input = document.createElement("input");
          input.type = "number";
          input.step = "any";
          input.value = String(v);
          input.setAttribute("aria-label", names[key] + " " + ["X", "Y"][index]);
          if (!index) input.id = label.htmlFor;
          input.onchange = () => {
            const next = [...value];
            next[index] = input.valueAsNumber;
            submit(next);
          };
          inputs.append(input);
        });
      }
      controls.append(box);
    }
  }
}
function showMetrics() {
  const rows = simulations.map((sim) => {
    const d = sampleWorld(sim.world),
      t = sim.timings.percentiles();
    return [
      String(d.contacts),
      d.kineticEnergy.toFixed(3),
      (d.kineticEnergy + d.potentialEnergy).toFixed(3),
      (d.maxPenetration * 1000).toFixed(3),
      (d.maxJointError * 1000).toFixed(3),
      t?.p50.toFixed(3) ?? "—",
      t?.p95.toFixed(3) ?? "—",
      String(d.toiEvents),
      d.solver.residual.toPrecision(3),
      (sim.world.managedBufferBytes / 1024).toFixed(1),
      ...(sim.isFluid
        ? [
            String(connectedParticles2D(sim.world, "water").size),
            Math.max(
              ...(
                connectedParticles2D(sim.world, "water").stagesOf("planar-fluid")[0] as Fluid2D
              ).densities(),
            ).toFixed(3),
          ]
        : []),
    ];
  });
  const labels = [
    "接触数",
    "动能 (J)",
    "机械能 (J)",
    "最大穿透 (mm)",
    "最大关节误差 (mm)",
    "每步 P50 (ms)",
    "每步 P95 (ms)",
    "步内连续碰撞数",
    "求解残差 (m/s)",
    "数值缓冲 (KiB)",
    ...(selected().isFluid ? ["流体粒子", "最大面积密度 (kg/m²)"] : []),
  ];
  metrics.replaceChildren();
  labels.forEach((label, i) => {
    const tr = document.createElement("tr"),
      th = document.createElement("th");
    th.textContent = label;
    tr.append(th);
    for (const values of rows) {
      const td = document.createElement("td");
      td.textContent = values[i]!;
      tr.append(td);
    }
    metrics.append(tr);
  });
}
function wireTiming(sim: (typeof simulations)[number]) {
  sim.world.startProfiling(
    () => performance.now(),
    (sample) => sim.timings.record(sample.total),
  );
}
function applyStorage(sim: (typeof simulations)[number]) {
  const next = sim.world.restart({}, sim.isFluid ? restorePlanarExtensions : undefined);
  for (const object of sim.objects)
    object.id = next.resolveBody(object.id.index, object.id.generation);
  for (const link of sim.links) {
    link[0] = next.resolveBody(link[0].index, link[0].generation);
    link[1] = next.resolveBody(link[1].index, link[1].generation);
  }
  sim.world = next;
  wireTiming(sim);
}
function redraw() {
  simulations.forEach((sim, i) => {
    draw(canvases[i]!, sim, colors[i]!);
    times[i]!.textContent = sim.world.time.toFixed(2) + " s";
  });
}
function resetScene(keep: boolean) {
  const snapshots = simulations.map((s) => s.world.configuration.snapshot());
  simulations = simulations.map((s, i) => {
    const next = makeScene(scene.value as Scene, s.preset);
    const previous = snapshots[i]!;
    next.world.configuration.restore(
      keep ? previous : { ...next.world.configuration.snapshot(), preset: previous.preset },
    );
    applyStorage(next);
    return next;
  });
  renderControls();
  redraw();
  showMetrics();
  lastFrame = 0;
}
function toggle(value: boolean) {
  running = value;
  element("play").textContent = running ? "暂停" : "继续";
  lastFrame = 0;
}
element("play").onclick = () => toggle(!running);
element("once").onclick = () => {
  toggle(false);
  simulations.forEach((s) => s.world.step());
  redraw();
  showMetrics();
};
element("restart").onclick = () => resetScene(true);
scene.onchange = () => resetScene(false);
active.onchange = renderControls;
scope.onchange = renderControls;
target.onchange = renderControls;
search.oninput = renderControls;
preset.onchange = () =>
  action(() => {
    const sim = selected();
    sim.world.applyPreset(preset.value as WorldPreset);
    sim.preset = preset.value as WorldPreset;
    log("预设 " + preset.selectedOptions[0]!.textContent);
    renderControls();
  });
element("export").onclick = () => {
  json.value = JSON.stringify(
    scope.value === "world"
      ? selected().world.configuration.snapshot()
      : { version: 1, scope: scope.value, values: currentBinding().local() },
    null,
    2,
  );
  status.textContent = "";
};
element("import").onclick = () =>
  action(() => {
    if (scope.value === "world") {
      selected().world.configuration.restore(JSON.parse(json.value));
      applyStorage(selected());
    } else importScoped(currentBinding(), JSON.parse(json.value), scope.value);
    log("导入配置");
    renderControls();
    showMetrics();
  });
function animate(now: number) {
  if (running && lastFrame) {
    const dt = (now - lastFrame) / 1000;
    simulations.forEach((s) => s.world.advance(dt));
  }
  lastFrame = now;
  redraw();
  if (now - lastReport > 250) {
    showMetrics();
    lastReport = now;
  }
  requestAnimationFrame(animate);
}
const catalog = element("catalog"),
  catalogPanel = element<HTMLDetailsElement>("catalog-panel"),
  catalogDimension = element<HTMLSelectElement>("catalog-dimension"),
  catalogDomain = element<HTMLSelectElement>("catalog-domain");
function refreshCatalog() {
  if (!catalogPanel.open) return;
  const entries = createParameterCatalog(catalogDimension.value === "3" ? 3 : 2).entries(),
    domains = [...new Set(entries.map((e) => e.category))],
    previous = catalogDomain.value;
  catalogDomain.replaceChildren(...domains.map((n) => new Option(scopeLabel(n), n)));
  if (domains.includes(previous)) catalogDomain.value = previous;
  catalog.replaceChildren();
  for (const e of entries.filter((e) => e.category === catalogDomain.value)) {
    const item = document.createElement("li"),
      title = document.createElement("strong"),
      detail = document.createElement("span"),
      p = e.parameter;
    title.textContent = e.id;
    detail.textContent = [
      p.description,
      "默认 " + pretty(p.defaultValue),
      p.unit ?? "",
      "v" + e.version,
      p.updatePolicy ?? "immediate",
      ...("min" in p && "max" in p ? [String(p.min) + " … " + String(p.max)] : []),
    ]
      .filter(Boolean)
      .join(" · ");
    item.append(title, detail);
    catalog.append(item);
  }
}
catalogPanel.ontoggle = refreshCatalog;
catalogDomain.onchange = refreshCatalog;
catalogDimension.onchange = refreshCatalog;
simulations.forEach(wireTiming);
renderControls();
showMetrics();
requestAnimationFrame(animate);
