import {
  PhysicsWorld2D,
  visitDebugGeometry,
  WorldProfiler,
  type DebugLayer,
  type Vector3,
} from "@ningy/physics";
import { makeScene } from "./scenes.js";
const el = <T extends HTMLElement>(id: string) => document.getElementById(id) as T,
  canvas = el<HTMLCanvasElement>("scene"),
  ctx = canvas.getContext("2d")!,
  preset = el<HTMLSelectElement>("preset"),
  play = el<HTMLButtonElement>("play");
let sim = makeScene(preset.value),
  profiler = new WorldProfiler(sim.world),
  running = true,
  previous = 0,
  carry = 0;
const overlays = Array.from(document.querySelectorAll<HTMLInputElement>("fieldset input"));
const colors: Record<DebugLayer, string> = {
  shape: "#dcf3ce",
  bounds: "#729e9b",
  bvh: "#487b82",
  center: "#f0ce8f",
  velocity: "#76d8dc",
  force: "#a0d9a6",
  contact: "#f1b86d",
  impulse: "#da916a",
  joint: "#d69560",
  island: "#9dabc4",
};
function render() {
  const size = canvas.getBoundingClientRect(),
    ratio = window.devicePixelRatio || 1,
    w = Math.max(1, size.width),
    h = Math.max(1, size.height),
    dw = Math.round(w * ratio),
    dh = Math.round(h * ratio);
  if (canvas.width !== dw || canvas.height !== dh) {
    canvas.width = dw;
    canvas.height = dh;
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.fillStyle = "#123438";
  ctx.fillRect(0, 0, w, h);
  const flat = sim.world instanceof PhysicsWorld2D,
    k = Math.min(w / (flat ? 9 : 10), h / (flat ? 6.6 : 5.9)),
    project = (p: Vector3) =>
      [
        w * 0.5 + k * (flat ? p[0] : 0.83 * p[0] - 0.62 * p[2]),
        h * 0.83 - k * (flat ? p[1] : 0.88 * p[1] - 0.23 * p[0] - 0.32 * p[2]),
      ] as const;
  const stroke = (a: Vector3, b: Vector3) => {
    ctx.moveTo(...project(a));
    ctx.lineTo(...project(b));
  };
  ctx.strokeStyle = "#295053";
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let i = -10; i <= 10; i++) {
    if (flat) {
      stroke([i, -1, 0], [i, 8, 0]);
      stroke([-10, i, 0], [10, i, 0]);
    } else {
      stroke([i, 0, -8], [i, 0, 8]);
      stroke([-8, 0, i], [8, 0, i]);
    }
  }
  ctx.stroke();
  const layers: DebugLayer[] = [
    "shape",
    "joint",
    ...overlays.filter((i) => i.checked).map((i) => i.value as DebugLayer),
  ];
  let last = "";
  ctx.beginPath();
  visitDebugGeometry(
    sim.world,
    (l) => {
      const color = l.body === sim.target && l.layer === "shape" ? "#f2bd77" : colors[l.layer];
      if (color !== last) {
        ctx.stroke();
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = l.layer === "shape" ? 1.8 : 1.1;
        last = color;
      }
      stroke(l.a, l.b);
    },
    { layers, planeExtent: 5, vectorScale: 0.15, segments: 24 },
  );
  ctx.stroke();
  const ps = sim.particles;
  if (ps) {
    const p = ps.data.fields;
    ctx.fillStyle = "#71c9cf";
    ctx.beginPath();
    for (let i = 0; i < ps.size; i++) {
      const [x, y] = project([p.x[i]!, p.y[i]!, p.z[i]!]);
      ctx.moveTo(x + k * 0.075, y);
      ctx.arc(x, y, k * 0.075, 0, 2 * Math.PI);
    }
    ctx.fill();
  }
  const m = profiler.sample();
  el("clock").textContent = sim.world.time.toFixed(2) + " s";
  el("ticks").textContent = String(sim.world.stepCount);
  el("count").textContent = m.bodies + " / " + (ps?.size ?? 0);
  el("contacts").textContent = String(m.contacts);
  el("depth").textContent = (1000 * m.maxPenetration).toFixed(2) + " mm";
  el("ms").textContent = m.stepPercentiles ? m.stepPercentiles.p95.toFixed(2) + " ms" : "—";
}
function reset() {
  sim = makeScene(preset.value);
  sim.world.startProfiling(() => performance.now());
  profiler = new WorldProfiler(sim.world);
  previous = 0;
  carry = 0;
  el("title").textContent = sim.title;
  el("description").textContent = sim.detail;
  render();
}
function toggle(v: boolean) {
  running = v;
  play.textContent = v ? "暂停" : "继续";
  previous = 0;
}
function frame(t: number) {
  if (running && previous) {
    const dt = sim.world.configuration.current().timeStep;
    carry += Math.min((t - previous) / 1000, 0.06);
    while (carry >= dt) {
      sim.world.step();
      carry -= dt;
    }
  }
  previous = t;
  if (running) render();
  requestAnimationFrame(frame);
}
play.onclick = () => toggle(!running);
el("step").onclick = () => {
  toggle(false);
  sim.world.step();
  render();
};
el("reset").onclick = reset;
preset.onchange = reset;
el("push").onclick = () => {
  if (sim.world instanceof PhysicsWorld2D) sim.world.applyImpulse(sim.target, [2, 2.5]);
  else sim.world.applyImpulse(sim.target, [3, 3, 0]);
  render();
};
for (const input of overlays) input.onchange = render;
new ResizeObserver(render).observe(canvas);
reset();
requestAnimationFrame(frame);
