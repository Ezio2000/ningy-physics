import {
  createPositionBackend,
  computeCapabilities,
  WorkerPool,
  type BackendKind,
  type WorkerReply,
} from "@ningy/physics-compute";
const form = document.querySelector<HTMLFormElement>("#run")!,
  status = document.querySelector<HTMLElement>("#status")!,
  results = document.querySelector("tbody")!,
  start = document.querySelector<HTMLButtonElement>("#start")!,
  download = document.querySelector<HTMLButtonElement>("#download")!,
  tasks = document.querySelector<HTMLElement>("#tasks")!;
const input = (id: string) => Number(document.querySelector<HTMLInputElement>("#" + id)!.value);
let report: unknown;
function workerPool(size: number, batch: number) {
  return new WorkerPool(
    () => {
      const w = new Worker(new URL("./worker.ts", import.meta.url), { type: "module" });
      return {
        post: (m) => w.postMessage(m),
        listen(receive, fail) {
          const message = (e: MessageEvent<WorkerReply>) => receive(e.data),
            error = (e: ErrorEvent) => fail(new Error(e.message));
          w.addEventListener("message", message);
          w.addEventListener("error", error);
          return () => {
            w.removeEventListener("message", message);
            w.removeEventListener("error", error);
          };
        },
        terminate: () => w.terminate(),
      };
    },
    { workerCount: size, batchSize: batch, parallelThreshold: 0 },
  );
}
function field(n: number, value: number) {
  return Float64Array.from({ length: n }, (_, i) => value * (0.75 + (i % 11) / 16));
}
function frame(n: number) {
  return {
    x: field(n, 1),
    y: field(n, 2),
    z: field(n, 3),
    vx: field(n, 0.4),
    vy: field(n, -0.6),
    vz: field(n, 0.125),
  };
}
form.onsubmit = async (event) => {
  event.preventDefault();
  if (start.disabled) return;
  const n = input("rows"),
    workers = input("workers"),
    batch = input("batch");
  const cap = computeCapabilities(),
    warmup = 12,
    repetitions = 40,
    dt = 1 / 60,
    records: unknown[] = [];
  const modes: (BackendKind | "workers")[] = ["javascript"];
  if (cap.wasm) modes.push("wasm");
  if (cap.simd) modes.push("wasm-simd");
  if (cap.sharedMemory && cap.webWorker) modes.push("workers");
  start.disabled = true;
  download.disabled = true;
  results.replaceChildren();
  tasks.textContent = "";
  report = undefined;
  const mobility = Float64Array.from({ length: n }, (_, i) => (i % 19 ? 1 : 0)),
    sleep = Float64Array.from({ length: n }, (_, i) => (i % 23 ? 0 : 1));
  let baseline: ReturnType<typeof frame> | undefined;
  try {
    for (const mode of modes) {
      status.textContent = "正在测量 " + mode;
      await new Promise<void>((r) => requestAnimationFrame(() => r()));
      const state = frame(n),
        times: number[] = [];
      const pool = mode === "workers" ? workerPool(workers, batch) : undefined,
        backend = mode === "workers" ? undefined : createPositionBackend(mode);
      let stats: ReturnType<WorkerPool["statistics"]> | undefined;
      try {
        for (let i = 0; i < warmup + repetitions; i++) {
          const t = performance.now();
          if (pool) await pool.advance(state, n, dt, mobility, sleep);
          else backend!.advance(state, n, dt, mobility, sleep);
          if (i >= warmup) times.push(performance.now() - t);
        }
        stats = pool?.statistics();
      } finally {
        await pool?.dispose();
      }
      if (!baseline) baseline = state;
      let maxError = 0;
      for (const axis of ["x", "y", "z"] as const)
        for (let i = 0; i < n; i++)
          maxError = Math.max(maxError, Math.abs(state[axis][i]! - baseline[axis][i]!));
      const ordered = [...times].sort((a, b) => a - b),
        q = (v: number) => ordered[Math.ceil(v * repetitions) - 1]!,
        p50 = q(0.5),
        p95 = q(0.95),
        p99 = q(0.99);
      const row = document.createElement("tr");
      row.dataset.backend = mode;
      row.dataset.error = String(maxError);
      for (const value of [
        mode,
        p50.toFixed(3),
        p95.toFixed(3),
        p99.toFixed(3),
        String(maxError),
      ]) {
        const td = document.createElement("td");
        td.textContent = value;
        row.append(td);
      }
      results.append(row);
      if (stats)
        tasks.textContent =
          stats.workers +
          " 个 Worker 完成 " +
          stats.chunks +
          " 个任务，其中跨队列领取 " +
          stats.stolen +
          " 个。";
      records.push({ backend: mode, p50, p95, p99, maxError, samples: times, workers: stats });
    }
    report = {
      runtime: navigator.userAgent,
      rows: n,
      workers,
      batch,
      warmup,
      repetitions,
      dt,
      unit: "ms",
      records,
    };
    status.textContent = "采样完成";
    download.disabled = false;
  } catch (e) {
    status.textContent = e instanceof Error ? e.message : String(e);
  } finally {
    start.disabled = false;
  }
};
download.onclick = () => {
  if (!report) return;
  const url = URL.createObjectURL(
    new Blob([JSON.stringify(report, null, 2)], { type: "application/json" }),
  );
  const a = document.createElement("a");
  a.href = url;
  a.download = "ningy-compute-profile.json";
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};
