import { Worker } from "node:worker_threads";
import { WorkerPool } from "@ningy/physics-compute";
export function nodePool(options) {
  return new WorkerPool(() => {
    const worker = new Worker(new URL("./node-worker.mjs", import.meta.url), { execArgv: [] });
    return {
      post: (m) => worker.postMessage(m),
      listen(receive, fail) {
        const exit = (code) => fail(new Error("Worker exited with code " + code));
        worker.on("message", receive);
        worker.on("error", fail);
        worker.on("exit", exit);
        return () => {
          worker.off("message", receive);
          worker.off("error", fail);
          worker.off("exit", exit);
        };
      },
      terminate: () => worker.terminate(),
    };
  }, options);
}
