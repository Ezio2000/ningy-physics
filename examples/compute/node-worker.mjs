import { parentPort } from "node:worker_threads";
import { runSharedTask } from "@ningy/physics-compute";
parentPort.on("message", (m) => {
  try {
    parentPort.postMessage(runSharedTask(m));
  } catch (e) {
    parentPort.postMessage({ id: m.id, error: String(e), chunks: 0, stolen: 0 });
  }
});
