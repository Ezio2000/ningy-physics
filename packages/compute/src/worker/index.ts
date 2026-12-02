import { runSharedTask, type WorkerRequest } from "../parallel/tasks.js";
self.addEventListener("message", (event: MessageEvent<WorkerRequest>) => {
  const m = event.data;
  try {
    self.postMessage(runSharedTask(m));
  } catch (e) {
    self.postMessage({
      id: m.id,
      error: e instanceof Error ? e.message : String(e),
      chunks: 0,
      stolen: 0,
    });
  }
});
