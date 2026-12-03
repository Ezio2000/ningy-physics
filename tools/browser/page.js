/* global document, window, Worker */
import { runScenarios } from "/tools/browser/scenarios.js";

/** Browser adapter for the worker pool: module-free classic workers from Blob URLs. */
function spawn(entry) {
  const source = `(${entry})((m) => postMessage(m), (h) => { onmessage = (e) => h(e.data); });`;
  const url = URL.createObjectURL(new Blob([source], { type: "text/javascript" }));
  const worker = new Worker(url);
  return {
    post: (message) => worker.postMessage(message),
    listen: (handler) => worker.addEventListener("message", (event) => handler(event.data)),
    terminate: () => worker.terminate(),
  };
}

const out = document.getElementById("out");
try {
  window.__results = {
    crossOriginIsolated: globalThis.crossOriginIsolated,
    ...(await runScenarios(spawn)),
  };
  out.textContent = JSON.stringify(window.__results, null, 2);
} catch (error) {
  window.__error = String(error?.stack ?? error);
  out.textContent = window.__error;
}
