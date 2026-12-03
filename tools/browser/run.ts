/**
 * Browser validation: serves the built packages with cross-origin
 * isolation (COOP/COEP, for shared memory), runs tools/browser/scenarios.js
 * in headless Chromium through an import map and in Node, and requires
 * identical world-state hashes on both hosts. Usage: pnpm test:browser
 */
import fs from "node:fs";
import http from "node:http";
import { createRequire } from "node:module";
import path from "node:path";
import { Worker } from "node:worker_threads";
import type { WorkerSpawner } from "@ningy/physics-compute";

const root = path.resolve(import.meta.dirname, "../..");
const packages = fs
  .readdirSync(path.join(root, "packages"))
  .filter((name) => fs.existsSync(path.join(root, "packages", name, "dist/index.js")));
const imports: Record<string, string> = {};
for (const name of packages) {
  const pkg = JSON.parse(
    fs.readFileSync(path.join(root, "packages", name, "package.json"), "utf8"),
  ) as {
    name: string;
  };
  imports[pkg.name] = `/packages/${name}/dist/index.js`;
}
const page = `<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Ningy Physics browser smoke test</title>
<script type="importmap">${JSON.stringify({ imports })}</script></head>
<body><pre id="out">running…</pre><script type="module" src="/tools/browser/page.js"></script></body></html>`;

const TYPES: Record<string, string> = {
  ".js": "text/javascript",
  ".json": "application/json",
  ".map": "application/json",
};

const server = http.createServer((request, response) => {
  const headers = {
    "Cross-Origin-Opener-Policy": "same-origin",
    "Cross-Origin-Embedder-Policy": "require-corp",
    "Cross-Origin-Resource-Policy": "same-origin",
  };
  const url = new URL(request.url ?? "/", "http://localhost");
  if (url.pathname === "/") {
    response.writeHead(200, { ...headers, "Content-Type": "text/html" }).end(page);
    return;
  }
  const file = path.normalize(path.join(root, url.pathname));
  const allowed = [path.join(root, "packages"), path.join(root, "tools/browser")];
  if (!allowed.some((dir) => file.startsWith(dir + path.sep)) || !fs.existsSync(file)) {
    response.writeHead(404, headers).end();
    return;
  }
  const type = TYPES[path.extname(file)] ?? "application/octet-stream";
  response.writeHead(200, { ...headers, "Content-Type": type }).end(fs.readFileSync(file));
});
await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
const port = (server.address() as { port: number }).port;

const spawn: WorkerSpawner = (entry) => {
  const worker = new Worker(
    `const { parentPort } = require("node:worker_threads");
     (${entry})((m) => parentPort.postMessage(m), (h) => parentPort.on("message", h));`,
    { eval: true },
  );
  return {
    post: (message) => worker.postMessage(message),
    listen: (handler) => worker.on("message", handler),
    terminate: () => void worker.terminate(),
  };
};

type Results = Record<string, unknown>;
const scenarios = (await import("./scenarios.js")) as {
  runScenarios(spawn: WorkerSpawner): Promise<Results>;
};
const node = await scenarios.runScenarios(spawn);

const { chromium } = createRequire(import.meta.url)("playwright") as {
  chromium: {
    launch(): Promise<{
      newPage(): Promise<PlaywrightPage>;
      version(): string;
      close(): Promise<void>;
    }>;
  };
};
interface PlaywrightPage {
  goto(url: string): Promise<unknown>;
  waitForFunction(fn: string, arg?: unknown, options?: { timeout: number }): Promise<unknown>;
  evaluate<T>(fn: string): Promise<T>;
  on(event: "console", handler: (message: { text(): string }) => void): void;
}
const browser = await chromium.launch();
let failed = false;
try {
  const tab = await browser.newPage();
  await tab.goto(`http://127.0.0.1:${port}/`);
  await tab.waitForFunction("window.__results || window.__error", undefined, { timeout: 180_000 });
  const error = await tab.evaluate<string | undefined>("window.__error");
  if (error !== undefined) throw new Error(`Browser scenarios failed:\n${error}`);
  const web = await tab.evaluate<Results>("window.__results");
  console.log(`Chromium ${browser.version()} vs Node ${process.version}\n`);
  const keys = [
    "world3",
    "world2",
    "snapshotContinuesExactly",
    "fluidWasmMatchesScalar",
    "fluidWorkersMatchScalar",
  ];
  const rows: [string, unknown, unknown][] = keys.map((key) => [key, node[key], web[key]]);
  for (const [name, hash] of Object.entries(node.fluid as Record<string, string>)) {
    rows.push([`fluid ${name}`, hash, (web.fluid as Record<string, string>)[name]]);
  }
  rows.push(["features", JSON.stringify(node.features), JSON.stringify(web.features)]);
  rows.push(["crossOriginIsolated", "n/a", web.crossOriginIsolated]);
  console.log("| check | Node | Chromium | equal |\n| --- | --- | --- | --- |");
  for (const [name, a, b] of rows) {
    const short = (v: unknown) =>
      typeof v === "string" && v.length === 64 ? v.slice(0, 16) : String(v);
    const equal = name === "crossOriginIsolated" ? b === true : a === b;
    if (!equal) failed = true;
    console.log(`| ${name} | ${short(a)} | ${short(b)} | ${equal ? "yes" : "NO"} |`);
  }
  for (const flag of [
    "snapshotContinuesExactly",
    "fluidWasmMatchesScalar",
    "fluidWorkersMatchScalar",
  ]) {
    if (web[flag] !== true || node[flag] !== true) failed = true;
  }
} finally {
  await browser.close();
  server.close();
}
if (failed) {
  console.error("\nBrowser validation failed.");
  process.exit(1);
}
console.log("\nBrowser validation passed.");
process.exit(0);
