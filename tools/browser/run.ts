/**
 * Browser validation: serves the built packages with cross-origin
 * isolation (COOP/COEP, for shared memory), runs tools/browser/scenarios.js
 * in a browser through an import map and in Node, and requires identical
 * world-state hashes on both hosts.
 *
 *   pnpm test:browser                                         # headless Chromium (Playwright)
 *   pnpm test:browser -- --command "firefox --headless {url}" # any installed browser
 *
 * The page posts its outcome back to the server, so `--command` works with
 * any browser started from a command line ({url} is replaced by the page
 * address), without an automation protocol.
 */
import { spawn as spawnProcess } from "node:child_process";
import fs from "node:fs";
import http from "node:http";
import { createRequire } from "node:module";
import path from "node:path";
import { Worker } from "node:worker_threads";
import type { WorkerSpawner } from "@ningy/physics-compute";
import { runScenarios } from "./scenarios.js";

type Results = Record<string, unknown>;
interface Report {
  readonly results?: Results;
  readonly error?: string;
}

const root = path.resolve(import.meta.dirname, "../..");
const packages = fs
  .readdirSync(path.join(root, "packages"))
  .filter((name) => fs.existsSync(path.join(root, "packages", name, "dist/index.js")));
const imports: Record<string, string> = {};
for (const name of packages) {
  const pkg = JSON.parse(
    fs.readFileSync(path.join(root, "packages", name, "package.json"), "utf8"),
  ) as { name: string };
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

let deliver: (report: Report) => void = () => {};
const reported = new Promise<Report>((resolve) => {
  deliver = resolve;
});

const server = http.createServer((request, response) => {
  const headers = {
    "Cross-Origin-Opener-Policy": "same-origin",
    "Cross-Origin-Embedder-Policy": "require-corp",
    "Cross-Origin-Resource-Policy": "same-origin",
  };
  const url = new URL(request.url ?? "/", "http://localhost");
  if (url.pathname === "/results" && request.method === "POST") {
    let body = "";
    request.on("data", (chunk: Buffer) => (body += chunk.toString("utf8")));
    request.on("end", () => {
      response.writeHead(204, headers).end();
      deliver(JSON.parse(body) as Report);
    });
    return;
  }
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
const address = `http://127.0.0.1:${(server.address() as { port: number }).port}/`;

const spawnWorker: WorkerSpawner = (entry) => {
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
const node = await runScenarios(spawnWorker);

interface Browser {
  readonly label: string;
  close(): Promise<void>;
}

/** Playwright's Chromium; the page reports through the POST like any other browser. */
async function openChromium(url: string): Promise<Browser> {
  const { chromium } = createRequire(import.meta.url)("playwright") as {
    chromium: {
      launch(): Promise<{
        newPage(): Promise<{ goto(url: string): Promise<unknown> }>;
        version(): string;
        close(): Promise<void>;
      }>;
    };
  };
  const browser = await chromium.launch();
  await (await browser.newPage()).goto(url);
  return { label: `Chromium ${browser.version()}`, close: () => browser.close() };
}

/** Starts `command` (split on spaces) with `{url}` replaced by the page address. */
function openCommand(command: string, url: string): Browser {
  const [program, ...args] = command.split(" ").filter((part) => part.length > 0);
  if (program === undefined) throw new Error("--command needs a browser command");
  const child = spawnProcess(
    program,
    args.map((arg) => arg.replace("{url}", url)),
    { stdio: "ignore" },
  );
  return {
    label: path.basename(program),
    close: async () => {
      child.kill();
    },
  };
}

const commandIndex = process.argv.indexOf("--command");
const browser =
  commandIndex >= 0
    ? openCommand(process.argv[commandIndex + 1] ?? "", address)
    : await openChromium(address);
let failed = false;
try {
  const timeout = new Promise<never>((_, reject) =>
    setTimeout(() => reject(new Error("The browser did not report within 300 s")), 300_000),
  );
  const outcome = await Promise.race([reported, timeout]);
  if (outcome.error !== undefined) throw new Error(`Browser scenarios failed:\n${outcome.error}`);
  const web = outcome.results ?? {};
  console.log(`${browser.label} vs Node ${process.version}\n`);
  const keys = [
    "world3",
    "world2",
    "snapshotContinuesExactly",
    "fluidWasmMatchesScalar",
    "fluidWorkersMatchScalar",
  ];
  const rows: [string, unknown, unknown][] = keys.map((key) => [key, node[key], web[key]]);
  for (const [name, hash] of Object.entries(node.fluid as Record<string, string>)) {
    rows.push([`fluid ${name}`, hash, (web.fluid as Record<string, string> | undefined)?.[name]]);
  }
  rows.push(["features", JSON.stringify(node.features), JSON.stringify(web.features)]);
  const math = Object.entries(node.math as Record<string, string>).map(
    ([name, hash]) =>
      `${name} ${hash === (web.math as Record<string, string>)[name] ? "same" : "DIFFERS"}`,
  );
  console.log(`Math fingerprints vs Node: ${math.join(", ")}\n`);
  for (const [name, hash] of Object.entries(node.math as Record<string, string>)) {
    if (name.startsWith("strict.") && hash !== (web.math as Record<string, string>)[name]) {
      failed = true;
    }
  }
  rows.push(["crossOriginIsolated", "n/a", web.crossOriginIsolated]);
  console.log("| check | Node | browser | equal |\n| --- | --- | --- | --- |");
  for (const [name, a, b] of rows) {
    const short = (v: unknown) =>
      typeof v === "string" && v.length === 64 ? v.slice(0, 16) : String(v);
    // Capabilities may differ by host; a backend the host lacks is skipped, not failed.
    const isSkipped = b === "unsupported";
    const isInformational = name === "features";
    const equal =
      name === "crossOriginIsolated" ? b === true : isSkipped || isInformational || a === b;
    if (!equal) failed = true;
    const verdict = isSkipped
      ? "skipped"
      : isInformational
        ? a === b
          ? "yes"
          : "differs"
        : equal
          ? "yes"
          : "NO";
    console.log(`| ${name} | ${short(a)} | ${short(b)} | ${verdict} |`);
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
