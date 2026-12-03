/**
 * Runs the built mini-game bundle outside a mini-game to approximate one.
 *
 *   pnpm minigame:check
 *     A fresh V8 VM context with ECMAScript built-ins only (no WebAssembly,
 *     crypto, TextEncoder, SharedArrayBuffer, DOM or Node APIs) and a `wx`
 *     shim whose canvas records the drawn lines (Android WeChat runs V8).
 *
 *   pnpm minigame:check -- --command "xvfb-run -a python3.12 tools/browser/webkitgtk.py {url}"
 *     Any browser started from a command line loads the bundle as a classic
 *     script after WebAssembly, SharedArrayBuffer and Atomics are deleted,
 *     with a `wx` shim over a real canvas, and posts the result back. With
 *     WebKitGTK this runs JavaScriptCore, the engine of iOS mini-games.
 *
 * Neither replaces a run in the WeChat or Douyin developer tool and on a phone.
 */
import { spawn } from "node:child_process";
import fs from "node:fs";
import http from "node:http";
import path from "node:path";
import vm from "node:vm";

interface Outcome {
  readonly lines: readonly string[];
  readonly isPass: boolean;
  readonly engine?: string;
}

const bundle = fs.readFileSync(path.join(import.meta.dirname, "wechat/ningy-smoke.js"), "utf8");

async function runInVm(): Promise<Outcome> {
  const drawn: string[] = [];
  const canvas = {
    width: 375,
    height: 667,
    getContext: () => ({
      fillRect: () => {},
      fillText: (text: string) => drawn.push(text),
      set fillStyle(_value: string) {},
      set font(_value: string) {},
    }),
  };
  const context = vm.createContext({ wx: { createCanvas: () => canvas }, console });
  vm.runInContext(
    "delete globalThis.WebAssembly; delete globalThis.SharedArrayBuffer; delete globalThis.Atomics;",
    context,
  );
  for (const name of [
    "WebAssembly",
    "crypto",
    "TextEncoder",
    "SharedArrayBuffer",
    "document",
    "process",
  ]) {
    if (vm.runInContext(`typeof ${name}`, context) !== "undefined") {
      throw new Error(`${name} leaked into the context`);
    }
  }
  vm.runInContext(bundle, context);
  const deadline = Date.now() + 120_000;
  while (vm.runInContext("globalThis.__ningySmoke", context) === undefined) {
    if (Date.now() > deadline) throw new Error("The bundle did not report within 120 s");
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
  const outcome = vm.runInContext("globalThis.__ningySmoke", context) as Outcome;
  console.log(`Canvas: ${drawn.join(" | ")}`);
  return { ...outcome, engine: `V8 VM context (Node ${process.version})` };
}

async function runInBrowser(command: string): Promise<Outcome> {
  const page = `<!doctype html><html><head><meta charset="utf-8"><title>Ningy mini-game check</title></head><body>
<script>
delete window.WebAssembly; delete window.SharedArrayBuffer; delete window.Atomics;
window.wx = { createCanvas: function () {
  var canvas = document.createElement("canvas"); canvas.width = 375; canvas.height = 667;
  document.body.appendChild(canvas); return canvas; } };
</script>
<script src="/ningy-smoke.js"></script>
<script>
(function poll() {
  if (!window.__ningySmoke) return setTimeout(poll, 50);
  var s = window.__ningySmoke;
  fetch("/report", { method: "POST", body: JSON.stringify({
    lines: s.lines, isPass: s.isPass,
    engine: navigator.userAgent + "; WebAssembly " + typeof WebAssembly }) });
})();
</script></body></html>`;
  let deliver: (outcome: Outcome) => void = () => {};
  const reported = new Promise<Outcome>((resolve) => {
    deliver = resolve;
  });
  const server = http.createServer((request, response) => {
    if (request.url === "/report" && request.method === "POST") {
      let body = "";
      request.on("data", (chunk: Buffer) => (body += chunk.toString("utf8")));
      request.on("end", () => {
        response.writeHead(204).end();
        deliver(JSON.parse(body) as Outcome);
      });
      return;
    }
    if (request.url === "/ningy-smoke.js") {
      response.writeHead(200, { "Content-Type": "text/javascript" }).end(bundle);
      return;
    }
    response.writeHead(200, { "Content-Type": "text/html" }).end(page);
  });
  await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
  const url = `http://127.0.0.1:${(server.address() as { port: number }).port}/`;
  const [program, ...args] = command.split(" ").filter((part) => part.length > 0);
  if (program === undefined) throw new Error("--command needs a browser command");
  const child = spawn(
    program,
    args.map((arg) => arg.replace("{url}", url)),
    { stdio: "ignore" },
  );
  try {
    const timeout = new Promise<never>((_, reject) =>
      setTimeout(() => reject(new Error("The browser did not report within 300 s")), 300_000),
    );
    return await Promise.race([reported, timeout]);
  } finally {
    child.kill();
    server.close();
  }
}

const commandIndex = process.argv.indexOf("--command");
const outcome =
  commandIndex >= 0 ? await runInBrowser(process.argv[commandIndex + 1] ?? "") : await runInVm();
console.log(`Engine: ${outcome.engine ?? "unknown"}\n${outcome.lines.join("\n")}`);
if (!outcome.isPass) {
  console.error("\nMini-game check failed.");
  process.exit(1);
}
console.log("\nMini-game check passed (an approximation; real devices are still required).");
process.exit(0);
