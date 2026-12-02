import { execFileSync } from "node:child_process";
import { existsSync } from "node:fs";
import assert from "node:assert/strict";
import { webkit } from "playwright-core";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";
import { serveEngine } from "./engine-server.mjs";
import { launchChromium } from "./chromium.mjs";
const references = runtimeScenes(),
  runtimes = [{ name: "Node " + process.version, scenes: references }];
if (process.env.NODE_COMPARE) {
  const src =
    'import {runtimeScenes} from "./tests/fixtures/runtime-scenes.mjs";console.log(JSON.stringify({name:"Node "+process.version,scenes:runtimeScenes()}));';
  runtimes.push(
    JSON.parse(
      execFileSync(process.env.NODE_COMPARE, ["--input-type=module", "-e", src], {
        encoding: "utf8",
      }),
    ),
  );
}
const server = await serveEngine(
  'import {runtimeScenes} from "/scenes.mjs";document.body.textContent=JSON.stringify(runtimeScenes());',
  { "/scenes.mjs": "tests/fixtures/runtime-scenes.mjs" },
);
try {
  const engines = [["Chromium", launchChromium]];
  const wk = process.env.WEBKIT_EXECUTABLE ?? webkit.executablePath();
  if (existsSync(wk))
    engines.push(["WebKit", () => webkit.launch({ headless: true, executablePath: wk })]);
  else if (process.argv.includes("--require-webkit"))
    throw new Error("Install Playwright WebKit or set WEBKIT_EXECUTABLE");
  for (const [name, launch] of engines) {
    const browser = await launch();
    try {
      const p = await browser.newPage();
      const errors = [];
      p.on("pageerror", (e) => errors.push(e.message));
      await p.goto(server.url);
      await p.waitForFunction(() => globalThis.document.body.textContent.startsWith("{"));
      assert.deepEqual(errors, []);
      runtimes.push({
        name: name + " " + browser.version(),
        scenes: JSON.parse(await p.locator("body").textContent()),
      });
    } finally {
      await browser.close();
    }
  }
} finally {
  await server.close();
}
const results = runtimes.map((r) => ({
  runtime: r.name,
  scenes: Object.fromEntries(
    Object.entries(r.scenes).map(([name, s]) => {
      assert.equal(s.hash, s.resumedHash, r.name + " " + name + " replay");
      const ref = references[name],
        error = Math.max(...s.values.map((n, i) => Math.abs(n - ref.values[i])));
      assert(
        Number.isFinite(error) && error < (name === "coupledPlanar" ? 1e-4 : 1e-5),
        r.name + " " + name + " error " + error,
      );
      if (name === "axisAligned") assert.equal(s.hash, ref.hash, "dyadic reference hash");
      return [name, { hash: s.hash, sameAsNode: s.hash === ref.hash, maxAbsoluteError: error }];
    }),
  ),
}));
console.log(
  JSON.stringify(
    { steps: { axisAligned: 128, rotatingSolids: 64, coupledPlanar: 64 }, results },
    null,
    2,
  ),
);
