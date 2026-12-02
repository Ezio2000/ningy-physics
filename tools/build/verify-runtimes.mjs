import { execFileSync } from "node:child_process";
import { existsSync } from "node:fs";
import assert from "node:assert/strict";
import { webkit, _android as android } from "playwright-core";
import { compareRuntime } from "./compare-runtime.mjs";
import { runtimeCriteria } from "../../configs/testing/runtime-scenes.mjs";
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
async function readScenes(page, url) {
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto(url);
  await page.waitForFunction(
    () => globalThis.document.body.textContent.startsWith("{"),
    undefined,
    { timeout: 30000 },
  );
  assert.deepEqual(errors, []);
  return JSON.parse(await page.locator("body").textContent());
}
async function readAndroid(serial, hostUrl) {
  const devices = await android.devices({ omitDriverInstall: true }),
    device = devices.find((d) => d.serial() === serial);
  let route;
  const adb = (...args) =>
    execFileSync("adb", ["-s", serial, ...args], { encoding: "utf8" }).trim();
  try {
    if (!device) throw new Error("Android test device unavailable: " + serial);
    device.setDefaultTimeout(20000);
    const port = adb("reverse", "tcp:0", "tcp:" + new URL(hostUrl).port);
    if (!/^[0-9]+$/.test(port)) throw new Error("Invalid ADB reverse port");
    route = "tcp:" + port;
    const api = adb("shell", "getprop", "ro.build.version.sdk");
    for (const pkg of (process.env.NINGY_ANDROID_BROWSERS ?? "com.android.chrome").split(",")) {
      if (!/^[a-zA-Z][\w]*(?:\.[a-zA-Z][\w]*)+$/.test(pkg))
        throw new RangeError("Invalid Android browser package");
      const info = adb("shell", "dumpsys", "package", pkg),
        version = info.match(/versionName=([^\s]+)/)?.[1];
      if (!version) throw new Error("Android browser is not installed: " + pkg);
      const ctx = await device.launchBrowser({ pkg });
      try {
        runtimes.push({
          name: "Android API " + api + " · " + pkg + " " + version,
          scenes: await readScenes(await ctx.newPage(), "http://127.0.0.1:" + port + "/"),
        });
      } finally {
        await ctx.close();
      }
    }
  } finally {
    try {
      if (route) adb("reverse", "--remove", route);
    } finally {
      await Promise.all(devices.map((d) => d.close()));
    }
  }
}
const server = await serveEngine(
  'import {runtimeScenes} from "/scenes.mjs";document.body.textContent=JSON.stringify(runtimeScenes());',
  {
    "/scenes.mjs": "tests/fixtures/runtime-scenes.mjs",
    "/configs/testing/runtime-scenes.mjs": "configs/testing/runtime-scenes.mjs",
  },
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
      runtimes.push({
        name: name + " " + browser.version(),
        scenes: await readScenes(await browser.newPage(), server.url),
      });
    } finally {
      await browser.close();
    }
  }
  if (process.env.NINGY_ANDROID_SERIAL)
    await readAndroid(process.env.NINGY_ANDROID_SERIAL, server.url);
} finally {
  await server.close();
}
const results = runtimes.map((r) => ({
  runtime: r.name,
  scenes: compareRuntime(r.name, r.scenes, references),
}));
console.log(
  JSON.stringify(
    {
      steps: Object.fromEntries(Object.entries(runtimeCriteria).map(([k, c]) => [k, c.steps])),
      results,
    },
    null,
    2,
  ),
);
