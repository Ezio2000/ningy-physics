import assert from "node:assert/strict";
import { preview } from "vite";
import { launchChromium } from "./chromium.mjs";
const app = await preview({
  root: "apps/profiler",
  configFile: "apps/profiler/vite.config.mjs",
  logLevel: "error",
  preview: { host: "127.0.0.1", port: 0 },
});
let browser;
try {
  browser = await launchChromium();
  const page = await browser.newPage();
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto("http://127.0.0.1:" + app.httpServer.address().port);
  await page.selectOption("#rows", "10000");
  await page.locator("#start").click();
  await page.getByText("采样完成", { exact: true }).waitFor({ timeout: 45000 });
  assert.deepEqual(
    await page
      .locator("tbody tr")
      .evaluateAll((rows) => rows.map((r) => [r.dataset.backend, r.dataset.error])),
    [
      ["javascript", "0"],
      ["wasm", "0"],
      ["wasm-simd", "0"],
      ["workers", "0"],
    ],
  );
  const stats = await page.locator("#tasks").textContent();
  assert.match(stats, /3 个 Worker 完成 [1-9]/);
  const saved = page.waitForEvent("download");
  await page.locator("#download").click();
  assert.equal((await saved).suggestedFilename(), "ningy-compute-profile.json");
  assert.deepEqual(errors, []);
  console.log(
    "Chromium " +
      browser.version() +
      " verified four compute backends, shared-memory workers, exact numerical agreement and JSON export. " +
      stats,
  );
} finally {
  await browser?.close();
  await app.close();
}
