import assert from "node:assert/strict";
import { preview } from "vite";
import { launchChromium } from "./chromium.mjs";

const app = await preview({
  root: "apps/parameter-lab",
  logLevel: "error",
  preview: { host: "127.0.0.1", port: 0 },
});
let browser;
try {
  browser = await launchChromium();
  const page = await browser.newPage({ viewport: { width: 1280, height: 900 } });
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto("http://127.0.0.1:" + app.httpServer.address().port);
  await page.locator("#metrics tr").first().waitFor();
  await page.locator("#once").click();
  assert.equal(await page.locator("#play").textContent(), "继续");
  assert.equal(await page.locator("canvas").count(), 2);
  await page.selectOption("#scene", "chain");
  await page.selectOption("#preset", "mobile");
  await page.locator("#search").fill("速度迭代");
  assert.equal(await page.locator(".param").count(), 1);
  await page.locator("#field-velocityIterations").fill("13");
  await page.locator("#field-velocityIterations").press("Enter");
  await page.getByText("配置 JSON", { exact: true }).click();
  await page.locator("#export").click();
  const snapshot = JSON.parse(await page.locator("#json").inputValue());
  assert.equal(snapshot.world.overrides.velocityIterations, 13);
  assert.equal(snapshot.preset.overrides.velocityIterations, 4);
  await page.locator("#json").fill('{"version":9}');
  await page.locator("#import").click();
  assert.match(await page.locator("#status").textContent(), /Incompatible/);
  await page.locator("#json").fill(JSON.stringify(snapshot));
  await page.locator("#import").click();
  assert.equal(await page.locator("#status").textContent(), "");
  await page.locator(".param button").click();
  assert.equal(await page.locator("#field-velocityIterations").inputValue(), "4");
  await page.selectOption("#active", "0");
  assert.equal(await page.locator("#field-velocityIterations").inputValue(), "8");
  await page.locator("#search").fill("");
  await page.selectOption("#scene", "crossing");
  await page.selectOption("#field-ccdMode", "sweep");
  await page.locator("#once").click();
  assert.equal(await page.locator("#metrics tr").count(), 8);
  await page.setViewportSize({ width: 390, height: 844 });
  assert.equal(
    await page.locator("html").evaluate((root) => root.scrollWidth <= root.clientWidth),
    true,
  );
  assert.deepEqual(errors, []);
  console.log(
    "Parameter Lab passed two-world simulation, search, live edits, inheritance, JSON restore, errors and mobile layout.",
  );
} finally {
  await browser?.close();
  await app.close();
}
