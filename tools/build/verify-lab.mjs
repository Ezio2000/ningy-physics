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
  const velocitySlider = page.locator('.param input[type="range"]').first();
  assert.equal(await velocitySlider.getAttribute("min"), "1");
  assert.equal(await velocitySlider.getAttribute("max"), "48");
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
  assert.equal(await page.locator("#metrics tr").count(), 10);
  await page.locator("#search").fill("");
  await page.selectOption("#scope", "solver");
  const scopedSlider = page.locator('.param[data-key="velocityIterations"] input[type="range"]');
  assert.equal(await scopedSlider.getAttribute("max"), "48");
  await page.locator("#scoped-velocityIterations").fill("64");
  await page.locator("#scoped-velocityIterations").press("Tab");
  assert.equal(await page.locator("#scoped-velocityIterations").inputValue(), "64");
  await page.locator('.param[data-key="velocityIterations"] button').click();
  await page.selectOption("#scope", "group");
  await page.locator("#scoped-gravityFactor").fill("0.4");
  await page.locator("#scoped-gravityFactor").press("Tab");
  await page.selectOption("#scope", "body");
  assert.equal(await page.locator("#scoped-gravityFactor").inputValue(), "0.4");
  await page.locator("#scoped-gravityFactor").fill("0.8");
  await page.locator("#scoped-gravityFactor").press("Tab");
  await page.locator('.param[data-key="gravityFactor"] button').click();
  assert.equal(await page.locator("#scoped-gravityFactor").inputValue(), "0.4");
  await page.selectOption("#scope", "mass");
  await page.locator("#scoped-mass").fill("2");
  await page.locator("#scoped-mass").press("Tab");
  assert.equal(await page.locator("#scoped-mass").inputValue(), "2");
  await page.selectOption("#scope", "island");
  await page.locator("#scoped-sleepDelay").fill("0.7");
  await page.locator("#scoped-sleepDelay").press("Tab");
  assert.equal(await page.locator("#scoped-sleepDelay").inputValue(), "0.7");
  await page.locator('.param[data-key="sleepDelay"] button').click();
  await page.selectOption("#scope", "group-mass");
  await page.locator("#scoped-mass").fill("3");
  await page.locator("#scoped-mass").press("Tab");
  await page.selectOption("#scope", "mass");
  await page.locator('.param[data-key="mass"] button').click();
  assert.equal(await page.locator("#scoped-mass").inputValue(), "3");
  await page.selectOption("#scope", "material");
  await page.locator("#scoped-dynamicFriction").fill("0.17");
  await page.locator("#scoped-dynamicFriction").press("Tab");
  await page.locator("#export").click();
  assert.equal(JSON.parse(await page.locator("#json").inputValue()).values.dynamicFriction, 0.17);
  await page.selectOption("#scene", "fluid");
  await page.selectOption("#scope", "fluid");
  await page.locator("#scoped-restDensity").fill("1.25");
  await page.locator("#scoped-restDensity").press("Tab");
  await page.selectOption("#scoped-method", "sph");
  await page.locator("#once").click();
  assert.equal(await page.locator("#metrics tr").count(), 12);
  await page.selectOption("#scope", "mesh");
  await page.locator("#scoped-iterations").fill("9");
  await page.locator("#scoped-iterations").press("Tab");
  await page.selectOption("#scope", "emitter");
  await page.locator("#scoped-rate").fill("7");
  await page.locator("#scoped-rate").press("Tab");
  await page.locator("#export").click();
  assert.equal(JSON.parse(await page.locator("#json").inputValue()).values.rate, 7);
  await page.getByText("参数目录", { exact: true }).click();
  await page.selectOption("#catalog-dimension", "3");
  await page.selectOption("#catalog-domain", "vehicle");
  assert((await page.locator("#catalog li").count()) > 3);
  assert((await page.locator("#catalog").innerText()).includes("推荐"));
  await page.selectOption("#scope", "world");
  await page.locator("#search").fill("刚体存储精度");
  await page.selectOption("#field-storagePrecision", "float32");
  await page.locator("#once").click();
  assert.equal(await page.locator("#status").textContent(), "");
  await page.setViewportSize({ width: 390, height: 844 });
  assert.equal(
    await page.locator("html").evaluate((root) => root.scrollWidth <= root.clientWidth),
    true,
  );
  assert.deepEqual(errors, []);
  console.log(
    "Parameter Lab passed two-world simulation, search, live edits, inheritance, JSON restore, errors, active body/material/fluid/mesh/emitter scopes, restart, 3D catalog and mobile layout.",
  );
} finally {
  await browser?.close();
  await app.close();
}
